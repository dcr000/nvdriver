#!/usr/bin/env python3
"""Offline C-compile unit test: a P100 with a protected region when the machine goes down."""

from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
OWNER = "kernel-open/nvidia/gpu_owner.c"


def extract_function(rel_path: str, ret_type: str, name: str) -> str:
    source = (ROOT / rel_path).read_text()
    pattern = rf"(?m)^{re.escape(ret_type)} {re.escape(name)}\([^;\n]*\)\n\{{[\s\S]*?\n\}}"
    match = re.search(pattern, source)
    if not match:
        raise AssertionError(f"could not find `{ret_type} {name}` in {rel_path}")
    return match.group()


FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

struct device { int dummy; };
struct pci_dev { struct device dev; };
struct nv_rs_pci { struct pci_dev pdev; };
struct task_struct { int dummy; };
struct mutex { bool held; };
struct nv_rs_gpu_owner {
    struct nv_rs_pci *pci;
    void *gpu;
    struct mutex operation;
    struct task_struct *shutdown_task;
};

static struct task_struct this_task;
#define current (&this_task)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, value) ((x) = (value))
#define in_interrupt() false
#define irqs_disabled() false
#define in_atomic() false

/* A jiffy is a millisecond here, and only the waits take time. */
static unsigned long jiffies;
#define read_poll_timeout(op, val, cond, sleep_us, timeout_us, sleep_before_read, ...) ({ \
    unsigned int slept = 0; \
    while (!((val) = op(__VA_ARGS__), (cond)) && slept < (timeout_us)) { \
        slept += (sleep_us); \
        jiffies += (sleep_us) / 1000; \
    } \
    (cond) ? 0 : -ETIMEDOUT; \
})
#define msecs_to_jiffies(ms) (ms)
#define jiffies_to_msecs(j) ((unsigned int)(j))
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define smp_mb() ((void)0)
#define dev_warn(d, ...) say(d, 'w', __VA_ARGS__)
#define dev_crit(d, ...) say(d, 'c', __VA_ARGS__)

static bool region_held;
/* The stop call, counted from 1, that ends the runtime worker and that releases the region. 0: none does. */
static int retires_at, releases_at;
static int stops;
/* An earlier session is kept, and its late try releases the region. */
static bool late_try_releases;
static int late_tries;
/* Another task keeps the registers for so long. */
static unsigned int registers_kept_ms;
/* A direct open runs for so long from the first wait for it, and then the region is free. */
static unsigned int open_runs_ms;
static bool open_locked;
static char lines[8];

static void say(struct device *dev, char level, const char *format, ...)
{
    assert(dev != NULL && strncmp(format, "gp100_signed_gr: ", 17) == 0);
    assert(strlen(lines) + 1 < sizeof(lines));
    lines[strlen(lines)] = level;
}

static struct device *nv_rs_pci_device(struct nv_rs_pci *pci) { return &pci->pdev.dev; }
static bool nv_rs_gp100_region_held(struct nv_rs_pci *pci) { (void)pci; return region_held; }

static bool mutex_trylock(struct mutex *lock)
{
    if (lock->held || jiffies + 5000UL < registers_kept_ms)
        return false;
    lock->held = true;
    return true;
}

static void mutex_unlock(struct mutex *lock)
{
    assert(lock->held);
    lock->held = false;
}

/* The lock without a limit. */
static void wait_operation(struct nv_rs_gpu_owner *owner)
{
    (void)owner;
    assert(!"the shutdown waits for the registers without a limit");
}

static int lock_operation(void *opaque);
static void unlock_operation(void *opaque);

static void nv_rs_gp100_release_late(void *storage, struct nv_rs_pci *pci, bool last)
{
    assert(pci != NULL && !last && stops == 0);
    ++late_tries;
    if (!late_try_releases || lock_operation(storage))
        return;
    region_held = false;
    unlock_operation(storage);
}

static bool nv_rs_gpu_owner_runtime_stop_bounded(struct nv_rs_gpu_owner *owner, unsigned int timeout_ms)
{
    assert(owner->pci != NULL);
    ++stops;
    if (releases_at && stops >= releases_at)
        region_held = false;
    if (retires_at && stops >= retires_at)
        return true;
    jiffies += timeout_ms;
    return false;
}

static bool nv_rs_gpu_owner_trylock_diagnostic_open(struct nv_rs_gpu_owner *owner)
{
    assert(owner->pci != NULL && !open_locked);
    open_locked = open_runs_ms == 0;
    return open_locked;
}

static void nv_rs_gpu_owner_unlock_diagnostic_open(struct nv_rs_gpu_owner *owner)
{
    assert(owner->pci != NULL && open_locked);
    open_locked = false;
}

static bool nv_rs_gpu_owner_wait_diagnostic_open(struct nv_rs_gpu_owner *owner, unsigned int timeout_ms)
{
    assert(owner->pci != NULL && !open_locked);
    if (open_runs_ms > timeout_ms) {
        jiffies += timeout_ms;
        return false;
    }
    if (open_runs_ms)
        region_held = false;
    jiffies += open_runs_ms;
    return true;
}
"""

CHECKS = r"""
static struct nv_rs_pci pci;

static void shut_down(bool held, int retires, int releases, int want_stops, unsigned int want_ms, const char *want)
{
    struct nv_rs_gpu_owner owner = { .pci = &pci, .gpu = &owner };

    region_held = held;
    retires_at = retires;
    releases_at = releases;
    stops = 0;
    late_tries = 0;
    /* The counter wraps in the middle of the longest wait. */
    jiffies = -5000UL;
    memset(lines, 0, sizeof(lines));
    nv_rs_gpu_owner_runtime_stop_at_shutdown(&owner);
    assert(stops == want_stops);
    assert(late_tries == 1);
    assert(jiffies + 5000UL == want_ms);
    assert(!open_locked && !owner.operation.held && !owner.shutdown_task);
    assert(strcmp(lines, want) == 0);
}

int main(void)
{
    /* No protected region, as on every other GPU: one wait of 3 s, whether it helps or not. */
    shut_down(false, 1, 0, 1, 0, "");
    shut_down(false, 0, 0, 1, 3000, "");
    /* Released in time. */
    shut_down(true, 1, 1, 1, 0, "");
    /* Released in the second wait. */
    shut_down(true, 2, 2, 2, 3000, "w");
    /* Never: 10 s in all, and the log says that the power has to be cut. */
    shut_down(true, 0, 0, 2, 10000, "wc");
    /* The runtime ended but its unload failed: nothing to wait for. */
    shut_down(true, 1, 0, 1, 0, "c");
    /* A direct open has started the card and releases the region at its end. */
    open_runs_ms = 6000;
    shut_down(true, 1, 0, 1, 6000, "w");
    /* It hangs. */
    open_runs_ms = 60000;
    shut_down(true, 1, 0, 1, 10000, "wc");
    /* So does the runtime worker, which had the time first. */
    shut_down(true, 0, 0, 2, 10000, "wc");
    /* One that has not started the card is not waited for. */
    shut_down(false, 1, 0, 1, 0, "");
    open_runs_ms = 0;
    /* An earlier session left the region protected, and its late try releases it. */
    late_try_releases = true;
    shut_down(true, 1, 0, 1, 0, "");
    /* Another task has the registers at first. */
    registers_kept_ms = 2000;
    shut_down(true, 1, 0, 1, 2000, "");
    /* It does not give them back: the shutdown goes on without the late try. */
    registers_kept_ms = 60000;
    shut_down(true, 1, 0, 1, 3000, "c");
    return 0;
}
"""


class Gp100ShutdownTests(unittest.TestCase):
    def test_a_protected_region_gets_more_time_and_is_reported(self) -> None:
        source = "\n".join((
            FIXTURE,
            extract_function(OWNER, "static int", "lock_operation"),
            extract_function(OWNER, "static void", "unlock_operation"),
            extract_function(OWNER, "void", "nv_rs_gpu_owner_release_late"),
            extract_function(OWNER, "static unsigned int", "ms_until"),
            extract_function(OWNER, "void", "nv_rs_gpu_owner_runtime_stop_at_shutdown"),
            CHECKS,
        ))
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_shutdown.c"
            binary = Path(tmp) / "gp100_shutdown"
            src.write_text(source)
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_the_shutdown_callback_uses_it(self) -> None:
        shutdown = extract_function("kernel-open/nvidia/pci_driver.c", "static void", "nv_rs_shutdown")
        self.assertIn("nv_rs_gpu_owner_runtime_stop_at_shutdown(owner);", shutdown)
        self.assertNotIn("nv_rs_gpu_owner_runtime_stop_bounded", shutdown)


if __name__ == "__main__":
    unittest.main()
