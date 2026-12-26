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
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

struct device { int dummy; };
struct pci_dev { struct device dev; };
struct nv_rs_pci { struct pci_dev pdev; };
struct nv_rs_gpu_owner { struct nv_rs_pci *pci; };

#define dev_warn(d, ...) say(d, 'w', __VA_ARGS__)
#define dev_crit(d, ...) say(d, 'c', __VA_ARGS__)

static bool region_held;
/* The stop call, counted from 1, that ends the runtime worker and that releases the region. 0: none does. */
static int retires_at, releases_at;
static int stops;
/* The late try for an earlier session releases the region. */
static bool late_try_releases;
static int late_tries;
static unsigned int waited_ms;
static char lines[8];

static void say(struct device *dev, char level, const char *format, ...)
{
    assert(dev != NULL && strncmp(format, "gp100_signed_gr: ", 17) == 0);
    assert(strlen(lines) + 1 < sizeof(lines));
    lines[strlen(lines)] = level;
}

static struct device *nv_rs_pci_device(struct nv_rs_pci *pci) { return &pci->pdev.dev; }
static bool nv_rs_gp100_region_held(struct nv_rs_pci *pci) { (void)pci; return region_held; }

static void nv_rs_gpu_owner_release_late(struct nv_rs_gpu_owner *owner, bool last)
{
    assert(owner->pci != NULL && !last && stops == 0);
    ++late_tries;
    if (late_try_releases)
        region_held = false;
}

static bool nv_rs_gpu_owner_runtime_stop_bounded(struct nv_rs_gpu_owner *owner, unsigned int timeout_ms)
{
    assert(owner->pci != NULL);
    ++stops;
    if (releases_at && stops >= releases_at)
        region_held = false;
    if (retires_at && stops >= retires_at)
        return true;
    waited_ms += timeout_ms;
    return false;
}
"""

CHECKS = r"""
static struct nv_rs_pci pci;

static void shut_down(bool held, int retires, int releases, int want_stops, unsigned int want_ms, const char *want)
{
    struct nv_rs_gpu_owner owner = { .pci = &pci };

    region_held = held;
    retires_at = retires;
    releases_at = releases;
    stops = 0;
    late_tries = 0;
    waited_ms = 0;
    memset(lines, 0, sizeof(lines));
    nv_rs_gpu_owner_runtime_stop_at_shutdown(&owner);
    assert(stops == want_stops);
    assert(late_tries == 1);
    assert(waited_ms == want_ms);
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
    /* An earlier session left the region protected, and its late try releases it. */
    late_try_releases = true;
    shut_down(true, 1, 0, 1, 0, "");
    return 0;
}
"""


class Gp100ShutdownTests(unittest.TestCase):
    def test_a_protected_region_gets_more_time_and_is_reported(self) -> None:
        source = "\n".join((
            FIXTURE,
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
