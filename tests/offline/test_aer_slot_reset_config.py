#!/usr/bin/env python3
"""Offline C-compile unit test: nv_rs_aer_slot_reset() on a GPU that lost its BARs and command register."""

from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]


def extract_function(rel_path: str, ret_type: str, name: str) -> str:
    source = (ROOT / rel_path).read_text()
    pattern = rf"(?m)^{re.escape(ret_type)} {re.escape(name)}\([^;{{]*\)\n\{{[\s\S]*?\n\}}"
    match = re.search(pattern, source)
    if not match:
        raise AssertionError(f"could not find `{ret_type} {name}` in {rel_path}")
    return match.group()


FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define U16_MAX UINT16_MAX
#define PCI_COMMAND 0x04
#define PCI_COMMAND_MEMORY 0x2
#define PCI_COMMAND_MASTER 0x4
#define PCI_BASE_ADDRESS_0 0x10
#define PCI_BASE_ADDRESS_1 0x14
#define PCI_STD_NUM_BARS 6
#define IORESOURCE_MEM 0x200UL
#define IORESOURCE_MEM_64 0x00100000UL
#define IORESOURCE_UNSET 0x20000000UL
#define PCI_BASE_ADDRESS_MEM_MASK (~0x0fUL)
#define BAR0 (0x10 / 4)
#define BAR1 (0x14 / 4)
#define BAR3 (0x1c / 4)
#define NV_RS_PM_QUARANTINE_NONE 0
#define NV_RS_PM_QUARANTINE_BOOT_IN_PROGRESS 1
#define NV_RS_PM_QUARANTINE_PERMANENT 2
#define dev_err(d, ...) ((void)(d))
#define dev_info(d, ...) ((void)(d))
#define msecs_to_jiffies(ms) (ms)
#define wait_event_timeout(wq, condition, timeout) ((void)(wq), (void)(timeout), (condition))
#define wake_up_all(wq) ((void)(wq))
#define NV_RS_WAIT_TIMEOUT(module, expired, budget_ms, what) ((void)(budget_ms), (expired))

typedef enum { pci_channel_io_normal = 1, pci_channel_io_frozen, pci_channel_io_perm_failure } pci_channel_state_t;
typedef enum { PCI_ERS_RESULT_NEED_RESET = 1, PCI_ERS_RESULT_DISCONNECT, PCI_ERS_RESULT_RECOVERED } pci_ers_result_t;

struct mutex { bool held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = true; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = false; }
static bool mutex_trylock(struct mutex *m) { bool was_held = m->held; m->held = true; return !was_held; }

/* The configuration header of the GPU, and what the PCI core keeps for it. */
struct pci_saved_state { u32 config[16]; };
struct pci_dev {
    int dev;
    u32 config[16];
    u32 saved_config_space[16];
    bool state_saved;
    int enable_cnt;
    unsigned int is_busmaster : 1;
};
struct nv_rs_pci {
    struct pci_dev *pdev;
    struct mutex access;
    struct pci_saved_state *reset_state;
    int refs;
    bool removed, dma_revoked;
};
struct nv_rs_gpu_owner {
    struct nv_rs_pci *pci;
    struct mutex diagnostic_open;
    int diagnostic_wait;
    bool aer_recovering;
};

static struct pci_dev pdev;
static struct nv_rs_pci lease;
static struct nv_rs_gpu_owner owner;
static bool store_fails, load_fails, restore_lost, gone, master_stuck;
static bool diagnostic_only, suspended, runtime_suspended, asleep;
static bool session_open, heap_zeroed, quarantined;
static bool suspend_early, suspend_starts, suspend_at_read, suspend_hangs, open_hangs, boot_hangs;
static bool drops_after_read; /* the link is lost right after a read that found Bus Master on */
static int register_reads, state_restores, suspends_refused, config_accesses;
static int bar_lost; /* a register that the restore does not bring back */

static int pci_read_config_word(struct pci_dev *p, int where, u16 *value)
{
    ++config_accesses;
    *value = gone ? U16_MAX : (u16)(p->config[where / 4] >> (where % 4 * 8));
    if (drops_after_read && !gone && where == PCI_COMMAND && (*value & PCI_COMMAND_MASTER))
        gone = true;
    return 0;
}
/* A write arrives also when the read before it did not: the link can be back by then. */
static int pci_write_config_word(struct pci_dev *p, int where, u16 value)
{
    ++config_accesses;
    assert(where == PCI_COMMAND);
    p->config[1] = value | (master_stuck ? PCI_COMMAND_MASTER : 0);
    return 0;
}
static int pci_read_config_dword(struct pci_dev *p, int where, u32 *value)
{
    ++config_accesses;
    *value = gone ? UINT32_MAX : p->config[where / 4];
    return 0;
}
static const u32 bars[3] = { 0xf0000000, 0xc000000c, 0xe000000c };
/* BAR0 has 32 bits here; pci-fixtures.c has the case of 64 bits. BAR1 and BAR3 have 64 bits, and BAR5 is for I/O. */
static unsigned long pci_resource_flags(struct pci_dev *p, int bar)
{
    (void)p;
    assert(bar == 0 || bar == 1 || bar == 3 || bar == 5); /* never the upper half of a 64-bit BAR */
    return bar == 5 ? 0x100 : IORESOURCE_MEM | (bar ? IORESOURCE_MEM_64 : 0);
}
static uint64_t pci_resource_len(struct pci_dev *p, int bar) { (void)p; return bar == 5 ? 0x80 : 0x1000000; }
static uint64_t pci_bus_address(struct pci_dev *p, int bar)
{
    (void)p;
    assert(bar == 0 || bar == 1 || bar == 3);
    return bars[(bar + 1) / 2] & (u32)PCI_BASE_ADDRESS_MEM_MASK;
}
static void pci_set_master(struct pci_dev *p) { p->config[1] |= PCI_COMMAND_MASTER; p->is_busmaster = 1; }
/* As __pci_set_master(): it writes back what it read, also all ones from a GPU that does not answer. */
static void pci_clear_master(struct pci_dev *p)
{
    ++config_accesses;
    p->is_busmaster = 0;
    if (master_stuck)
        return;
    if (gone)
        p->config[1] = U16_MAX;
    p->config[1] &= ~(u32)PCI_COMMAND_MASTER;
}
/* As pci_enable_device_flags(): only the first user writes the command register. */
static int pci_enable_device_mem(struct pci_dev *p)
{
    if (p->enable_cnt++ == 0)
        p->config[1] |= PCI_COMMAND_MEMORY;
    return 0;
}
static void pci_disable_device(struct pci_dev *p)
{
    assert(p->enable_cnt > 0);
    if (--p->enable_cnt == 0)
        pci_clear_master(p);
}
static int pci_save_state(struct pci_dev *p)
{
    memcpy(p->saved_config_space, p->config, sizeof p->config);
    p->state_saved = true;
    return 0;
}
static void pci_restore_state(struct pci_dev *p)
{
    if (!p->state_saved)
        return;
    assert(!(p->saved_config_space[1] & PCI_COMMAND_MASTER)); /* no DMA before the checks */
    if (!restore_lost)
        memcpy(p->config, p->saved_config_space, sizeof p->config);
    if (bar_lost)
        p->config[bar_lost] = 0;
    p->state_saved = false;
    ++state_restores;
}
static struct pci_saved_state *pci_store_saved_state(struct pci_dev *p)
{
    struct pci_saved_state *state;

    if (!p->state_saved || store_fails)
        return NULL;
    state = malloc(sizeof *state);
    assert(state);
    memcpy(state->config, p->saved_config_space, sizeof state->config);
    return state;
}
static int pci_load_saved_state(struct pci_dev *p, struct pci_saved_state *state)
{
    p->state_saved = false;
    memcpy(p->saved_config_space, state->config, sizeof state->config);
    if (load_fails)
        return -EINVAL;
    p->state_saved = true;
    return 0;
}

static void *pci_get_drvdata(struct pci_dev *p) { (void)p; return &owner; }
static u32 nv_rs_pdev_gpu_id(struct pci_dev *p) { (void)p; return 0x100; }
static void *nv_rs_gpu_owner_state(struct nv_rs_gpu_owner *o) { return o; }
/* The start of nv_rs_pmops_runtime_suspend(), which can run at any time during the callbacks. */
static void runtime_suspend(struct nv_rs_gpu_owner *o)
{
    if (!mutex_trylock(&o->diagnostic_open)) {
        ++suspends_refused;
        return;
    }
    runtime_suspended = true;
    pci_save_state(o->pci->pdev);
    pci_disable_device(o->pci->pdev);
    o->pci->pdev->config[BAR0] = 0; /* asleep, it answers no read */
    mutex_unlock(&o->diagnostic_open);
}
/* slot_reset gets its first lease between the check for a sleeping GPU and the restore. */
static struct nv_rs_pci *nv_rs_gpu_owner_pci_get(struct nv_rs_gpu_owner *o)
{
    if (suspend_starts) {
        suspend_starts = false;
        runtime_suspend(o);
    }
    ++o->pci->refs;
    return o->pci;
}
static void nv_rs_pci_put(struct nv_rs_pci *p) { if (p) --p->refs; }
static bool nv_rs_pci_is_removed(struct nv_rs_pci *p) { return p->removed; }
static bool nv_rs_gpu_owner_runtime_stop_bounded(struct nv_rs_gpu_owner *o, unsigned int ms) { (void)o; (void)ms; return true; }
static void nv_rs_gpu_owner_set_aer_recovering(struct nv_rs_gpu_owner *o, bool on) { o->aer_recovering = on; }
static u32 nv_rs_gpu_pm_quarantine_state(u32 gpu_id)
{
    (void)gpu_id;
    if (suspend_early) { /* slot_reset asks for this first */
        suspend_early = false;
        runtime_suspend(&owner);
    }
    if (boot_hangs) {
        pci_set_master(&pdev); /* what a boot does on its way */
        return NV_RS_PM_QUARANTINE_BOOT_IN_PROGRESS;
    }
    return quarantined ? NV_RS_PM_QUARANTINE_PERMANENT : NV_RS_PM_QUARANTINE_NONE;
}
static void nv_rs_gpu_pm_mark_suspend_teardown_skipped(u32 gpu_id)
{
    (void)gpu_id;
    quarantined |= session_open;
    session_open = heap_zeroed = false;
}
static void nv_rs_gpu_pm_retry_retained_cleanup(u32 gpu_id) { (void)gpu_id; }
static bool nv_rs_gpu_pm_is_suspended(const void *gpu) { (void)gpu; return suspended; }
static bool nv_rs_gpu_pm_is_runtime_suspended(const void *gpu) { (void)gpu; return runtime_suspended; }
static bool nv_rs_ga10x_asleep(u32 gpu_id) { (void)gpu_id; return asleep; }
static bool nv_rs_gpu_is_diagnostic_only(const void *gpu) { (void)gpu; return diagnostic_only; }
static bool nv_rs_pci_is_suspend_dma_revoked(struct nv_rs_pci *p) { return p->dma_revoked; }
static bool nv_rs_pci_clear_suspend_dma_revoked(struct nv_rs_pci *p) { bool was = p->dma_revoked; p->dma_revoked = false; return was; }
static void nv_rs_pci_revoke_bus_master_for_suspend(struct nv_rs_pci *p) { p->dma_revoked = true; pci_clear_master(p->pdev); }
static void nv_rs_rmapi_engine_events_later(void) {}
static int nv_rs_pci_bus_master(struct nv_rs_pci *p, bool enable)
{
    assert(enable && !p->dma_revoked);
    pci_set_master(p->pdev);
    return 0;
}
/* The GPU answers only where the kernel mapped its registers, and may not do DMA before they were read. */
static int nv_rs_gpu_pm_verify_alive(void *gpu)
{
    (void)gpu;
    if (suspend_at_read)
        runtime_suspend(&owner);
    ++register_reads;
    assert(!(pdev.config[1] & PCI_COMMAND_MASTER));
    return (pdev.config[1] & PCI_COMMAND_MEMORY) && pdev.config[BAR0] == bars[0] ? 0 : -ENODEV;
}
static int nv_rs_aer_boot_wait;
"""


CHECKS = r"""
/* A GPU that probe has opened: BARs assigned, memory decoding on, Bus Master as the firmware left it. */
static int probed(bool firmware_master)
{
    free(lease.reset_state);
    pdev = (struct pci_dev){ .enable_cnt = 1, .is_busmaster = firmware_master };
    pdev.config[1] = PCI_COMMAND_MEMORY | (firmware_master ? PCI_COMMAND_MASTER : 0);
    pdev.config[BAR0] = bars[0];
    pdev.config[BAR1] = bars[1];
    pdev.config[BAR3] = bars[2];
    lease = (struct nv_rs_pci){ .pdev = &pdev };
    owner = (struct nv_rs_gpu_owner){ .pci = &lease };
    diagnostic_only = suspended = runtime_suspended = asleep = session_open = quarantined = false;
    suspend_early = suspend_starts = suspend_at_read = suspend_hangs = open_hangs = boot_hangs = false;
    drops_after_read = false;
    load_fails = restore_lost = gone = master_stuck = false;
    bar_lost = 0;
    heap_zeroed = true;
    register_reads = state_restores = suspends_refused = 0;
    return nv_rs_pci_keep_state_for_reset(&lease);
}

/* pcie_do_recovery() calls slot_reset() after every error, since error_detected() asks for it. It resets the link when
 * the channel is frozen; newer kernels than v6.8 also do it after a non-fatal error. */
enum recovery {
    FATAL,                 /* frozen, reset */
    FATAL_KEEPS_CONFIG,    /* the same on a platform that restores the configuration itself */
    NONFATAL_RESET,
    NONFATAL_KEEPS_CONFIG, /* reset and restored by the platform, or no reset at all: slot_reset cannot tell */
};
static pci_ers_result_t recover(enum recovery kind)
{
    bool frozen = kind == FATAL || kind == FATAL_KEEPS_CONFIG;
    int enabled = pdev.enable_cnt - suspend_hangs; /* that suspend gives probe's enable back until the resume */
    pci_ers_result_t result;

    assert(nv_rs_aer_error_detected(&pdev, frozen ? pci_channel_io_frozen : pci_channel_io_normal) ==
           PCI_ERS_RESULT_NEED_RESET);
    if (kind == FATAL || kind == NONFATAL_RESET)
        memset(pdev.config, 0, sizeof pdev.config);
    if (suspend_hangs) /* it holds the lock, and the GPU is off already */
        runtime_suspend(&owner);
    if (suspend_hangs || open_hangs)
        owner.diagnostic_open.held = true;
    config_accesses = 0;
    result = nv_rs_aer_slot_reset(&pdev);
    assert(!(pdev.config[1] & ~(u32)(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER))); /* all ones were never written back */
    assert(master_stuck || gone || pdev.is_busmaster == !!(pdev.config[1] & PCI_COMMAND_MASTER));
    assert(pdev.enable_cnt == enabled); /* unbind takes back one enable, that of probe */
    return result;
}

static bool bars_assigned(void)
{
    return pdev.config[BAR0] == bars[0] && pdev.config[BAR1] == bars[1] && pdev.config[BAR3] == bars[2] &&
           (pdev.config[1] & PCI_COMMAND_MEMORY);
}

static bool master_on(void) { return pdev.config[1] & PCI_COMMAND_MASTER; }

int main(void)
{
    u32 slept[16];
    int i;

    /* Probe leaves the state of `pdev` to suspend and resume, and Bus Master as it was. */
    assert(probed(true) == 0);
    assert(lease.reset_state && !pdev.state_saved && master_on() && bars_assigned());

    /* A reset takes the BARs. They are back at the first register read, with Bus Master still off (asserted in
     * nv_rs_gpu_pm_verify_alive()). The copy also serves a second error. */
    for (i = 1; i <= 2; ++i) {
        assert(recover(i == 1 ? FATAL : NONFATAL_RESET) == PCI_ERS_RESULT_RECOVERED);
        assert(bars_assigned() && master_on() && !pdev.state_saved);
        assert(state_restores == i && register_reads == i && !heap_zeroed);
        heap_zeroed = true;
    }

    /* A diagnostic-only GPU keeps Bus Master off. */
    assert(probed(false) == 0);
    diagnostic_only = true;
    assert(recover(FATAL) == PCI_ERS_RESULT_RECOVERED);
    assert(bars_assigned() && !master_on());

    /* When the BARs are there again nothing is written back, but the next open zeroes the heap. */
    for (i = 0; i < 2; ++i) {
        assert(probed(false) == 0);
        assert(recover(i ? NONFATAL_KEEPS_CONFIG : FATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_RECOVERED);
        assert(state_restores == 0 && !heap_zeroed && bars_assigned() && master_on());
    }

    /* Memory decoding is on again, but one BAR is empty or somewhere else, or only the upper half of its address is
     * wrong: the configuration is put back. */
    for (i = 0; i < 8; ++i) {
        static const int where[8] = { BAR0, BAR1, BAR3, BAR0, BAR1, BAR3, BAR1 + 1, BAR3 + 1 };

        assert(probed(false) == 0);
        pdev.config[where[i]] = i < 3 ? 0 : pdev.config[where[i]] + 0x1000000;
        assert(recover(NONFATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_RECOVERED);
        assert(state_restores == 1 && register_reads == 1 && bars_assigned() && master_on() && !heap_zeroed);
    }

    /* A session that was open across a reset is gone with it, also when the BARs are there again. */
    for (i = FATAL; i <= NONFATAL_KEEPS_CONFIG; ++i) {
        assert(probed(false) == 0);
        session_open = true;
        assert(recover((enum recovery)i) == PCI_ERS_RESULT_DISCONNECT);
        assert(quarantined && !master_on() && register_reads == 0);
    }

    /* A sleeping GPU, one that sleeps with its video memory saved too: the state that its suspend saved is still there
     * for its resume, and a session that was open is gone here as well. No register is read, also when the BARs and
     * memory decoding are there. */
    for (i = 0; i < 24; ++i) {
        enum recovery kind = (enum recovery)(i / 6);
        bool open = i % 6 >= 3;

        assert(probed(false) == 0);
        suspended = i % 3 == 0;
        runtime_suspended = i % 3 == 1;
        asleep = i % 3 == 2;
        session_open = open;
        pdev.config[15] = 0x55;
        assert(pci_save_state(&pdev) == 0);
        pci_disable_device(&pdev);
        memcpy(slept, pdev.saved_config_space, sizeof slept);
        assert(recover(kind) == PCI_ERS_RESULT_DISCONNECT);
        assert(register_reads == 0 && state_restores == 0 && config_accesses == 0);
        assert(pdev.state_saved && !memcmp(slept, pdev.saved_config_space, sizeof slept) && !master_on());
        assert(quarantined == open && !session_open && !heap_zeroed);
        assert(!owner.diagnostic_open.held);
    }

    /* A session that was quarantined before the error: Bus Master is off, and nothing is restored. The configuration of
     * a GPU that also sleeps is left alone. */
    for (i = 0; i < 2; ++i) {
        assert(probed(true) == 0);
        quarantined = true;
        runtime_suspended = i == 1;
        assert(recover(NONFATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_DISCONNECT);
        assert(!master_on() && state_restores == 0 && register_reads == 0 && (config_accesses == 0) == (i == 1));
        assert(!owner.diagnostic_open.held);
    }

    /* A runtime suspend is refused when it starts as soon as slot_reset has the lock, between the check for a sleeping
     * GPU and the restore, and also when it starts before the register read that decides. */
    for (i = 0; i < 3; ++i) {
        assert(probed(false) == 0);
        suspend_starts = i == 0;
        suspend_at_read = i == 1;
        suspend_early = i == 2;
        assert(recover(FATAL) == PCI_ERS_RESULT_RECOVERED);
        assert(suspends_refused == 1 && !runtime_suspended && state_restores == 1 && bars_assigned() && master_on());
    }

    /* A suspend, an open or a boot that does not end: the GPU is given up, and nothing is restored or read. The reset
     * still ended a session that was open, and the next open zeroes the heap. A suspend and an open hold the lock: the
     * GPU may be off, so its configuration is not touched at all. */
    for (i = 0; i < 12; ++i) {
        assert(probed(false) == 0);
        suspend_hangs = i % 3 == 0;
        open_hangs = i % 3 == 1;
        boot_hangs = i % 3 == 2;
        session_open = i % 6 >= 3;
        assert(recover(i < 6 ? FATAL : NONFATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_DISCONNECT);
        assert(state_restores == 0 && register_reads == 0 && !master_on() && owner.diagnostic_open.held == !boot_hangs);
        assert((config_accesses == 0) == !boot_hangs);
        assert(quarantined == (i % 6 >= 3) && !session_open && !heap_zeroed);
    }

    /* The configuration cannot be put back, or the GPU does not answer: it is given up, and no register is read. */
    for (i = 0; i < 7; ++i) {
        store_fails = i == 0;
        assert(probed(false) == (store_fails ? -ENOMEM : 0) && !pdev.state_saved);
        load_fails = i == 1;
        restore_lost = i == 2;
        gone = i == 3;
        bar_lost = i == 4 ? BAR0 : i == 5 ? BAR1 : i == 6 ? BAR3 : 0; /* decoding comes back without this BAR */
        assert(recover(FATAL) == PCI_ERS_RESULT_DISCONNECT && !master_on());
        assert(register_reads == 0 && state_restores == (restore_lost || bar_lost) && !heap_zeroed);
        assert(!gone || pdev.config[1] == 0); /* nothing is written to a GPU that does not answer */
        assert(!owner.diagnostic_open.held);
    }

    /* The link is lost between the read of the command register and the write that turns Bus Master off: what is
     * written is what was read before, without the Bus Master bit (asserted in recover()). */
    assert(probed(false) == 0);
    boot_hangs = drops_after_read = true;
    assert(recover(NONFATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_DISCONNECT && gone);
    assert(state_restores == 0 && register_reads == 0 && !heap_zeroed && !owner.diagnostic_open.held);

    /* Bus Master stays on although it was turned off: the GPU is given up, and no register is read. */
    assert(probed(true) == 0);
    master_stuck = true;
    assert(recover(NONFATAL_KEEPS_CONFIG) == PCI_ERS_RESULT_DISCONNECT);
    assert(register_reads == 0 && !heap_zeroed && !owner.diagnostic_open.held);

    assert(lease.refs == 0 && !lease.access.held && !owner.diagnostic_open.held);
    free(lease.reset_state);
    return 0;
}
"""


class AerSlotResetConfigTests(unittest.TestCase):
    def test_slot_reset_restores_the_configuration_a_reset_cleared(self) -> None:
        driver = "kernel-open/nvidia/pci_driver.c"
        adapter = "kernel-open/nvidia/pci_adapter.c"
        gpu_owner = "kernel-open/nvidia/gpu_owner.c"
        src_text = "\n".join((
            FIXTURE,
            extract_function(adapter, "int", "nv_rs_pci_keep_state_for_reset"),
            extract_function(adapter, "static bool", "nv_rs_pci_decodes_bars"),
            extract_function(adapter, "int", "nv_rs_pci_restore_after_reset"),
            extract_function(gpu_owner, "bool", "nv_rs_gpu_owner_trylock_diagnostic_open"),
            extract_function(gpu_owner, "void", "nv_rs_gpu_owner_unlock_diagnostic_open"),
            extract_function(gpu_owner, "bool", "nv_rs_gpu_owner_lock_diagnostic_open"),
            extract_function(driver, "static pci_ers_result_t", "nv_rs_aer_error_detected"),
            extract_function(driver, "static bool", "nv_rs_aer_asleep"),
            extract_function(driver, "static int", "nv_rs_aer_restore_config"),
            extract_function(driver, "static bool", "nv_rs_aer_clear_master"),
            extract_function(driver, "static pci_ers_result_t", "nv_rs_aer_recover_gpu"),
            extract_function(driver, "static pci_ers_result_t", "nv_rs_aer_slot_reset_locked"),
            extract_function(driver, "static pci_ers_result_t", "nv_rs_aer_slot_reset"),
            CHECKS,
        ))
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "aer_slot_reset_config.c"
            binary = Path(tmp) / "aer_slot_reset_config"
            src.write_text(src_text)
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_probe_keeps_the_configuration_after_the_open(self) -> None:
        source = (ROOT / "kernel-open/nvidia/pci_driver.c").read_text()
        probe = source[source.index("static int nv_rs_probe("):]
        opened = probe.index("nv_rs_pci_open(pdev, &lease)")
        kept = probe.index("nv_rs_pci_keep_state_for_reset(lease)")
        self.assertLess(opened, kept)
        self.assertLess(kept, probe.index("pci_set_drvdata(pdev, owner)"))


if __name__ == "__main__":
    unittest.main()
