"""The deferred RC worker tells the Rust side of the end of every request (kernel-open/nvidia/
rmapi_node.c).

The other programs of a GP100 whose graphics engine is lost are told one by one: a poll queues one
request, and the end of that request asks for the next poll. A request that ends without a word
would end this chain, also when it was cancelled, stale, given up or never got a slot.
"""

from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
_VM_TESTS = str(ROOT / "tests/vm")
if _VM_TESTS not in sys.path:
    sys.path.insert(0, _VM_TESTS)
from cc_helper import run_probe  # noqa: E402
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
struct work_struct { int unused; };
#define NV_RS_RMAPI_MAX_GPUS 32
#define NV_RS_SYSTEM_DFL_WQ 0
#define DEFINE_SPINLOCK(name) int name
#define DECLARE_WAIT_QUEUE_HEAD(name) int name
#define DECLARE_WORK(name, fn) struct work_struct name
#define spin_lock_irqsave(lock, flags) ((void)(lock), (flags) = 0)
#define spin_unlock_irqrestore(lock, flags) ((void)(lock), (void)(flags))
#define queue_work(wq, work) ((void)(work))
#define wake_up_all(wq) ((void)(wq))
#define wait_event(wq, condition) ((void)(wq), (void)(condition))
#define pr_err log_line
#define pr_err_ratelimited log_line
#define GPU 0x100u
#define OTHER_GPU 0x200u

static void *nv_rs_rmapi_state;
static int nv_rs_rmapi_lock;
static bool locked;
static u32 handled, ended, polled, retries_left;
static bool ended_unlocked, cancel_in_flight, cancel_while_asleep, purge_while_asleep;
/* The groups on a lost graphics engine: the end of a request asks for a poll, which queues one. */
static u32 groups_left;

static void log_line(const char *format, ...) { (void)format; }
static void nv_rs_rmapi_lock_acquire(void) { locked = true; }
static void mutex_unlock(int *lock) { (void)lock; locked = false; }
static void msleep(unsigned int ms);
static u32 nv_rs_rmapi_handle_rc_fault_ex(u32 gpu_id, bool deferred, u64 runtime_gen, u64 inst_ptr,
                                          u64 fault_info, u32 xid_code, u32 warp_esr,
                                          bool *retry_out);
static void nv_rs_rmapi_rc_request_ended(u32 gpu_id);
static void nv_rs_rmapi_service_interrupts_for_gpu(u32 gpu_id);
/* WORKER */

static void msleep(unsigned int ms)
{
    (void)ms;
    if (cancel_while_asleep)
        nv_rs_rmapi_cancel_pgraph_rc_faults_for_inst(GPU, 0x1000);
    if (purge_while_asleep)
        nv_rs_rmapi_purge_pgraph_rc_gpu(GPU);
}

/* A cancelled request has no instance, a stale one is of a channel that is gone. An interrupt
 * thread that cannot be held asks for another try. */
static u32 nv_rs_rmapi_handle_rc_fault_ex(u32 gpu_id, bool deferred, u64 runtime_gen, u64 inst_ptr,
                                          u64 fault_info, u32 xid_code, u32 warp_esr,
                                          bool *retry_out)
{
    (void)gpu_id; (void)deferred; (void)runtime_gen; (void)fault_info; (void)xid_code;
    (void)warp_esr;
    *retry_out = false;
    if (!inst_ptr)
        return 0;
    if (cancel_in_flight)
        nv_rs_rmapi_cancel_pgraph_rc_faults_for_inst(gpu_id, inst_ptr);
    if (nv_rs_pgraph_rc_inflight_is_stale())
        return 0;
    if (retries_left) {
        retries_left--;
        *retry_out = true;
        return 0;
    }
    handled++;
    return 1;
}

static void nv_rs_rmapi_rc_request_ended(u32 gpu_id)
{
    ended++;
    ended_unlocked |= !locked;
    if (gpu_id == GPU && groups_left)
        nv_rs_rmapi_pgraph_rc_request_poll(gpu_id);
}

static void nv_rs_rmapi_service_interrupts_for_gpu(u32 gpu_id)
{
    polled++;
    if (gpu_id == GPU && groups_left) {
        u64 slot = nv_rs_rmapi_pgraph_rc_reserve_slot(GPU, true);
        if (slot) {
            nv_rs_rmapi_schedule_pgraph_rc_fault(GPU, 1, 0x100000 + groups_left, 45, 0, 0, 0, slot);
            groups_left--;
        }
    }
}

static void reset(void)
{
    nv_rs_pgraph_rc_reset_all_locked();
    nv_rs_pgraph_rc_stopping = false;
    handled = ended = polled = retries_left = groups_left = 0;
    ended_unlocked = cancel_in_flight = cancel_while_asleep = purge_while_asleep = false;
}

static void fault(u32 gpu_id, u64 inst_ptr)
{
    nv_rs_rmapi_schedule_pgraph_rc_fault(gpu_id, 1, inst_ptr, 13, 1, 0, 0, 0);
}

static int check(const char *what, u32 want_handled, u32 want_ended)
{
    nv_rs_pgraph_rc_work_fn(NULL);
    if (handled == want_handled && ended == want_ended && !ended_unlocked && !locked)
        return 0;
    printf("%s: handled %u want %u, ended %u want %u, unlocked %d\n", what, handled, want_handled,
           ended, want_ended, ended_unlocked);
    return 1;
}

int main(void)
{
    int bad = 0;
    u32 i;

    nv_rs_rmapi_state = &bad;
    reset();
    fault(GPU, 0x1000);
    bad |= check("a request", 1, 1);

    reset();
    fault(GPU, 0x1000);
    nv_rs_rmapi_cancel_pgraph_rc_faults_for_inst(GPU, 0x1000);
    bad |= check("a cancelled request", 0, 1);

    reset();
    fault(GPU, 0x1000);
    cancel_in_flight = true;
    bad |= check("a stale request", 0, 1);

    /* Each try ends once, and the next one is a request of its own. */
    reset();
    fault(GPU, 0x1000);
    retries_left = 2;
    bad |= check("a request that is tried again", 1, 3);

    reset();
    fault(GPU, 0x1000);
    retries_left = 100;
    bad |= check("a request that is given up", 0, 1 + NV_RS_PGRAPH_RC_MAX_QUIESCE_RETRIES);

    reset();
    fault(GPU, 0x1000);
    retries_left = 1;
    cancel_while_asleep = true;
    bad |= check("a request that is cancelled before its next try", 0, 1);

    reset();
    fault(GPU, 0x1000);
    retries_left = 1;
    purge_while_asleep = true;
    bad |= check("a request whose queue is emptied before its next try", 0, 1);

    /* A full queue: the lost request had no slot, the 64 others end and each says so. */
    reset();
    for (i = 0; i < NV_RS_PGRAPH_RC_GPU_RING_CAP + 1u; i++)
        fault(GPU, 0x1000 + i);
    bad |= check("a full queue", NV_RS_PGRAPH_RC_GPU_RING_CAP, NV_RS_PGRAPH_RC_GPU_RING_CAP);

    /* Lost graphics: a cancelled request starts the chain, every group is told, and it ends. */
    reset();
    fault(GPU, 0x1000);
    fault(OTHER_GPU, 0x2000);
    nv_rs_rmapi_cancel_pgraph_rc_faults_for_inst(GPU, 0x1000);
    groups_left = 100;
    bad |= check("the groups of a lost graphics engine", 101, 102);
    if (groups_left || polled != 100) {
        printf("the groups of a lost graphics engine: %u left after %u polls\n", groups_left,
               polled);
        bad = 1;
    }

    /* With a full queue the poll waits for a slot, and no group is forgotten. */
    reset();
    for (i = 0; i < NV_RS_PGRAPH_RC_GPU_RING_CAP + 1u; i++)
        fault(GPU, 0x1000 + i);
    groups_left = 100;
    bad |= check("the groups of a lost graphics engine behind a full queue",
                 NV_RS_PGRAPH_RC_GPU_RING_CAP + 100, NV_RS_PGRAPH_RC_GPU_RING_CAP + 100);
    if (groups_left) {
        printf("behind a full queue: %u left\n", groups_left);
        bad = 1;
    }
    fflush(stdout);
    assert(!bad);
    return 0;
}
"""


class RcWorkerTests(unittest.TestCase):
    def test_every_request_says_that_it_ended(self):
        cc = shutil.which("cc") or shutil.which("gcc")
        if cc is None:
            self.skipTest("no C compiler")
        worker = re.search(
            r"^#define NV_RS_PGRAPH_RC_GPU_RING_CAP .*?(?=^#endif)",
            SOURCE.read_text(), re.M | re.S)
        self.assertIsNotNone(worker)
        harness = HARNESS.replace("/* WORKER */", worker.group())
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "worker.c"
            binary = Path(directory) / "worker"
            source.write_text(harness)
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Werror", source, "-o", binary], check=True)
            run_probe(binary, "rmapi_rc_worker")


if __name__ == "__main__":
    unittest.main()
