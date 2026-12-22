"""Device removal of the DMA maps in rmapi_node.c, with the real functions compiled against host stubs.

1. `nv_rs_rmapi_allocs_unmap_dev` leaves `nv_rs_rmapi_alloc_lock` as it found it: free, and unlocked exactly as
   often as it was locked, for a device without maps, a map with a live record, a map whose record is already gone
   and a map that never mapped anything.
2. `nv_rs_rmapi_allocs_retire_dev` without quiesced DMA reaches the record of every map (`dm->alloc`), so every
   place that fills a map record in sets that pointer together with the token.
"""

import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"

HARNESS = r"""
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint64_t u64;
#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "line %d: %s\n", __LINE__, #cond); exit(1); } } while (0)

struct device { int id; };
struct list_head { int linked; };
struct nv_rs_rmapi_alloc { bool dma_quarantined; int users; int destroyed; };
struct nv_rs_rmapi_dma_map {
    struct nv_rs_rmapi_alloc *alloc;
    u64 alloc_token;
    struct list_head pending_unmap_node;
    struct nv_rs_rmapi_alloc *pending_owner_alloc;
    bool mapped, record_live, unmapped, freed;
};

struct mutex { bool held; unsigned locks, unlocks; };
static struct mutex nv_rs_rmapi_alloc_lock;
static void mutex_lock(struct mutex *m) { CHECK(!m->held); m->held = true; m->locks++; }
static void mutex_unlock(struct mutex *m) { CHECK(m->held); m->held = false; m->unlocks++; }

#define DEFINE_WAIT(name) int name = 0
#define TASK_UNINTERRUPTIBLE 2
static int nv_rs_rmapi_pending_unmap_wq;
static struct list_head nv_rs_rmapi_pending_unmap_list;
static u64 nv_rs_rmapi_total_pending_dma_unmaps;
static bool nv_rs_rmapi_pending_unmap_had_busy;
static int waits;
static void prepare_to_wait(int *wq, int *wait, int state) { (void)wq; (void)wait; (void)state; }
static void schedule(void) { CHECK(!nv_rs_rmapi_alloc_lock.held); waits--; }
static void finish_wait(int *wq, int *wait) { (void)wq; (void)wait; }
static void list_add(struct list_head *node, struct list_head *head) { (void)head; node->linked = 1; }
static void list_del_init(struct list_head *node) { CHECK(node->linked); node->linked = 0; }

static struct nv_rs_rmapi_dma_map *queue[8];
static unsigned queued;
static struct nv_rs_rmapi_dma_map *nv_rs_dma_reg_pop_for_dev(struct device *dev)
{
    CHECK(dev && nv_rs_rmapi_alloc_lock.held);
    return queued ? queue[--queued] : NULL;
}
static bool nv_rs_rmapi_has_pending_unmap_for_dev_locked(struct device *dev)
{
    CHECK(dev && nv_rs_rmapi_alloc_lock.held);
    return waits > 0;
}
static bool nv_rs_rmapi_dma_map_has_mappings(struct nv_rs_rmapi_dma_map *dm) { return dm->mapped; }
static struct nv_rs_rmapi_alloc *records[8];
static struct nv_rs_rmapi_alloc *nv_rs_alloc_reg_retain_any(u64 token)
{
    CHECK(nv_rs_rmapi_alloc_lock.held);
    if (records[token])
        records[token]->users++;
    return records[token];
}
static bool nv_rs_alloc_reg_put_ptr(struct nv_rs_rmapi_alloc *alloc, u64 *charge)
{
    CHECK(nv_rs_rmapi_alloc_lock.held);
    *charge = 0;
    return --alloc->users == 0;
}
static void nv_rs_rmapi_dma_map_unmap_hw(struct nv_rs_rmapi_dma_map *dm, int attrs)
{
    (void)attrs;
    /* A map whose record is gone is unmapped with the lock held, so its pages cannot be freed meanwhile. */
    CHECK(nv_rs_rmapi_alloc_lock.held == (records[dm->alloc_token] == NULL));
    dm->unmapped = true;
}
static void nv_rs_rmapi_pending_unmap_wake(bool kick) { (void)kick; CHECK(!nv_rs_rmapi_alloc_lock.held); }
static void nv_rs_rmapi_dma_map_free_unmapped(struct nv_rs_rmapi_dma_map *dm)
{
    CHECK(!nv_rs_rmapi_alloc_lock.held && dm->unmapped == dm->mapped);
    dm->freed = true;
}
static void nv_rs_rmapi_alloc_destroy(struct nv_rs_rmapi_alloc *alloc, u64 charge)
{
    (void)charge;
    CHECK(!nv_rs_rmapi_alloc_lock.held);
    alloc->destroyed++;
}

/* SLICE */

int main(void)
{
    struct device dev = { 1 };
    struct nv_rs_rmapi_alloc live = { .users = 1 }, last = { .users = 0 }, kept = { .users = 1 };
    struct nv_rs_rmapi_dma_map a = { .alloc = &live, .alloc_token = 1, .mapped = true };
    struct nv_rs_rmapi_dma_map b = { .alloc_token = 2, .mapped = true };
    struct nv_rs_rmapi_dma_map c = { .alloc = &last, .alloc_token = 3, .mapped = true };
    struct nv_rs_rmapi_dma_map d = { .alloc_token = 4 };
    struct nv_rs_rmapi_dma_map e = { .alloc = &kept, .alloc_token = 5, .mapped = true };

    nv_rs_rmapi_allocs_unmap_dev(&dev);
    CHECK(!nv_rs_rmapi_alloc_lock.held && nv_rs_rmapi_alloc_lock.locks == nv_rs_rmapi_alloc_lock.unlocks);

    records[1] = &live;
    records[3] = &last;
    queue[queued++] = &a;
    queue[queued++] = &b;
    queue[queued++] = &c;
    queue[queued++] = &d;
    waits = 1;
    nv_rs_rmapi_allocs_retire_dev(&dev, true);
    CHECK(!nv_rs_rmapi_alloc_lock.held && nv_rs_rmapi_alloc_lock.locks == nv_rs_rmapi_alloc_lock.unlocks);
    CHECK(a.freed && b.freed && c.freed && d.freed && waits == 0);
    CHECK(!live.destroyed && live.users == 1 && last.destroyed == 1);
    CHECK(nv_rs_rmapi_total_pending_dma_unmaps == 0);

    records[5] = &kept;
    queue[queued++] = &e;
    nv_rs_rmapi_allocs_retire_dev(&dev, false);
    CHECK(kept.dma_quarantined && !e.unmapped && !e.freed && !nv_rs_rmapi_alloc_lock.held);
    return 0;
}
"""


class RmapiRetireDevTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = SOURCE.read_text(encoding="utf-8")

    def _function(self, name: str) -> str:
        match = re.search(rf"^static void {name}\([^;{{]*\)\n\{{.*?^\}}", self.text, re.M | re.S)
        self.assertIsNotNone(match, f"failed to extract {name}")
        return match.group(0)

    def test_unmap_and_retire_balance_the_lock(self):
        cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc")
        if cc is None:
            self.skipTest("no C compiler")
        functions = "\n".join(
            self._function(name) for name in ("nv_rs_rmapi_allocs_unmap_dev", "nv_rs_rmapi_allocs_retire_dev")
        )
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "retire_dev.c"
            binary = Path(directory) / "retire_dev"
            source.write_text(HARNESS.replace("/* SLICE */", functions), encoding="utf-8")
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", source, "-o", binary], check=True)
            result = subprocess.run([binary], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr or result.stdout)

    def test_every_map_record_names_its_allocation(self):
        tokens = [m.start() for m in re.finditer(r"\bdm->alloc_token = ", self.text)]
        self.assertTrue(tokens)
        for at in tokens:
            before = self.text[self.text.rfind("dm->dev = ", 0, at):at]
            line = self.text.count("\n", 0, at) + 1
            self.assertIn("dm->alloc = alloc;", before, f"rmapi_node.c:{line} sets the token without the record")


if __name__ == "__main__":
    unittest.main()
