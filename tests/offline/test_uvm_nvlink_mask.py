"""UVM gets the NVLink mask of a Maxwell or Pascal GPU from `nvlink_mask_for_uvm`, which reads a GP100's links.

No host test can run an activation, so this checks the source. The mask itself is checked in `gpu_tests.rs`."""

import re
import unittest
from pathlib import Path

NODE = Path(__file__).resolve().parents[2] / "src/nvidia/kernel/rmapi_node.rs"


class UvmNvlinkMaskTests(unittest.TestCase):
    def test_the_registration_takes_the_mask_that_was_just_read(self):
        source = NODE.read_text(encoding="utf-8")
        body = re.search(r"unsafe fn activate_legacy_runtime\(.*?^}$", source, re.M | re.S)[0]
        code = " ".join(re.sub(r"//[^\n]*", "", body).split())
        self.assertRegex(code, r"let legacy_nvlink_mask = [^;]*\|f\| f\.nvlink_mask_for_uvm\(try_rd\)\);")
        self.assertRegex(code, r"register_live_legacy_gpu\([^;]* legacy_nvlink_mask,")


if __name__ == "__main__":
    unittest.main()
