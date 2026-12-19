"""/proc/driver/nvidia/params, warnings/README and patches/README text against goldens.

Compiles tests/procfs-params/fixture.c, which renders kernel-open/nvidia/procfs_params.h on the host.
params-stock-580.golden is stock 580.196.07's params with default options [O]; with nvdriver's options
set to the same meaning, nvdriver's text may differ from it only in ModifyDeviceFiles (procfs_params.h).
"""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
GOLD = ROOT / "tests/procfs-params"


@unittest.skipUnless(shutil.which("cc"), "requires cc")
class ProcfsParams(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory()
        cls.fixture = Path(cls._tmp.name) / "fixture"
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        str(GOLD / "fixture.c"), "-o", str(cls.fixture)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def render(self, mode):
        return subprocess.run([str(self.fixture), mode], check=True,
                              capture_output=True, text=True).stdout

    def golden(self, name):
        return (GOLD / name).read_text()

    def test_params_with_nvdriver_defaults(self):
        self.assertEqual(self.render("default"), self.golden("params-default.golden"))

    def test_params_follow_nvdriver_options(self):
        self.assertEqual(self.render("options"), self.golden("params-options.golden"))

    def test_params_match_stock_except_modify_device_files(self):
        stock = self.golden("params-stock-580.golden").splitlines()
        ours = self.render("stock-options").splitlines()
        self.assertIn("ModifyDeviceFiles: 1", stock)
        self.assertIn("ModifyDeviceFiles: 0", ours)
        keep = lambda lines: [l for l in lines if not l.startswith("ModifyDeviceFiles: ")]
        self.assertEqual(keep(ours), keep(stock))
        # 35 nv_parms DWORDs, then the 7 string parameters
        self.assertEqual(len(ours), 42)

    def test_readmes(self):
        self.assertEqual(self.render("warnings-readme"), self.golden("warnings-README.golden"))
        self.assertEqual(self.render("patches-readme"), self.golden("patches-README.golden"))

    def test_device_file_params_and_initial_devnode_mode(self):
        out = self.render("device-file-options").splitlines()
        self.assertIn("DeviceFileUID: 1000", out)
        self.assertIn("DeviceFileGID: 44", out)
        # 07660 masked to rw bits (0660 = 432 decimal)
        self.assertIn("DeviceFileMode: 432", out)

        zero_out = self.render("device-file-zero").splitlines()
        self.assertIn("DeviceFileUID: 0", zero_out)
        self.assertIn("DeviceFileGID: 0", zero_out)
        self.assertIn("DeviceFileMode: 0", zero_out)

        cases = [
            ("0666", "0", "0", "0666"),
            ("0", "0", "0", "0600"),
            ("0111", "0", "0", "0600"),
            ("0400", "0", "0", "0400"),
            ("0600", "0", "0", "0600"),
            ("0660", "0", "0", "0660"),
            ("07777", "0", "0", "0666"),
            ("0666", "0", "44", "0600"),
            ("0666", "1000", "0", "0600"),
            ("0660", "1000", "44", "0600"),
        ]
        for cfg, uid, gid, expected in cases:
            got = subprocess.run(
                [str(self.fixture), "devnode-mode", cfg, uid, gid],
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            self.assertEqual(got, expected, f"mode={cfg} uid={uid} gid={gid}")

        rmapi_src = (ROOT / "kernel-open/nvidia/rmapi_node.c").read_text(encoding="utf-8")
        uvm_src = (ROOT / "kernel-open/nvidia/uvm_node.c").read_text(encoding="utf-8")
        modeset_src = (ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c").read_text(encoding="utf-8")
        self.assertIn("*mode = nv_rs_device_file_initial_mode();", rmapi_src)
        self.assertIn("node->misc.mode = nv_rs_device_file_initial_mode();", rmapi_src)
        self.assertIn("nv_rs_rmapi_device.mode = nv_rs_device_file_initial_mode();", rmapi_src)
        self.assertIn("EXPORT_SYMBOL_GPL(nv_rs_device_file_initial_mode);", rmapi_src)
        self.assertIn("nv_rs_uvm_device.mode = nv_rs_device_file_initial_mode();", uvm_src)
        self.assertIn("nv_rs_modeset_misc.mode = devnode_mode;", modeset_src)
        self.assertIn("nv_rs_modeset_compat_misc.mode = devnode_mode;", modeset_src)
        self.assertNotIn(".mode = 0666", rmapi_src)
        self.assertNotIn(".mode = 0666", uvm_src)
        self.assertNotIn(".mode  = 0666", modeset_src)


if __name__ == "__main__":
    unittest.main()
