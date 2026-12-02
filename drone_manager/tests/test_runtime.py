from __future__ import annotations
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from drone_manager.backend.catalog import Catalog
from drone_manager.backend.runtime import Runtime

ROOT = Path(__file__).resolve().parents[1]

class FakeRunner:
    def __init__(self): self.calls = []
    def __call__(self, args, **kwargs):
        self.calls.append(args)
        if args[2] == "show": return subprocess.CompletedProcess(args, 0, "LoadState=loaded\nActiveState=active\nSubState=running\nMainPID=123\nActiveEnterTimestamp=now\nResult=success\n", "")
        if args[2] == "is-enabled": return subprocess.CompletedProcess(args, 0, "enabled\n", "")
        return subprocess.CompletedProcess(args, 0, "", "")

class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.catalog = Catalog(ROOT / "config" / "tasks.json")
        self.runner = FakeRunner()
        self.runtime = Runtime(self.catalog, self.runner)
    def test_catalogue_has_expected_safe_tasks(self):
        self.assertEqual(self.catalog.get("hardware").unit, "drone-hardware.service")
        self.assertEqual(self.catalog.get("hardware").launcher, "run_hardware.sh")
        self.assertEqual(self.catalog.get("vins_hardware").unit, "drone-vins.service")
        self.assertTrue(self.catalog.get("vins_hardware").autostart_allowed)
        # The legacy page hosts the fixed VINS restart entry, so it may be
        # selected for boot from the manager page like the other hardware tasks.
        self.assertEqual(self.catalog.get("legacy_web").unit, "drone-legacy-web.service")
        self.assertTrue(self.catalog.get("legacy_web").autostart_allowed)
        self.assertFalse(self.catalog.get("sitl").autostart_allowed)
        # Autonomy can be selected for boot from the manager page, but the
        # install script never enables it: starting the policy stack is still
        # an explicit operator decision.
        self.assertEqual(self.catalog.get("yopo_hardware").unit, "drone-yopo.service")
        self.assertTrue(self.catalog.get("yopo_hardware").autostart_allowed)
        self.assertGreaterEqual(len(self.catalog.catalog_only), 5)
    def test_actions_are_allowlisted(self):
        self.runtime.action("hardware", "restart")
        self.assertEqual(self.runner.calls[-1], ["systemctl", "--user", "restart", "drone-hardware.service"])
        with self.assertRaises(ValueError): self.runtime.action("hardware", "exec")
        with self.assertRaises(ValueError): self.runtime.action("not-a-task", "start")
    def test_status_uses_property_names_not_command_output_order(self):
        status = self.runtime.task_status(self.catalog.get("hardware"))
        self.assertEqual(status["active_state"], "active")
        self.assertEqual(status["main_pid"], "123")
    def test_simulation_cannot_be_enabled_at_boot(self):
        with self.assertRaises(ValueError): self.runtime.set_task_autostart("sitl", True)
    def test_autostart_reports_missing_unit(self):
        class NotFoundRunner(FakeRunner):
            def __call__(self, args, **kwargs):
                self.calls.append(args)
                if args[2] == "show":
                    return subprocess.CompletedProcess(args, 0, "LoadState=not-found\nActiveState=inactive\nSubState=dead\nMainPID=0\nActiveEnterTimestamp=\nResult=\n", "")
                return subprocess.CompletedProcess(args, 1, "", "")
        runtime = Runtime(self.catalog, NotFoundRunner())
        with self.assertRaises(ValueError) as ctx: runtime.set_task_autostart("vins_hardware", True)
        self.assertIn("not installed", str(ctx.exception))
        self.assertIn("drone_manager/scripts/install", str(ctx.exception))
    def test_legacy_page_can_be_selected_for_boot(self):
        self.runtime.set_task_autostart("legacy_web", True)
        self.assertEqual(self.runner.calls[-1], ["systemctl", "--user", "enable", "drone-legacy-web.service"])
        self.runtime.set_task_autostart("legacy_web", False)
        self.assertEqual(self.runner.calls[-1], ["systemctl", "--user", "disable", "drone-legacy-web.service"])
    def test_force_stop_requires_exact_confirmation(self):
        with self.assertRaises(ValueError): self.runtime.force_stop("hardware", "yes")
        self.runtime.force_stop("hardware", "FORCE STOP hardware")
        self.assertIn("kill", self.runner.calls[-2])
    def test_legacy_scan_is_workspace_and_marker_scoped(self):
        with tempfile.TemporaryDirectory() as raw:
            root = Path(raw)
            good = root / "42"; good.mkdir(); (good / "status").write_text("Name:x\nUid:\t%d\t%d\t%d\t%d\n" % ((__import__('os').getuid(),) * 4)); (good / "cmdline").write_bytes(b"python3\0/home/nvidia/drone_ws/tools/drone_web/app.py\0")
            ignored = root / "43"; ignored.mkdir(); (ignored / "status").write_text("Name:x\nUid:\t%d\t%d\t%d\t%d\n" % ((0,) * 4)); (ignored / "cmdline").write_bytes(b"python3\0/home/nvidia/drone_ws/tools/drone_web/app.py\0")
            found = Runtime(self.catalog, self.runner, root).legacy_processes()
        self.assertEqual([item["pid"] for item in found], [42])

    def test_dsh_web_url_comes_from_the_unit_journal(self):
        # dsh prints the login URL (with a fresh token) on stdout; the manager
        # page hands that link to the phone.
        seen = []
        def runner(args, **kwargs):
            seen.append(args)
            if args[0] == "journalctl":
                return subprocess.CompletedProcess(args, 0, "dsh web: http://10.0.0.5:3080/?token=old\nnoise\ndsh web: http://10.0.0.5:3080/?token=NEW-abc_1\n", "")
            return subprocess.CompletedProcess(args, 0, "", "")
        runtime = Runtime(self.catalog, runner)
        self.assertEqual(runtime.dsh_web_url(), "http://10.0.0.5:3080/?token=NEW-abc_1")
        self.assertIn("drone-dshweb.service", seen[0])
    def test_dsh_web_url_is_empty_without_a_printed_url(self):
        self.assertEqual(self.runtime.dsh_web_url(), "")

if __name__ == "__main__": unittest.main()
