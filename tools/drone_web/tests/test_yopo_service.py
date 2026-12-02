"""Tests for the fixed YOPO stack control (no systemd, no ROS)."""

from __future__ import annotations

import subprocess
import unittest

from drone_web.yopo_service import YOPO_UNIT, YopoService


class FakeRunner:
    def __init__(self, returncode: int = 0, stdout: str = "", stderr: str = "") -> None:
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr
        self.calls: list[tuple[list[str], dict]] = []

    def __call__(self, argv, **kwargs):
        self.calls.append((list(argv), kwargs))
        return subprocess.CompletedProcess(argv, self.returncode, self.stdout, self.stderr)


class YopoServiceTests(unittest.TestCase):
    def test_actions_use_the_fixed_unit(self):
        for action in ("start", "stop", "restart"):
            runner = FakeRunner()
            ok, message = YopoService(runner=runner).action(action)
            self.assertTrue(ok, message)
            argv, kwargs = runner.calls[0]
            self.assertEqual(
                argv, ["systemctl", "--user", action, "--no-block", "drone-yopo.service"]
            )
            self.assertFalse(kwargs.get("shell", False))

    def test_unknown_action_runs_nothing(self):
        runner = FakeRunner()
        ok, message = YopoService(runner=runner).action("exec")
        self.assertFalse(ok)
        self.assertIn("unknown", message)
        self.assertEqual(runner.calls, [])

    def test_systemctl_failure_is_reported(self):
        runner = FakeRunner(returncode=1, stderr="Failed to connect to bus")
        ok, message = YopoService(runner=runner).action("start")
        self.assertFalse(ok)
        self.assertIn("Failed to connect to bus", message)

    def test_timeout_is_reported(self):
        def slow(*args, **kwargs):
            raise subprocess.TimeoutExpired(args, kwargs.get("timeout", 0))

        ok, message = YopoService(runner=slow).action("stop")
        self.assertFalse(ok)
        self.assertIn("timed out", message)

    def test_missing_systemctl_is_reported(self):
        def missing(*args, **kwargs):
            raise FileNotFoundError(args)

        ok, message = YopoService(runner=missing).action("start")
        self.assertFalse(ok)
        self.assertIn("systemctl", message)

    def test_unit_name_is_the_expected_one(self):
        self.assertEqual(YOPO_UNIT, "drone-yopo.service")


if __name__ == "__main__":
    unittest.main()