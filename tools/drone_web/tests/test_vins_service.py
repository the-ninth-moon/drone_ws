"""Tests for the fixed VINS restart used by the legacy control page.

These are deliberately ROS-free: they exercise the exact argv, the error
mapping, and the airborne guard without touching the real user systemd manager.
"""

from __future__ import annotations

import subprocess
import unittest

from drone_web.vins_service import VINS_UNIT, VinsService, restart_blocked_reason


class FakeRunner:
    def __init__(self, returncode: int = 0, stdout: str = "", stderr: str = "") -> None:
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr
        self.calls: list[tuple[list[str], dict]] = []

    def __call__(self, args, **kwargs):
        self.calls.append((list(args), kwargs))
        return subprocess.CompletedProcess(args, self.returncode, self.stdout, self.stderr)


class VinsServiceTests(unittest.TestCase):
    def test_restart_uses_a_fixed_unit_and_no_shell(self):
        runner = FakeRunner()
        ok, message = VinsService(runner=runner).restart()
        self.assertTrue(ok)
        self.assertIn(VINS_UNIT, message)
        self.assertEqual(len(runner.calls), 1)
        argv, kwargs = runner.calls[0]
        # --no-block: the unit's stop can outlast any HTTP timeout.
        self.assertEqual(
            argv, ["systemctl", "--user", "restart", "--no-block", "drone-vins.service"]
        )
        # The browser cannot inject a unit, an argument, or a shell string.
        self.assertFalse(kwargs.get("shell", False))

    def test_restart_reports_systemctl_failure(self):
        runner = FakeRunner(returncode=1, stderr="Failed to connect to bus\n")
        ok, message = VinsService(runner=runner).restart()
        self.assertFalse(ok)
        self.assertIn("Failed to connect to bus", message)

    def test_restart_without_systemctl(self):
        def missing(*_args, **_kwargs):
            raise FileNotFoundError("systemctl")

        ok, message = VinsService(runner=missing).restart()
        self.assertFalse(ok)
        self.assertIn("systemctl", message)

    def test_restart_timeout(self):
        def slow(*args, **kwargs):
            raise subprocess.TimeoutExpired(args, kwargs.get("timeout", 0))

        ok, message = VinsService(runner=slow).restart()
        self.assertFalse(ok)
        self.assertIn("timed out", message)

    def test_airborne_restart_is_refused(self):
        self.assertIsNotNone(restart_blocked_reason(in_air=True))

    def test_ground_restart_is_allowed(self):
        # Allowed even without a healthy PX4 link: recovering the estimator
        # must not depend on the flight controller being connected.
        self.assertIsNone(restart_blocked_reason(in_air=False))


if __name__ == "__main__":
    unittest.main()