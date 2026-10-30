"""Tests for the whitelisted reboot/positioning profiles (no ROS, no PX4)."""

from __future__ import annotations

import subprocess
import unittest

from drone_web.reboot_profiles import PROFILES, RebootProfiles


class FakeRunner:
    def __init__(self, returncode: int = 0, stdout: str = "", stderr: str = "") -> None:
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr
        self.calls: list[tuple[list[str], dict]] = []

    def __call__(self, argv, **kwargs):
        self.calls.append((list(argv), kwargs))
        return subprocess.CompletedProcess(argv, self.returncode, self.stdout, self.stderr)


class RebootProfileTests(unittest.TestCase):
    def test_profiles_are_the_expected_whitelist(self):
        self.assertEqual(sorted(PROFILES), ["gps", "hybrid", "vins"])

    def test_apply_uses_the_whitelisted_preset(self):
        runner = FakeRunner()
        ok, message = RebootProfiles(runner=runner).apply("gps")
        self.assertTrue(ok, message)
        argv, kwargs = runner.calls[0]
        self.assertTrue(argv[0].endswith("python3") or "python" in argv[0])
        self.assertTrue(argv[1].endswith("vins_px4_params.py"))
        self.assertEqual(argv[2:], ["--preset", "gps", "--apply"])
        self.assertFalse(kwargs.get("shell", False))

    def test_hybrid_maps_to_its_own_preset(self):
        runner = FakeRunner()
        RebootProfiles(runner=runner).apply("hybrid")
        self.assertEqual(runner.calls[0][0][2:], ["--preset", "hybrid", "--apply"])

    def test_vins_maps_to_its_own_preset(self):
        runner = FakeRunner()
        RebootProfiles(runner=runner).apply("vins")
        self.assertEqual(runner.calls[0][0][2:], ["--preset", "vins", "--apply"])

    def test_unknown_profile_is_rejected_without_running_anything(self):
        runner = FakeRunner()
        ok, message = RebootProfiles(runner=runner).apply("rm -rf")
        self.assertFalse(ok)
        self.assertIn("unknown", message)
        self.assertEqual(runner.calls, [])

    def test_parameter_write_failure_is_reported(self):
        runner = FakeRunner(returncode=1, stderr="ERROR: PX4 not connected within 15s")
        ok, message = RebootProfiles(runner=runner).apply("gps")
        self.assertFalse(ok)
        self.assertIn("PX4 not connected", message)

    def test_timeout_is_reported(self):
        def slow(*args, **kwargs):
            raise subprocess.TimeoutExpired(args, kwargs.get("timeout", 0))

        ok, message = RebootProfiles(runner=slow).apply("gps")
        self.assertFalse(ok)
        self.assertIn("timed out", message)

    def test_missing_tool_is_reported(self):
        def missing(*args, **kwargs):
            raise FileNotFoundError(args)

        ok, message = RebootProfiles(runner=missing).apply("gps")
        self.assertFalse(ok)
        self.assertIn("not found", message)


if __name__ == "__main__":
    unittest.main()