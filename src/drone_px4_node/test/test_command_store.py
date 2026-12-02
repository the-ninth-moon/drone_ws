"""Tests for the velocity command clamps (no ROS required)."""

from __future__ import annotations

import math
import unittest

from drone_px4_node.command_store import CommandStore


class CommandStoreTests(unittest.TestCase):
    def test_norm_is_clamped_not_just_each_axis(self):
        store = CommandStore(timeout_s=5.0, max_speed_m_s=1.0, max_yaw_rate=1.0)
        store.update(1.0, 1.0, 1.0, 0.0, "base_link")
        command, fresh = store.get()
        self.assertTrue(fresh)
        norm = math.sqrt(command.x**2 + command.y**2 + command.z**2)
        self.assertLessEqual(norm, 1.0 + 1e-9)
        self.assertAlmostEqual(norm, 1.0, places=6)

    def test_commands_within_the_limit_are_untouched(self):
        store = CommandStore(timeout_s=5.0, max_speed_m_s=1.0, max_yaw_rate=1.0)
        store.update(0.3, -0.4, 0.0, 0.5, "base_link")
        command, _ = store.get()
        self.assertAlmostEqual(command.x, 0.3)
        self.assertAlmostEqual(command.y, -0.4)
        self.assertAlmostEqual(command.z, 0.0)
        self.assertAlmostEqual(command.yaw_rate, 0.5)

    def test_yaw_rate_is_clamped(self):
        store = CommandStore(timeout_s=5.0, max_speed_m_s=1.0, max_yaw_rate=0.8)
        store.update(0.0, 0.0, 0.0, 5.0, "base_link")
        command, _ = store.get()
        self.assertAlmostEqual(command.yaw_rate, 0.8)

    def test_command_goes_stale(self):
        store = CommandStore(timeout_s=0.0, max_speed_m_s=1.0, max_yaw_rate=1.0)
        store.update(0.5, 0.0, 0.0, 0.0, "base_link")
        _, fresh = store.get()
        self.assertFalse(fresh)

    def test_unknown_frame_is_rejected(self):
        store = CommandStore(max_speed_m_s=1.0, max_yaw_rate=1.0)
        accepted, reason = store.update(0.1, 0.0, 0.0, 0.0, "map")
        self.assertFalse(accepted)
        self.assertIn("frame_id", reason)


if __name__ == "__main__":
    unittest.main()