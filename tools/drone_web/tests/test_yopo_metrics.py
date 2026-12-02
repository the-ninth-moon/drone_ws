"""Tests for the YOPO stack verdict helpers (no ROS required)."""

from __future__ import annotations

import unittest

from drone_web.yopo_metrics import stack_verdict


class StackVerdictTests(unittest.TestCase):
    def verdict(self, **kwargs):
        defaults = dict(
            yopo_trackable=True,
            yopo_age_s=0.05,
            goal_age_s=None,
            odom_age_s=0.05,
            depth_age_s=0.05,
            cmd_age_s=None,
        )
        defaults.update(kwargs)
        return stack_verdict(**defaults)

    def test_nothing_running(self):
        self.assertEqual(
            self.verdict(yopo_age_s=None, odom_age_s=None, depth_age_s=None)[0], "off"
        )

    def test_missing_depth_is_reported_before_anything_else(self):
        self.assertEqual(self.verdict(depth_age_s=None)[0], "no_depth")
        self.assertEqual(self.verdict(depth_age_s=5.0)[0], "no_depth")

    def test_missing_odometry(self):
        self.assertEqual(self.verdict(odom_age_s=None)[0], "no_odom")

    def test_policy_node_not_publishing(self):
        # Depth and odom flow but YOPO publishes nothing: the bridge alone must
        # not look like a healthy policy node.
        self.assertEqual(self.verdict(yopo_age_s=None)[0], "no_yopo")
        self.assertEqual(self.verdict(yopo_age_s=3.0)[0], "no_yopo")

    def test_untrackable_policy_skips_that_check(self):
        self.assertEqual(
            self.verdict(yopo_trackable=False, yopo_age_s=None)[0], "no_goal"
        )

    def test_waiting_for_goal(self):
        self.assertEqual(self.verdict(goal_age_s=None)[0], "no_goal")

    def test_controlling_when_cmd_is_fresh(self):
        self.assertEqual(
            self.verdict(goal_age_s=1.0, cmd_age_s=0.1)[0], "controlling"
        )

    def test_goal_without_output(self):
        self.assertEqual(
            self.verdict(goal_age_s=1.0, cmd_age_s=None)[0], "waiting_cmd"
        )
        self.assertEqual(
            self.verdict(goal_age_s=1.0, cmd_age_s=3.0)[0], "waiting_cmd"
        )


if __name__ == "__main__":
    unittest.main()