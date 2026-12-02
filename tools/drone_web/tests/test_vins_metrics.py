"""Tests for the VINS diagnostics inference helpers (no ROS required)."""

from __future__ import annotations

import unittest

from drone_web.vins_metrics import (
    distance,
    fusion_verdict,
    horizontal_distance,
    quat_angle_deg,
    rate_hz,
)


class QuaternionTests(unittest.TestCase):
    def test_identity_is_zero(self):
        self.assertAlmostEqual(quat_angle_deg((0, 0, 0, 1), (0, 0, 0, 1)), 0.0)

    def test_half_turn_about_z(self):
        self.assertAlmostEqual(quat_angle_deg((0, 0, 0, 1), (0, 0, 1, 0)), 180.0, places=4)

    def test_double_cover_is_the_same_rotation(self):
        self.assertAlmostEqual(quat_angle_deg((0, 0, 0, 1), (0, 0, 0, -1)), 0.0)

    def test_degenerate_is_none(self):
        self.assertIsNone(quat_angle_deg((0, 0, 0, 0), (0, 0, 0, 1)))


class DistanceTests(unittest.TestCase):
    def test_distance(self):
        self.assertAlmostEqual(distance((0, 0, 0), (1, 2, 2)), 3.0)

    def test_horizontal_distance_ignores_altitude(self):
        self.assertAlmostEqual(horizontal_distance((0, 0, 0), (3, 4, 99)), 5.0)


class RateTests(unittest.TestCase):
    def test_one_sample_is_none(self):
        self.assertIsNone(rate_hz([10.0], 10.0))

    def test_rate_over_window(self):
        self.assertAlmostEqual(rate_hz([10.0, 10.5, 11.0], 11.0), 2.0)

    def test_old_samples_are_ignored(self):
        self.assertIsNone(rate_hz([1.0, 2.0], 10.0))


class FusionVerdictTests(unittest.TestCase):
    def test_agreeing_sources_are_fused(self):
        level, _ = fusion_verdict(ev_age_s=0.1, gps_fix=0, delta_h_m=0.2)
        self.assertEqual(level, "fused")

    def test_disagreeing_sources_are_a_mismatch(self):
        level, text = fusion_verdict(ev_age_s=0.1, gps_fix=0, delta_h_m=5.0)
        self.assertEqual(level, "mismatch")
        self.assertIn("5.00", text)

    def test_gps_only(self):
        level, _ = fusion_verdict(ev_age_s=None, gps_fix=0, delta_h_m=None)
        self.assertEqual(level, "gps_only")

    def test_ev_only(self):
        level, _ = fusion_verdict(ev_age_s=0.1, gps_fix=-1, delta_h_m=None)
        self.assertEqual(level, "ev_only")

    def test_no_source(self):
        level, _ = fusion_verdict(ev_age_s=None, gps_fix=-1, delta_h_m=None)
        self.assertEqual(level, "none")

    def test_stale_ev_counts_as_gps_only(self):
        level, _ = fusion_verdict(ev_age_s=5.0, gps_fix=0, delta_h_m=0.1)
        self.assertEqual(level, "gps_only")


if __name__ == "__main__":
    unittest.main()