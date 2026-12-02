"""Heading conversion for the V1 telemetry field ``heading_deg``."""

from __future__ import annotations

import math
import unittest

from drone_client.enu_heading import heading_from_quaternion


def quaternion_for_enu_yaw(degrees: float) -> tuple[float, float, float, float]:
    half = math.radians(degrees) / 2.0
    return math.cos(half), 0.0, 0.0, math.sin(half)


class HeadingTests(unittest.TestCase):
    def test_enu_yaw_maps_to_compass_heading(self) -> None:
        # ENU yaw 0 faces east => compass 90; yaw 90 faces north => compass 0.
        cases = {0.0: 90.0, 90.0: 0.0, 180.0: 270.0, 270.0: 180.0, -90.0: 180.0}
        for yaw, expected in cases.items():
            with self.subTest(yaw=yaw):
                heading = heading_from_quaternion(*quaternion_for_enu_yaw(yaw))
                self.assertIsNotNone(heading)
                self.assertAlmostEqual(heading, expected, places=6)

    def test_unit_norm_is_enforced(self) -> None:
        heading = heading_from_quaternion(*quaternion_for_enu_yaw(90.0))
        scaled = tuple(value * 3.7 for value in quaternion_for_enu_yaw(90.0))
        self.assertAlmostEqual(heading_from_quaternion(*scaled), heading, places=6)

    def test_unusable_quaternions_report_unknown(self) -> None:
        self.assertIsNone(heading_from_quaternion(0.0, 0.0, 0.0, 0.0))
        self.assertIsNone(heading_from_quaternion(float("nan"), 0.0, 0.0, 0.0))
        self.assertIsNone(heading_from_quaternion(float("inf"), 0.0, 0.0, 0.0))

    def test_heading_stays_within_one_turn(self) -> None:
        for yaw in range(-360, 361, 7):
            heading = heading_from_quaternion(*quaternion_for_enu_yaw(yaw))
            self.assertIsNotNone(heading)
            self.assertGreaterEqual(heading, 0.0)
            self.assertLess(heading, 360.0)


if __name__ == "__main__":
    unittest.main()
