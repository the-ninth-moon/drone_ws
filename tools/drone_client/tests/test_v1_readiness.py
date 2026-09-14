from __future__ import annotations

import unittest

from drone_client.v1_readiness import stable_airborne_ready


class VelocityControlReadinessTests(unittest.TestCase):
    def test_small_takeoff_height_deviation_is_not_an_input_to_the_gate(self) -> None:
        ready, since = stable_airborne_ready(
            state_is_fresh=True, armed=True, in_air=True, failsafe=None,
            vertical_speed_enu_m_s=0.12, stable_since=10.0, now=10.5,
        )
        self.assertTrue(ready)
        self.assertEqual(since, 10.0)

    def test_climbing_or_landing_resets_the_stability_period(self) -> None:
        ready, since = stable_airborne_ready(
            state_is_fresh=True, armed=True, in_air=True, failsafe=None,
            vertical_speed_enu_m_s=0.36, stable_since=10.0, now=11.0,
        )
        self.assertFalse(ready)
        self.assertIsNone(since)

    def test_known_failsafe_blocks_control(self) -> None:
        ready, since = stable_airborne_ready(
            state_is_fresh=True, armed=True, in_air=True, failsafe=True,
            vertical_speed_enu_m_s=0.0, stable_since=10.0, now=11.0,
        )
        self.assertFalse(ready)
        self.assertIsNone(since)
