"""Protocol-only tests; they run without ROS, MAVSDK, or a UDP socket."""

from __future__ import annotations

import json
import unittest

from drone_client.v1_contract import build_message, new_uuid, parse_message, validate_message


DRONE_ID = "px4-drone-01"
AGENT = "11111111-1111-4111-8111-111111111111"
HUB = "22222222-2222-4222-8222-222222222222"
WINDOW = "33333333-3333-4333-8333-333333333333"
LEASE = "44444444-4444-4444-8444-444444444444"


def envelope(message_type: str, data: dict) -> dict:
    return {
        "version": 1,
        "type": message_type,
        "drone_id": DRONE_ID,
        "session_id": HUB,
        "sequence": 1,
        "timestamp_ms": 1_760_000_000_000,
        "data": data,
    }


class V1ContractTests(unittest.TestCase):
    def test_control_acquire_is_valid(self) -> None:
        message = envelope("control_acquire", {"target_session_id": AGENT, "window_id": WINDOW})
        self.assertEqual(validate_message(message), (True, "ok"))

    def test_velocity_requires_all_axes_and_lease(self) -> None:
        message = envelope("velocity_body", {
            "target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE,
            "forward_m_s": 1.0, "right_m_s": 0.0, "up_m_s": 0.0,
            "yaw_clockwise_rad_s": 0.0,
        })
        self.assertTrue(validate_message(message)[0])
        del message["data"]["lease_id"]
        self.assertFalse(validate_message(message)[0])

    def test_legacy_takeoff_is_rejected_even_at_version_one(self) -> None:
        message = envelope("action", {
            "target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE,
            "action": "takeoff", "altitude_m": 2.0,
        })
        self.assertFalse(validate_message(message)[0])

    def test_non_takeoff_rejects_altitude_parameter(self) -> None:
        message = envelope("action", {
            "target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE,
            "action": "arm", "relative_altitude_m": 2.0,
        })
        self.assertFalse(validate_message(message)[0])

    def test_goto_requires_finite_local_xy_and_rejects_other_params(self) -> None:
        base = {"target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE, "action": "goto"}
        self.assertTrue(validate_message(envelope("action", {**base, "x_m": 12.0, "y_m": -3.0}))[0])
        self.assertTrue(validate_message(envelope("action", {**base, "x_m": 12.0, "y_m": -3.0, "z_m": 2.0}))[0])
        self.assertFalse(validate_message(envelope("action", {**base, "y_m": -3.0}))[0])
        self.assertFalse(validate_message(envelope("action", {**base, "x_m": 2000.0, "y_m": 0.0}))[0])
        self.assertFalse(validate_message(envelope("action", {**base, "x_m": 1.0, "y_m": 2.0, "z_m": 50.0}))[0])
        self.assertFalse(validate_message(envelope("action", {**base, "x_m": 1.0, "y_m": 2.0, "relative_altitude_m": 2.0}))[0])

    def test_goto_parameters_are_invalid_on_other_actions(self) -> None:
        message = envelope("action", {
            "target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE,
            "action": "arm", "x_m": 1.0, "y_m": 2.0,
        })
        self.assertFalse(validate_message(message)[0])

    def test_reboot_is_a_parameterless_v1_action(self) -> None:
        message = envelope("action", {
            "target_session_id": AGENT, "window_id": WINDOW, "lease_id": LEASE,
            "action": "reboot",
        })
        self.assertTrue(validate_message(message)[0])

    def test_duplicate_keys_are_rejected(self) -> None:
        raw = b'{"version":1,"version":1}'
        message, error = parse_message(raw)
        self.assertIsNone(message)
        self.assertIn("duplicate JSON key", error or "")

    def test_builder_makes_complete_canonical_message(self) -> None:
        raw = build_message("control_window", DRONE_ID, AGENT, 7, {
            "window_id": new_uuid(), "valid_for_ms": 300,
        })
        decoded = json.loads(raw)
        self.assertEqual(decoded["version"], 1)
        self.assertEqual(validate_message(decoded), (True, "ok"))


if __name__ == "__main__":
    unittest.main()
