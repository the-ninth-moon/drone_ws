from __future__ import annotations

import unittest

from drone_client.v1_agent_state import V1AgentState


class Clock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        return self.value


class V1AgentStateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = Clock()
        self.agent = V1AgentState("agent", self.clock)
        self.window = self.agent.issue_window()

    def test_window_is_measured_from_agent_issue_time(self) -> None:
        self.clock.value = 0.299
        self.assertIsNone(self.agent.validate_target_and_window("agent", self.window))
        self.clock.value = 0.300
        self.assertEqual(self.agent.validate_target_and_window("agent", self.window), "WINDOW_EXPIRED")

    def test_reboot_invalidation_releases_lease_and_velocity(self) -> None:
        _, _, lease_id = self.agent.acquire("hub", "agent", self.window)
        self.agent.set_velocity_control_active(True)
        self.assertIsNotNone(lease_id)
        self.agent.invalidate_control()
        self.assertFalse(self.agent.lease.active())
        self.assertFalse(self.agent.velocity_control_active)

    def test_agent_restart_rejects_windows_addressed_to_old_session(self) -> None:
        restarted = V1AgentState("agent-after-restart", self.clock)
        fresh_window = restarted.issue_window()
        self.assertEqual(
            restarted.validate_target_and_window("agent", fresh_window),
            "SESSION_MISMATCH",
        )

    def test_same_holder_acquire_is_idempotent_without_renewing(self) -> None:
        status, code, lease_id = self.agent.acquire("hub", "agent", self.window)
        self.assertEqual((status, code), ("accepted", "ACCEPTED"))
        self.clock.value = 0.1
        next_window = self.agent.issue_window()
        self.assertEqual(self.agent.acquire("hub", "agent", next_window), ("already_satisfied", "ALREADY_SATISFIED", lease_id))
        self.clock.value = 3.001
        self.assertTrue(self.agent.watchdog_expired()[0])

    def test_velocity_stops_on_window_deadline_but_keeps_lease(self) -> None:
        _, _, lease_id = self.agent.acquire("hub", "agent", self.window)
        self.agent.set_velocity_control_active(True)
        self.assertIsNone(self.agent.accept_velocity("hub", 3, "agent", self.window, lease_id or ""))
        self.clock.value = 0.3
        lease_expired, velocity_expired = self.agent.watchdog_expired()
        self.assertFalse(lease_expired)
        self.assertTrue(velocity_expired)
        self.assertTrue(self.agent.lease.active())

    def test_old_lease_cannot_renew_after_release_and_reacquire(self) -> None:
        _, _, old_lease = self.agent.acquire("hub", "agent", self.window)
        self.assertEqual(self.agent.release("hub", "agent", self.window, old_lease or ""), ("accepted", "ACCEPTED"))
        new_window = self.agent.issue_window()
        _, _, new_lease = self.agent.acquire("hub", "agent", new_window)
        self.assertEqual(self.agent.authorize_lease("hub", "agent", new_window, old_lease or ""), "LEASE_INVALID")
        self.assertIsNotNone(new_lease)

    def test_reordered_heartbeat_cannot_extend_a_lease(self) -> None:
        _, _, lease_id = self.agent.acquire("hub", "agent", self.window)
        self.clock.value = 0.1
        window = self.agent.issue_window()
        self.assertTrue(self.agent.heartbeat("hub", 10, "agent", window, lease_id))
        self.clock.value = 2.9
        window = self.agent.issue_window()
        self.assertFalse(self.agent.heartbeat("hub", 9, "agent", window, lease_id))
        self.clock.value = 3.101
        self.assertTrue(self.agent.watchdog_expired()[0])

    def test_lease_timeout_allows_controller_switch_and_invalidates_old_packets(self) -> None:
        _, _, old_lease = self.agent.acquire("hub-a", "agent", self.window)
        self.agent.set_velocity_control_active(True)
        self.assertIsNone(self.agent.accept_velocity("hub-a", 1, "agent", self.window, old_lease or ""))
        self.clock.value = 3.001
        lease_expired, velocity_expired = self.agent.watchdog_expired()
        self.assertTrue(lease_expired)
        self.assertTrue(velocity_expired)
        # Lease loss clears the velocity command, but intentionally does not
        # exit PX4 Offboard: the vehicle remains in its zero-velocity hold
        # until the new controller explicitly stops or resumes it.
        self.assertTrue(self.agent.velocity_control_active)

        window = self.agent.issue_window()
        status, code, new_lease = self.agent.acquire("hub-b", "agent", window)
        self.assertEqual((status, code), ("accepted", "ACCEPTED"))
        self.assertEqual(self.agent.authorize_lease("hub-a", "agent", window, old_lease or ""), "LEASE_INVALID")
        self.assertIsNotNone(new_lease)


if __name__ == "__main__":
    unittest.main()
