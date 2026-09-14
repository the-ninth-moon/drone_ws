from __future__ import annotations

import unittest

from drone_client.v1_lease import V1ControlLease


class Clock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        return self.value


class V1LeaseTests(unittest.TestCase):
    def test_repeated_acquire_preserves_generation_and_deadline(self) -> None:
        clock = Clock()
        lease = V1ControlLease(clock)
        granted, already_held, lease_id = lease.acquire("holder")
        self.assertTrue(granted)
        self.assertFalse(already_held)
        clock.value = 2.9
        self.assertEqual(lease.acquire("holder"), (True, True, lease_id))
        clock.value = 3.01
        self.assertTrue(lease.expire_if_needed())

    def test_heartbeat_needs_the_current_generation_and_new_sequence(self) -> None:
        clock = Clock()
        lease = V1ControlLease(clock)
        _, _, lease_id = lease.acquire("holder")
        self.assertFalse(lease.renew("holder", "wrong", 1))
        self.assertTrue(lease.renew("holder", lease_id or "", 2))
        self.assertFalse(lease.renew("holder", lease_id or "", 2))
        clock.value = 3.1
        self.assertTrue(lease.expire_if_needed())

    def test_release_cannot_affect_a_different_holder(self) -> None:
        lease = V1ControlLease()
        _, _, lease_id = lease.acquire("holder")
        self.assertFalse(lease.release("other", lease_id or ""))
        self.assertTrue(lease.active())
        self.assertTrue(lease.release("holder", lease_id or ""))


if __name__ == "__main__":
    unittest.main()
