"""Time-sensitive V1 agent state, independent of UDP and ROS.

The bridge owns transport and ROS calls; this class owns only protocol safety
state.  Keeping it pure makes the window/lease/velocity rules testable with a
fake clock before SITL is involved.
"""

from __future__ import annotations

from collections import OrderedDict
import time
import uuid

from .v1_contract import WINDOW_VALID_FOR_MS
from .v1_lease import V1ControlLease


class V1AgentState:
    def __init__(self, session_id: str | None = None, now: callable | None = None) -> None:
        self._now = now or time.monotonic
        self.session_id = session_id or str(uuid.uuid4())
        self.lease = V1ControlLease(self._now)
        self._windows: OrderedDict[str, float] = OrderedDict()
        self._last_velocity_sequence: int | None = None
        self._last_velocity_session: str | None = None
        self._velocity_deadline: float | None = None
        self.velocity_control_active = False

    def issue_window(self) -> str:
        """Create a 300 ms receiver-issued window and retain only live ones."""
        now = self._now()
        self._prune_windows(now)
        window_id = str(uuid.uuid4())
        self._windows[window_id] = now + WINDOW_VALID_FOR_MS / 1000.0
        return window_id

    def validate_target_and_window(self, target_session_id: str, window_id: str) -> str | None:
        if target_session_id != self.session_id:
            return "SESSION_MISMATCH"
        self._prune_windows(self._now())
        deadline = self._windows.get(window_id)
        if deadline is None or self._now() >= deadline:
            return "WINDOW_EXPIRED"
        return None

    def acquire(self, sender_session_id: str, target_session_id: str, window_id: str) -> tuple[str, str, str | None]:
        error = self.validate_target_and_window(target_session_id, window_id)
        if error:
            return "rejected", error, None
        granted, already_held, lease_id = self.lease.acquire(sender_session_id)
        if granted:
            return ("already_satisfied" if already_held else "accepted"), (
                "ALREADY_SATISFIED" if already_held else "ACCEPTED"
            ), lease_id
        return "rejected", "LEASE_BUSY", None

    def authorize_lease(
        self, sender_session_id: str, target_session_id: str, window_id: str, lease_id: str,
    ) -> str | None:
        error = self.validate_target_and_window(target_session_id, window_id)
        if error:
            return error
        if not self.lease.active():
            return "LEASE_NOT_HELD"
        if not self.lease.is_held_by(sender_session_id, lease_id):
            return "LEASE_INVALID"
        return None

    def heartbeat(
        self, sender_session_id: str, sequence: int, target_session_id: str,
        window_id: str, lease_id: str | None,
    ) -> bool:
        """Renew only an exact, non-null lease.  Observation does not renew."""
        if lease_id is None:
            return False
        error = self.authorize_lease(sender_session_id, target_session_id, window_id, lease_id)
        return error is None and self.lease.renew(sender_session_id, lease_id, sequence)

    def release(
        self, sender_session_id: str, target_session_id: str, window_id: str, lease_id: str,
    ) -> tuple[str, str]:
        error = self.authorize_lease(sender_session_id, target_session_id, window_id, lease_id)
        if error:
            return "rejected", error
        self.clear_velocity()
        self.lease.release(sender_session_id, lease_id)
        return "accepted", "ACCEPTED"

    def accept_velocity(
        self, sender_session_id: str, sequence: int, target_session_id: str,
        window_id: str, lease_id: str,
    ) -> str | None:
        error = self.authorize_lease(sender_session_id, target_session_id, window_id, lease_id)
        if error:
            return error
        if not self.velocity_control_active:
            return "CONTROL_INACTIVE"
        if sender_session_id != self._last_velocity_session:
            self._last_velocity_session = sender_session_id
            self._last_velocity_sequence = None
        if self._last_velocity_sequence is not None and sequence <= self._last_velocity_sequence:
            return "STALE"
        window_deadline = self._windows[window_id]
        self._last_velocity_sequence = sequence
        self._velocity_deadline = min(self._now() + WINDOW_VALID_FOR_MS / 1000.0, window_deadline)
        return None

    def clear_velocity(self) -> None:
        self._velocity_deadline = None
        self._last_velocity_sequence = None
        self._last_velocity_session = None

    def set_velocity_control_active(self, active: bool) -> None:
        self.velocity_control_active = active
        if not active:
            self.clear_velocity()

    def invalidate_control(self) -> None:
        """Force a new lease after a maintenance action changes FC state."""
        self.set_velocity_control_active(False)
        self.lease.clear()

    def watchdog_expired(self) -> tuple[bool, bool]:
        """Return ``(lease_expired, velocity_expired)`` and clear as needed."""
        lease_expired = self.lease.expire_if_needed(3.0)
        velocity_expired = self._velocity_deadline is not None and self._now() >= self._velocity_deadline
        if lease_expired or velocity_expired:
            self.clear_velocity()
        return lease_expired, velocity_expired

    def _prune_windows(self, now: float) -> None:
        while self._windows:
            first, deadline = next(iter(self._windows.items()))
            if now < deadline:
                break
            self._windows.pop(first)
