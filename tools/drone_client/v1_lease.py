"""Agent-side control lease for UDP Control Protocol v1.

The lease is deliberately independent from ROS.  A holder identity alone is
not sufficient: every continuation must also present the random ``lease_id``
created for that acquisition round.
"""

from __future__ import annotations

import time
import uuid


class V1ControlLease:
    """One holder, one lease generation, and monotonic heartbeat expiry."""

    def __init__(self, now: callable | None = None) -> None:
        self._now = now or time.monotonic
        self._holder_session_id: str | None = None
        self._lease_id: str | None = None
        self._last_heartbeat_at: float | None = None
        self._last_heartbeat_sequence = 0

    @property
    def holder_session_id(self) -> str | None:
        return self._holder_session_id

    @property
    def lease_id(self) -> str | None:
        return self._lease_id

    def active(self) -> bool:
        return self._holder_session_id is not None and self._lease_id is not None

    def acquire(self, session_id: str) -> tuple[bool, bool, str | None]:
        """Return ``(granted, already_held, lease_id)``.

        Repeated acquire by the same holder is idempotent: it does not renew
        the heartbeat and never changes the lease generation.
        """
        if self._holder_session_id == session_id:
            return True, True, self._lease_id
        if self.active():
            return False, False, None
        self._holder_session_id = session_id
        self._lease_id = str(uuid.uuid4())
        self._last_heartbeat_at = self._now()
        self._last_heartbeat_sequence = 0
        return True, False, self._lease_id

    def is_held_by(self, session_id: str, lease_id: str) -> bool:
        return self._holder_session_id == session_id and self._lease_id == lease_id

    def renew(self, session_id: str, lease_id: str, sequence: int) -> bool:
        """Renew only for the exact generation and a newer heartbeat packet."""
        if not self.is_held_by(session_id, lease_id):
            return False
        if sequence <= self._last_heartbeat_sequence:
            return False
        self._last_heartbeat_sequence = sequence
        self._last_heartbeat_at = self._now()
        return True

    def release(self, session_id: str, lease_id: str) -> bool:
        if not self.is_held_by(session_id, lease_id):
            return False
        self._clear()
        return True

    def clear(self) -> None:
        """Drop control after a local safety event such as FC reboot."""
        self._clear()

    def expire_if_needed(self, timeout_s: float = 3.0) -> bool:
        """Release and return True when an active lease passed its deadline."""
        if not self.active() or self._last_heartbeat_at is None:
            return False
        if self._now() - self._last_heartbeat_at < timeout_s:
            return False
        self._clear()
        return True

    def _clear(self) -> None:
        self._holder_session_id = None
        self._lease_id = None
        self._last_heartbeat_at = None
        self._last_heartbeat_sequence = 0
