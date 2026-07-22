"""Single-session control-lease manager.

Only one Android session may hold the control lease at a time.  Heartbeat
timeout automatically releases the lease so a disconnected phone does not
block legitimate control requests indefinitely.
"""

from __future__ import annotations

import time


class ControlLease:
    def __init__(self) -> None:
        self._holder_session: str | None = None
        self._last_heartbeat: float = 0.0

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def is_active(self) -> bool:
        """Return True if some session currently holds the lease."""
        return self._holder_session is not None

    def is_held_by(self, session_id: str) -> bool:
        """Return True if *session_id* is the current holder."""
        return self._holder_session == session_id

    @property
    def holder(self) -> str | None:
        """Return the session ID of the current holder, or None."""
        return self._holder_session

    # ------------------------------------------------------------------
    # Mutations
    # ------------------------------------------------------------------

    def acquire(self, session_id: str) -> bool:
        """Try to acquire the lease for *session_id*.

        Returns True if the lease is now held by *session_id* (either newly
        acquired or already held by the same session).
        """
        if self._holder_session == session_id:
            self._last_heartbeat = time.monotonic()
            return True
        if self._holder_session is None:
            self._holder_session = session_id
            self._last_heartbeat = time.monotonic()
            return True
        return False

    def release(self, session_id: str) -> None:
        """Release the lease if it is held by *session_id*."""
        if self._holder_session == session_id:
            self._holder_session = None
            self._last_heartbeat = 0.0

    def release_if_held_by(self, session_id: str) -> None:
        """Convenience wrapper — identical to :meth:`release`."""
        self.release(session_id)

    def update_heartbeat(self, session_id: str) -> None:
        """Record a heartbeat from *session_id*.

        Only updates the timestamp if *session_id* is the current holder.
        """
        if self._holder_session == session_id:
            self._last_heartbeat = time.monotonic()

    def check_timeout(self, timeout_s: float) -> bool:
        """Check whether the current holder's heartbeat has timed out.

        If the heartbeat has been silent for more than *timeout_s* seconds
        the lease is released automatically and this method returns True.
        """
        if self._holder_session is None:
            return False
        if time.monotonic() - self._last_heartbeat > timeout_s:
            self._holder_session = None
            self._last_heartbeat = 0.0
            return True
        return False
