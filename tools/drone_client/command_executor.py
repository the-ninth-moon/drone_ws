"""Discrete action execution with dedup and ROS 2 service mapping.

Each incoming ``action`` message is validated, deduplicated, and mapped to
the corresponding ``/drone/control/*`` ROS 2 service.  Results are cached so
that retransmitted actions return the same outcome without re-executing.
"""

from __future__ import annotations

import logging
import time
from collections import OrderedDict
from typing import Any

from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.srv import Takeoff

from .control_lease import ControlLease
from .telemetry_reporter import TelemetryReporter

_logger = logging.getLogger("drone_client.command")

# Protocol action → (ROS 2 service type, service name)
_ACTION_MAP: dict[str, tuple[type, str]] = {
    "arm": (SetBool, "/drone/control/arm"),
    "disarm": (SetBool, "/drone/control/arm"),
    "takeoff": (Takeoff, "/drone/control/takeoff"),
    "land": (Trigger, "/drone/control/land"),
    "offboard_start": (SetBool, "/drone/control/offboard"),
    "offboard_stop": (SetBool, "/drone/control/offboard"),
}

_MAX_CACHE = 256
_CACHE_TTL_S = 300.0


class CommandExecutor:
    def __init__(
        self,
        node: Node,
        lease: ControlLease,
        telemetry: TelemetryReporter,
    ) -> None:
        self._node = node
        self._lease = lease
        self._telemetry = telemetry
        # OrderedDict as a simple LRU; keys are "session_id:sequence".
        self._cache: OrderedDict[str, dict[str, Any]] = OrderedDict()

    # ------------------------------------------------------------------
    # Public API — called from the incoming-message handler
    # ------------------------------------------------------------------

    def execute(
        self,
        session_id: str,
        sequence: int,
        action: str,
        params: dict[str, Any],
    ) -> tuple[bool, bool, str]:
        """Validate, deduplicate and dispatch *action*.

        Returns ``(ack_ok, result_ok, message)``.
          - ``ack_ok``: True when ``command_ack`` should be sent.
          - ``result_ok``: True when the ROS service returned success.
          - ``message``: human-readable detail.
        """
        # --- 1. Known action? -------------------------------------------------
        if action not in _ACTION_MAP:
            return False, False, f"unknown action: {action}"

        # --- 2. Control lease check -------------------------------------------
        if not self._lease.is_held_by(session_id):
            return False, False, "control lease not held"

        # --- 3. Dedup ---------------------------------------------------------
        dedup_key = f"{session_id}:{sequence}"
        cached = self._cache.get(dedup_key)
        if cached is not None:
            _logger.debug("dedup hit: %s", dedup_key)
            return cached["ack_sent"], cached["result_ok"], cached["message"]

        # --- 4. State pre-checks ----------------------------------------------
        ok, msg = self._check_state(action, params)
        if not ok:
            self._store(dedup_key, True, False, msg)
            return True, False, msg

        # --- 5. Execute ROS 2 service -----------------------------------------
        service_type, service_name = _ACTION_MAP[action]
        request = self._build_request(action, params)
        if request is None:
            self._store(dedup_key, True, False, f"invalid params for {action}")
            return True, False, f"invalid params for {action}"

        result_ok, message = self._call_service(service_type, service_name, request)
        self._store(dedup_key, True, result_ok, message)
        return True, result_ok, message

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _check_state(self, action: str, _params: dict) -> tuple[bool, str]:
        """Run the state-machine guards from the requirements doc §9.2."""
        tel = self._telemetry

        if not tel.connected:
            return False, "PX4 is not connected"

        if action in ("arm", "takeoff", "land", "offboard_start", "offboard_stop"):
            if not tel.connected:
                return False, "PX4 is not connected"

        if action == "takeoff":
            if tel.in_air:
                return False, "already in air"
            altitude = float(_params.get("altitude_m", 2.0))
            if not (0.5 <= altitude <= 20.0):
                return False, f"altitude {altitude}m out of range [0.5, 20.0]"

        if action == "offboard_start":
            if not tel.armed:
                return False, "not armed"
            if tel.offboard:
                return False, "already in offboard"

        if action in ("disarm",):
            if tel.in_air:
                return False, "cannot disarm while in air"

        if action == "land":
            if tel.landed:
                return False, "already landed"

        return True, "ok"

    @staticmethod
    def _build_request(action: str, params: dict) -> Any:
        """Create the ROS 2 service request object for *action*."""
        if action == "arm":
            req = SetBool.Request()
            req.data = True
            return req
        if action == "disarm":
            req = SetBool.Request()
            req.data = False
            return req
        if action == "takeoff":
            req = Takeoff.Request()
            req.altitude_m = float(params.get("altitude_m", 2.0))
            return req
        if action == "land":
            return Trigger.Request()
        if action == "offboard_start":
            req = SetBool.Request()
            req.data = True
            return req
        if action == "offboard_stop":
            req = SetBool.Request()
            req.data = False
            return req
        return None

    def _call_service(
        self,
        service_type: type,
        name: str,
        request: Any,
        timeout: float = 10.0,
    ) -> tuple[bool, str]:
        """Synchronous ROS 2 service call.

        Uses ``Client.call()`` (Humble+) which does its own internal spinning
        so it is safe to invoke from within a timer callback.
        """
        node = self._node
        if node is None:
            return False, "ROS node not ready"
        client = node.create_client(service_type, name)
        if not client.wait_for_service(timeout_sec=3.0):
            return False, f"service unavailable: {name}"

        try:
            result = client.call(request)
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

        if result is None:
            return False, f"service returned null: {name}"

        if hasattr(result, "accepted"):
            return result.accepted, result.message
        if hasattr(result, "success"):
            return result.success, result.message
        return True, "ok"

    def _store(self, key: str, ack_sent: bool, result_ok: bool, message: str) -> None:
        """Cache a result and evict the oldest entry if the cache is full."""
        if len(self._cache) >= _MAX_CACHE:
            self._cache.popitem(last=False)
        self._cache[key] = {
            "ack_sent": ack_sent,
            "result_ok": result_ok,
            "message": message,
            "stored_at": time.monotonic(),
        }
        # Lazy TTL eviction — clean on each store.
        cutoff = time.monotonic() - _CACHE_TTL_S
        stale = [k for k, v in self._cache.items() if v["stored_at"] < cutoff]
        for k in stale:
            del self._cache[k]
