"""Discrete action execution with dedup and ROS 2 service mapping.

Each incoming ``action`` message is validated, deduplicated, and mapped to
the corresponding ``/drone/control/*`` ROS 2 service.  Results are cached so
that retransmitted actions return the same outcome without re-executing.
"""

from __future__ import annotations

import logging
import time
from collections import OrderedDict
from typing import Any, Callable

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
        # Keep clients alive so ROS graph discovery happens before the first
        # phone command instead of creating a client and checking it instantly.
        self._clients: dict[tuple[type, str], Any] = {
            key: node.create_client(*key) for key in set(_ACTION_MAP.values())
        }
        # OrderedDict as a simple LRU; keys are "session_id:sequence".
        self._cache: OrderedDict[str, dict[str, Any]] = OrderedDict()

    # ------------------------------------------------------------------
    # Public API — called from the incoming-message handler
    # ------------------------------------------------------------------

    def execute_async(
        self,
        session_id: str,
        sequence: int,
        action: str,
        params: dict[str, Any],
        on_result: Callable[[bool, str], None],
    ) -> tuple[bool, tuple[bool, str] | None]:
        """Validate, deduplicate and dispatch *action* without blocking ROS.

        Returns ``(ack_ok, immediate_result)``.  A ``None`` immediate result
        means the service request is in flight and ``on_result`` will be called
        later.  Keeping this callback non-blocking is essential: this object is
        invoked from the node's executor thread, which must remain free to
        receive the ROS service response and run telemetry/UDP timers.
        """
        # --- 1. Known action? -------------------------------------------------
        if action not in _ACTION_MAP:
            return False, (False, f"unknown action: {action}")

        # --- 2. Dedup ---------------------------------------------------------
        # Check before current state/lease validation so a retry can retrieve
        # the original cached outcome even if vehicle state changed meanwhile.
        dedup_key = f"{session_id}:{sequence}"
        cached = self._cache.get(dedup_key)
        if cached is not None:
            _logger.debug("dedup hit: %s", dedup_key)
            self._cache.move_to_end(dedup_key)
            if cached["complete"]:
                return True, (cached["result_ok"], cached["message"])
            return True, None

        # --- 3. Control lease check -------------------------------------------
        if not self._lease.is_held_by(session_id):
            return False, (False, "control lease not held")

        # --- 4. State pre-checks ----------------------------------------------
        ok, msg = self._check_state(action, params)
        if not ok:
            self._store_complete(dedup_key, False, msg)
            return True, (False, msg)

        # --- 5. Execute ROS 2 service -----------------------------------------
        service_type, service_name = _ACTION_MAP[action]
        request = self._build_request(action, params)
        if request is None:
            message = f"invalid params for {action}"
            self._store_complete(dedup_key, False, message)
            return True, (False, message)

        node = self._node
        if node is None:
            message = "ROS node not ready"
            self._store_complete(dedup_key, False, message)
            return True, (False, message)

        client = self._clients[(service_type, service_name)]
        if not client.service_is_ready():
            message = f"service unavailable: {service_name}"
            self._store_complete(dedup_key, False, message)
            return True, (False, message)

        self._store_pending(dedup_key)
        try:
            future = client.call_async(request)
        except Exception as exc:  # noqa: BLE001
            message = str(exc)
            self._store_complete(dedup_key, False, message)
            return True, (False, message)

        def finish(done_future: Any) -> None:
            try:
                result = done_future.result()
                result_ok, message = self._decode_result(result, service_name)
            except Exception as exc:  # noqa: BLE001
                result_ok, message = False, str(exc)

            self._store_complete(dedup_key, result_ok, message)
            on_result(result_ok, message)

        future.add_done_callback(finish)
        return True, None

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

    @staticmethod
    def _decode_result(result: Any, name: str) -> tuple[bool, str]:
        if result is None:
            return False, f"service returned null: {name}"

        if hasattr(result, "accepted"):
            return result.accepted, result.message
        if hasattr(result, "success"):
            return result.success, result.message
        return True, "ok"

    def _store_pending(self, key: str) -> None:
        self._cache[key] = {
            "complete": False,
            "result_ok": False,
            "message": "pending",
            "stored_at": time.monotonic(),
        }
        self._evict_cache()

    def _store_complete(self, key: str, result_ok: bool, message: str) -> None:
        """Cache a result and evict the oldest entry if the cache is full."""
        self._cache[key] = {
            "complete": True,
            "result_ok": result_ok,
            "message": message,
            "stored_at": time.monotonic(),
        }
        self._cache.move_to_end(key)
        self._evict_cache()

    def _evict_cache(self) -> None:
        while len(self._cache) > _MAX_CACHE:
            self._cache.popitem(last=False)
        # Lazy TTL eviction — clean on each store.
        cutoff = time.monotonic() - _CACHE_TTL_S
        stale = [k for k, v in self._cache.items() if v["stored_at"] < cutoff]
        for k in stale:
            del self._cache[k]
