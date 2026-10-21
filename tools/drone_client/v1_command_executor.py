"""Async ROS action adapter for the onboard UDP Control Protocol V1 bridge."""

from __future__ import annotations

from collections import OrderedDict
import json
import time
from typing import Any, Callable

from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.srv import Takeoff


Result = tuple[str, str, str]  # status, code, human-readable message
_MAX_CACHE = 256
_CACHE_TTL_S = 60.0

_ACTION_SERVICES: dict[str, tuple[type, str]] = {
    "arm": (SetBool, "/drone/control/arm"),
    "disarm": (SetBool, "/drone/control/arm"),
    "takeoff": (Takeoff, "/drone/control/takeoff"),
    "land": (Trigger, "/drone/control/land"),
    "reboot": (Trigger, "/drone/control/reboot"),
    "velocity_control_start": (SetBool, "/drone/control/offboard"),
    "velocity_control_stop": (SetBool, "/drone/control/offboard"),
}


class V1CommandExecutor:
    """Deduplicate V1 actions and keep ROS service calls off the UDP path."""

    def __init__(
        self, node: Node, telemetry: Any, *, velocity_ready: Callable[[], bool],
        velocity_active: Callable[[], bool], set_velocity_active: Callable[[bool], None],
        publish_zero_velocity: Callable[[], None],
        publish_goal: Callable[[float, float, float], None],
    ) -> None:
        self._node = node
        self._telemetry = telemetry
        self._velocity_ready = velocity_ready
        self._velocity_active = velocity_active
        self._set_velocity_active = set_velocity_active
        self._publish_zero_velocity = publish_zero_velocity
        self._publish_goal = publish_goal
        self._clients: dict[tuple[type, str], Any] = {
            item: node.create_client(*item) for item in set(_ACTION_SERVICES.values())
        }
        self._cache: OrderedDict[str, dict[str, Any]] = OrderedDict()
        self._pending_action: str | None = None
        self._operation_epoch = 0

    def execute_async(
        self, session_id: str, sequence: int, data: dict[str, Any], on_result: Callable[[Result], None],
    ) -> tuple[bool, Result | None]:
        """Register a request, return its ACK decision, and dispatch asynchronously."""
        action = data.get("action")
        if action not in _ACTION_SERVICES and action != "goto":
            return False, ("rejected", "UNSUPPORTED_ACTION", "unsupported action")
        key = f"{session_id}:{sequence}"
        fingerprint = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
        cached = self._cache.get(key)
        if cached is not None:
            self._cache.move_to_end(key)
            if cached["fingerprint"] != fingerprint:
                return False, ("rejected", "REQUEST_CONFLICT", "request sequence has different content")
            return True, cached.get("result")
        if len(self._cache) >= _MAX_CACHE:
            self._evict_completed()
            if len(self._cache) >= _MAX_CACHE:
                return False, ("rejected", "RESOURCE_EXHAUSTED", "action result cache is full")

        precheck = self._precheck(action, data)
        self._cache[key] = {"fingerprint": fingerprint, "result": precheck, "stored_at": time.monotonic()}
        if precheck is not None:
            return True, precheck

        if action == "goto":
            # goto is a fire-and-forget publish (not a ROS service): the YOPO
            # policy node consumes the goal from /move_base_simple/goal.
            try:
                self._publish_goal(
                    float(data["x_m"]), float(data["y_m"]), float(data.get("z_m", 2.0))
                )
                result: Result = ("accepted", "ACCEPTED", "goal published")
            except Exception as exc:  # noqa: BLE001
                result = ("failed", "EXECUTION_FAILED", str(exc)[:160])
            self._cache[key]["result"] = result
            return True, result

        is_stop = action in {"land", "velocity_control_stop"}
        if self._pending_action is not None and not is_stop:
            result = ("rejected", "BUSY", f"{self._pending_action} is still in progress")
            self._cache[key]["result"] = result
            return True, result
        if is_stop:
            self._publish_zero_velocity()
            self._set_velocity_active(False)
            self._operation_epoch += 1

        service_type, service_name = _ACTION_SERVICES[action]
        client = self._clients[(service_type, service_name)]
        if not client.service_is_ready():
            result = ("rejected", "SERVICE_UNAVAILABLE", f"service unavailable: {service_name}")
            self._cache[key]["result"] = result
            return True, result
        request = self._request(action, data)
        if action == "reboot":
            # The flight-core service repeats these checks, but zero before
            # issuing a maintenance command so stale velocity cannot survive
            # a brief FC disconnect/reconnect.
            self._publish_zero_velocity()
            self._set_velocity_active(False)
        epoch = self._operation_epoch
        self._pending_action = action
        try:
            future = client.call_async(request)
        except Exception as exc:  # noqa: BLE001
            result = ("failed", "EXECUTION_FAILED", str(exc)[:160])
            self._cache[key]["result"] = result
            self._pending_action = None
            return True, result

        def finish(done_future: Any) -> None:
            if epoch != self._operation_epoch:
                result = ("unknown", "RESULT_UNKNOWN", "superseded by a stop action")
            else:
                result = self._decode_result(done_future, service_name)
                if result[0] == "accepted" and action == "velocity_control_start":
                    self._set_velocity_active(True)
                if action in {"velocity_control_stop", "land"}:
                    self._set_velocity_active(False)
            self._cache[key]["result"] = result
            if self._pending_action == action:
                self._pending_action = None
            self._evict_completed()
            on_result(result)

        future.add_done_callback(finish)
        return True, None

    def _precheck(self, action: str, data: dict[str, Any]) -> Result | None:
        tel = self._telemetry
        if not tel.state_is_fresh:
            return "rejected", "STATE_UNAVAILABLE", "vehicle state is unavailable or stale"
        if not tel.connected:
            return "rejected", "NOT_CONNECTED", "PX4 is not connected"
        if action == "arm":
            if tel.armed and tel.landed:
                return "already_satisfied", "ALREADY_SATISFIED", "already armed"
            if not tel.landed:
                return "rejected", "NOT_LANDED", "vehicle is not on the ground"
            if tel.armable is None:
                return "rejected", "STATE_UNAVAILABLE", "armability is unknown"
            if not tel.armable:
                return "rejected", "NOT_ARMABLE", "PX4 preflight checks are not ready"
        elif action == "disarm":
            if not tel.armed:
                return "already_satisfied", "ALREADY_SATISFIED", "already disarmed"
            if tel.in_air or not tel.landed:
                return "rejected", "NOT_LANDED", "cannot disarm while airborne"
        elif action == "takeoff":
            if tel.in_air:
                return "rejected", "ALREADY_AIRBORNE", "vehicle is already airborne"
            if not tel.landed:
                return "rejected", "NOT_LANDED", "vehicle is not confirmed landed"
            if not tel.armed:
                return "rejected", "NOT_ARMED", "arm explicitly before takeoff"
        elif action == "land":
            if tel.landed:
                return "already_satisfied", "ALREADY_SATISFIED", "already landed"
        elif action == "reboot":
            if tel.armed:
                return "rejected", "NOT_LANDED", "disarm before rebooting the flight controller"
            if tel.in_air or not tel.landed:
                return "rejected", "NOT_LANDED", "vehicle is not confirmed landed"
        elif action == "velocity_control_start":
            if self._velocity_active():
                return "already_satisfied", "ALREADY_SATISFIED", "velocity control already active"
            if not tel.armed:
                return "rejected", "NOT_ARMED", "vehicle is not armed"
            if not tel.in_air:
                return "rejected", "NOT_AIRBORNE", "vehicle is not airborne"
            if not self._velocity_ready():
                return "rejected", "CONTROL_NOT_READY", "takeoff climb is not yet stable"
        elif action == "velocity_control_stop" and not self._velocity_active():
            return "already_satisfied", "ALREADY_SATISFIED", "velocity control already inactive"
        elif action == "goto":
            if not tel.armed:
                return "rejected", "NOT_ARMED", "vehicle is not armed"
            if not tel.in_air:
                return "rejected", "NOT_AIRBORNE", "vehicle is not airborne"
        return None

    @staticmethod
    def _request(action: str, data: dict[str, Any]) -> Any:
        if action in {"arm", "disarm", "velocity_control_start", "velocity_control_stop"}:
            request = SetBool.Request()
            request.data = action in {"arm", "velocity_control_start"}
            return request
        if action == "takeoff":
            request = Takeoff.Request()
            request.altitude_m = float(data["relative_altitude_m"])
            return request
        return Trigger.Request()

    @staticmethod
    def _decode_result(future: Any, service_name: str) -> Result:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            return "failed", "EXECUTION_FAILED", str(exc)[:160]
        if response is None:
            return "failed", "EXECUTION_FAILED", f"null response from {service_name}"
        success = getattr(response, "accepted", getattr(response, "success", False))
        message = str(getattr(response, "message", ""))[:160]
        if success:
            return "accepted", "ACCEPTED", message or "accepted"
        return "failed", "EXECUTION_FAILED", message or "execution failed"

    def _evict_completed(self) -> None:
        cutoff = time.monotonic() - _CACHE_TTL_S
        for key in list(self._cache):
            if self._cache[key]["result"] is not None and self._cache[key]["stored_at"] < cutoff:
                del self._cache[key]
        while len(self._cache) > _MAX_CACHE:
            first_key, first = next(iter(self._cache.items()))
            if first["result"] is None:
                return
            self._cache.popitem(last=False)
