"""Non-blocking ROS 2 service and cmd_vel executor for Protocol v2.1."""

from __future__ import annotations

from typing import Any, Callable

from geometry_msgs.msg import TwistStamped
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.srv import Takeoff

_SERVICES: dict[str, tuple[type, str]] = {
    "arm": (SetBool, "/drone/control/arm"),
    "disarm": (SetBool, "/drone/control/arm"),
    "takeoff": (Takeoff, "/drone/control/takeoff"),
    "land": (Trigger, "/drone/control/land"),
    "offboard_start": (SetBool, "/drone/control/offboard"),
    "offboard_stop": (SetBool, "/drone/control/offboard"),
}


class RosCommandExecutor:
    """Asynchronous ROS 2 service calls and velocity publisher."""

    def __init__(self, node: Any) -> None:
        self._node = node
        self._clients = {item: node.create_client(*item) for item in dict.fromkeys(_SERVICES.values())}
        self._cmd_pub = node.create_publisher(TwistStamped, "/drone/cmd_vel", 10)

    def publish_velocity(
        self,
        forward_m_s: float,
        left_m_s: float,
        up_m_s: float,
        yaw_rate_rad_s: float,
        frame_id: str = "base_link",
    ) -> None:
        msg = TwistStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.twist.linear.x = float(forward_m_s)
        msg.twist.linear.y = float(left_m_s)
        msg.twist.linear.z = float(up_m_s)
        msg.twist.angular.z = float(yaw_rate_rad_s)
        self._cmd_pub.publish(msg)

    def publish_zero_velocity(self) -> None:
        self.publish_velocity(0.0, 0.0, 0.0, 0.0, frame_id="base_link")

    def call_async(
        self,
        op: str,
        params: dict[str, Any],
        on_done: Callable[[bool, str, str], None],
    ) -> None:
        """Invoke ROS 2 service for *op*; callback receives ``(ok, code, message)``."""
        service_type, service_name = _SERVICES[op]
        client = self._clients[(service_type, service_name)]
        if not client.service_is_ready():
            on_done(False, "SERVICE_UNAVAILABLE", f"service unavailable: {service_name}")
            return
        request = self._build_request(op, params)
        try:
            future = client.call_async(request)
        except Exception as exc:  # noqa: BLE001
            on_done(False, "EXECUTION_FAILED", str(exc)[:160])
            return

        def _finish(done_future: Any) -> None:
            try:
                response = done_future.result()
            except Exception as exc:  # noqa: BLE001
                on_done(False, "EXECUTION_FAILED", str(exc)[:160])
                return
            if hasattr(response, "accepted"):
                ok = bool(response.accepted)
            elif hasattr(response, "success"):
                ok = bool(response.success)
            else:
                ok = True
            message = str(getattr(response, "message", "") or ("accepted" if ok else "failed"))[:160]
            if ok:
                on_done(True, "ACCEPTED", message)
            else:
                on_done(False, "EXECUTION_FAILED", message)

        future.add_done_callback(_finish)

    @staticmethod
    def _build_request(op: str, params: dict[str, Any]) -> Any:
        if op in ("arm", "disarm", "offboard_start", "offboard_stop"):
            req = SetBool.Request()
            req.data = op in ("arm", "offboard_start")
            return req
        if op == "takeoff":
            req = Takeoff.Request()
            req.altitude_m = float(params["relative_altitude_m"])
            return req
        if op == "land":
            return Trigger.Request()
        raise ValueError(f"unknown op {op!r}")
