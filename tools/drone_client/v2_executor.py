"""Non-blocking ROS 1 service and cmd_vel executor for Protocol v2.0."""

from __future__ import annotations

import queue
import threading
from typing import Any, Callable, Tuple

import rospy
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import SetBool, SetBoolRequest, Trigger, TriggerRequest

from drone_interfaces.srv import Takeoff, TakeoffRequest

ServiceOutcome = Tuple[bool, str]  # ok, message

_SERVICES: dict[str, tuple[type, str]] = {
    "arm": (SetBool, "/drone/control/arm"),
    "disarm": (SetBool, "/drone/control/arm"),
    "takeoff": (Takeoff, "/drone/control/takeoff"),
    "land": (Trigger, "/drone/control/land"),
    "offboard_start": (SetBool, "/drone/control/offboard"),
    "offboard_stop": (SetBool, "/drone/control/offboard"),
}


class _AsyncFuture:
    def __init__(self) -> None:
        self._callbacks: list[Callable[[Any], None]] = []
        self._response: Any = None
        self._error: Exception | None = None
        self._done = False
        self._lock = threading.Lock()

    def add_done_callback(self, callback: Callable[[Any], None]) -> None:
        with self._lock:
            if self._done:
                cb = callback
            else:
                self._callbacks.append(callback)
                return
        cb(self)

    def finish(self, response: Any = None, error: Exception | None = None) -> None:
        with self._lock:
            self._response = response
            self._error = error
            self._done = True
            callbacks = list(self._callbacks)
            self._callbacks.clear()
        for callback in callbacks:
            callback(self)

    def result(self) -> Any:
        if self._error is not None:
            raise self._error
        return self._response


class _Ros1ServiceClient:
    def __init__(self, service_type: type, service_name: str, completion_queue: queue.Queue) -> None:
        self._service_type = service_type
        self._service_name = service_name
        self._completion_queue = completion_queue
        self._proxy = rospy.ServiceProxy(service_name, service_type)

    def service_is_ready(self) -> bool:
        try:
            rospy.wait_for_service(self._service_name, timeout=0.05)
            return True
        except rospy.ROSException:
            return False

    def call_async(self, request: Any) -> _AsyncFuture:
        future = _AsyncFuture()

        def _worker() -> None:
            try:
                response = self._proxy(request)
                self._completion_queue.put((future, response, None))
            except Exception as exc:  # noqa: BLE001
                self._completion_queue.put((future, None, exc))

        threading.Thread(target=_worker, name=f"ros1-srv-{self._service_name}", daemon=True).start()
        return future


class RosCommandExecutor:
    """Async ROS 1 ``/drone/*`` service calls + ``/drone/cmd_vel`` publisher."""

    def __init__(self, node: Any = None) -> None:
        self._completions: queue.Queue = queue.Queue()
        self._clients: dict[tuple[type, str], Any] = {
            item: (
                node.create_client(*item)
                if node is not None and hasattr(node, "create_client")
                else _Ros1ServiceClient(item[0], item[1], self._completions)
            )
            for item in set(_SERVICES.values())
        }
        self._cmd_pub = (
            node.create_publisher(TwistStamped, "/drone/cmd_vel", 10)
            if node is not None and hasattr(node, "create_publisher")
            else rospy.Publisher("/drone/cmd_vel", TwistStamped, queue_size=10)
        )

    def drain_completions(self) -> None:
        while True:
            try:
                future, response, error = self._completions.get_nowait()
            except queue.Empty:
                return
            future.finish(response=response, error=error)

    def publish_velocity(
        self,
        forward_m_s: float,
        left_m_s: float,
        up_m_s: float,
        yaw_rate_rad_s: float,
        frame_id: str = "base_link",
    ) -> None:
        msg = TwistStamped()
        try:
            msg.header.stamp = rospy.Time.now()
        except Exception:  # noqa: BLE001 - allows unit tests without ros::Time init
            pass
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
        """Invoke ROS 1 service for *op*; callback receives ``(ok, code, message)``."""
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
            req = SetBoolRequest()
            req.data = op in ("arm", "offboard_start")
            return req
        if op == "takeoff":
            req = TakeoffRequest()
            req.altitude_m = float(params["relative_altitude_m"])
            return req
        if op == "land":
            return TriggerRequest()
        raise ValueError(f"unknown op {op!r}")
