"""Threaded ROS 1 bridge for the web control panel."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

import rospy
from geometry_msgs.msg import TwistStamped


@dataclass
class FlightSnapshot:
    """Thread-safe snapshot of the latest flight state."""

    connected: bool = False
    armed: bool = False
    in_air: bool = False
    landed: bool = True
    offboard: bool = False
    flight_mode: str = "UNKNOWN"
    status: str = "starting"
    relative_altitude_m: float = 0.0
    position_x: float = 0.0
    position_y: float = 0.0
    position_z: float = 0.0
    armable: bool = False
    local_position_ok: bool = False
    global_position_ok: bool = False
    home_position_ok: bool = False
    battery_voltage_v: float = 0.0
    battery_remaining_percent: float = 0.0


class RosBridge:
    """Thin wrapper that starts and owns the ROS 1 background thread."""

    def __init__(self) -> None:
        self._node: Any = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._shutdown_flag = threading.Event()
        self._state_lock = threading.Lock()
        self._snapshot = FlightSnapshot()
        self._cmd_vel_pub = None
        self._pub_lock = threading.Lock()

    def start(self) -> None:
        """Launch the ROS 1 node in a daemon thread and block until ready."""
        self._thread = threading.Thread(
            target=self._spin, name="drone-web-ros", daemon=True
        )
        self._thread.start()
        if not self._ready.wait(timeout=10.0):
            raise RuntimeError("ROS 1 node did not become ready within 10 s")

    def _spin(self) -> None:
        rospy.init_node("drone_web", disable_signals=True)
        self._node = True
        with self._pub_lock:
            self._cmd_vel_pub = rospy.Publisher(
                "/drone/cmd_vel", TwistStamped, queue_size=10
            )
        self._ready.set()
        while not self._shutdown_flag.is_set() and not rospy.is_shutdown():
            time.sleep(0.1)

    def shutdown(self) -> None:
        self._shutdown_flag.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)

    @property
    def node(self) -> Any:
        return self._node

    def update_state(self, **kwargs: Any) -> None:
        with self._state_lock:
            for key, value in kwargs.items():
                if hasattr(self._snapshot, key):
                    setattr(self._snapshot, key, value)

    def get_state(self) -> FlightSnapshot:
        with self._state_lock:
            return FlightSnapshot(**self._snapshot.__dict__)

    def publish_velocity(
        self, x: float = 0.0, y: float = 0.0, z: float = 0.0, yaw: float = 0.0
    ) -> None:
        with self._pub_lock:
            if self._cmd_vel_pub is None or not self._node:
                return
            msg = TwistStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = float(x)
            msg.twist.linear.y = float(y)
            msg.twist.linear.z = float(z)
            msg.twist.angular.z = float(yaw)
            self._cmd_vel_pub.publish(msg)

    def stop_velocity(self) -> None:
        self.publish_velocity(0.0, 0.0, 0.0, 0.0)

    def call_service(
        self,
        service_type: type,
        name: str,
        request: Any,
        timeout: float = 10.0,
    ) -> tuple[bool, str]:
        if not self._node:
            return False, "ROS 1 node is not ready"
        try:
            rospy.wait_for_service(name, timeout=timeout)
        except rospy.ROSException:
            return False, f"service unavailable: {name}"
        proxy = rospy.ServiceProxy(name, service_type)
        try:
            result = proxy(request)
        except rospy.ServiceException as exc:
            return False, f"service call failed ({name}): {exc}"
        if hasattr(result, "accepted"):
            return result.accepted, result.message
        if hasattr(result, "success"):
            return result.success, result.message
        return True, "ok"

    def wait_state(
        self,
        predicate: Callable[[FlightSnapshot], bool],
        label: str,
        timeout: float = 30.0,
    ) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate(self.get_state()):
                return True
            time.sleep(0.1)
        return False
