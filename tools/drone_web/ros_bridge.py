"""Threaded ROS 2 bridge for the web control panel.

Owns the single ``rclpy`` node used by all server-side modules.  The node runs
in a daemon thread with a ``MultiThreadedExecutor`` so that Flask (which blocks
the main thread) and ROS 2 can coexist without one starving the other.

Shared state is protected by a ``threading.Lock``; every public read / write
method acquires it so that concurrent access from the HTTP request thread and
the subscription callbacks is safe.

The service-call helper (``_call`` / ``_call_async``) mirrors the pattern used in
``tools/drone_control.py``.
"""

from __future__ import annotations

import threading
import time
from concurrent.futures import TimeoutError
from dataclasses import dataclass, field
from typing import Any, Callable

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff


@dataclass
class FlightSnapshot:
    """Thread-safe snapshot of the latest flight state.

    Updated by ``StateMonitor`` subscriptions and polled by Flask SSE endpoints.
    """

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
    yaw_deg: float = 0.0
    armable: bool = False
    local_position_ok: bool = False
    global_position_ok: bool = False
    home_position_ok: bool = False
    battery_voltage_v: float = 0.0
    battery_remaining_percent: float = 0.0


class RosBridge:
    """Thin wrapper that starts and owns the ROS 2 background thread."""

    def __init__(self) -> None:
        self._node: Node | None = None
        self._executor: MultiThreadedExecutor | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._shutdown_flag = threading.Event()
        # Shared state — acquire this lock when reading or writing the snapshot.
        self._state_lock = threading.Lock()
        self._snapshot = FlightSnapshot()
        # Publishers created lazily once the node is alive.
        self._cmd_vel_pub = None
        self._goal_pub = None
        self._pub_lock = threading.Lock()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Launch the ROS 2 node in a daemon thread and block until ready."""
        self._thread = threading.Thread(
            target=self._spin, name="drone-web-ros", daemon=True
        )
        self._thread.start()
        if not self._ready.wait(timeout=10.0):
            raise RuntimeError("ROS 2 node did not become ready within 10 s")

    def _spin(self) -> None:
        """Main entry-point for the background thread."""
        rclpy.init()
        self._node = Node("drone_web")
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._node)
        # Create publishers once the node exists.
        with self._pub_lock:
            self._cmd_vel_pub = self._node.create_publisher(
                TwistStamped, "/drone/cmd_vel", 10
            )
            # Goal topic consumed by the YOPO policy node (it subscribes to
            # /move_base_simple/goal).  Clicking the map panel publishes here.
            self._goal_pub = self._node.create_publisher(
                PoseStamped, "/move_base_simple/goal", 10
            )
        self._ready.set()
        try:
            self._executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            self._node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    def shutdown(self) -> None:
        """Stop the executor and join the background thread."""
        self._shutdown_flag.set()
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)

    @property
    def node(self) -> Node | None:
        """Return the live ROS 2 node (may be None before ``start()`` finishes)."""
        return self._node

    # ------------------------------------------------------------------
    # Shared flight-state access
    # ------------------------------------------------------------------

    def update_state(self, **kwargs: Any) -> None:
        """Update one or more fields of the shared flight snapshot (thread-safe)."""
        with self._state_lock:
            for key, value in kwargs.items():
                if hasattr(self._snapshot, key):
                    setattr(self._snapshot, key, value)

    def get_state(self) -> FlightSnapshot:
        """Return a copy of the latest flight snapshot (thread-safe)."""
        with self._state_lock:
            return FlightSnapshot(**self._snapshot.__dict__)

    # ------------------------------------------------------------------
    # Velocity publishing
    # ------------------------------------------------------------------

    def publish_velocity(
        self, x: float = 0.0, y: float = 0.0, z: float = 0.0, yaw: float = 0.0
    ) -> None:
        """Publish a ``TwistStamped`` to ``/drone/cmd_vel`` (thread-safe)."""
        with self._pub_lock:
            if self._cmd_vel_pub is None or self._node is None:
                return
            msg = TwistStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = float(x)
            msg.twist.linear.y = float(y)
            msg.twist.linear.z = float(z)
            msg.twist.angular.z = float(yaw)
            self._cmd_vel_pub.publish(msg)

    def stop_velocity(self) -> None:
        """Convenience wrapper that publishes a zero-velocity command."""
        self.publish_velocity(0.0, 0.0, 0.0, 0.0)

    # ------------------------------------------------------------------
    # YOPO goal publishing
    # ------------------------------------------------------------------

    def publish_goal(self, x: float, y: float, z: float = 2.0) -> bool:
        """Publish a YOPO goal (``PoseStamped`` on ``/move_base_simple/goal``).

        The YOPO node reads only ``position.x``/``position.y`` and pins the
        altitude itself, so ``z`` is informational.  Returns False if the node
        is not ready.
        """
        with self._pub_lock:
            if self._goal_pub is None or self._node is None:
                return False
            msg = PoseStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = "world"
            msg.pose.position.x = float(x)
            msg.pose.position.y = float(y)
            msg.pose.position.z = float(z)
            msg.pose.orientation.w = 1.0
            self._goal_pub.publish(msg)
            return True

    def goal_subscribers(self) -> int:
        """Number of subscribers on the goal topic (YOPO present when > 0)."""
        with self._pub_lock:
            if self._goal_pub is None:
                return -1
            return self._goal_pub.get_subscription_count()

    # ------------------------------------------------------------------
    # Service helpers (mirrors ``tools/drone_control.py``)
    # ------------------------------------------------------------------

    def call_service(
        self,
        service_type: type,
        name: str,
        request: Any,
        timeout: float = 10.0,
    ) -> tuple[bool, str]:
        """Synchronous service call with timeout.

        Returns ``(success, message)`` for simple services (SetBool, Trigger)
        and ``(accepted, message)`` for Takeoff.
        """
        node = self._node
        if node is None:
            return False, "ROS 2 node is not ready"
        client = node.create_client(service_type, name)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_service(timeout_sec=0.5):
                break
            time.sleep(0.05)
        else:
            return False, f"service unavailable: {name}"

        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline and rclpy.ok():
            time.sleep(0.05)
        if not future.done() or future.result() is None:
            return False, f"service timed out: {name}"
        result = future.result()
        # Inspect the result type to return the right tuple.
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
        """Block until *predicate* matches the shared snapshot or timeout.

        Returns ``True`` when the condition is met, ``False`` on timeout.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if predicate(self.get_state()):
                return True
            time.sleep(0.1)
        return False
