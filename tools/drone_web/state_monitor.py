"""Subscribe to ROS telemetry and update the shared ``RosBridge`` snapshot.

Callbacks fire on the executor's thread; the bridge serialises access with
its internal lock so the Flask thread always sees a consistent view.
"""

from __future__ import annotations

import logging
import math

from drone_interfaces.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from .ros_bridge import RosBridge

_logger = logging.getLogger("drone_web.state_monitor")


def _yaw_deg_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Heading (ENU, radians from East, CCW) of a ROS ENU/FLU quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


class StateMonitor:
    """Attaches subscriptions to the live node and routes data to the bridge."""

    def __init__(self, bridge: RosBridge) -> None:
        self._bridge = bridge

    def attach(self, node: Node) -> None:
        """Create subscriptions on *node*.

        Must be called after ``bridge.start()`` so the node exists.  This
        method is idempotent — calling it a second time is a no-op.
        """
        if not node:
            _logger.warning("StateMonitor.attach() called with no node")
            return
        node.create_subscription(
            VehicleState, "/drone/state", self._on_state, 10
        )
        node.create_subscription(
            Odometry, "/drone/telemetry/odometry", self._on_odometry, 10
        )
        node.create_subscription(
            BatteryState, "/drone/telemetry/battery", self._on_battery, 10
        )
        _logger.info("StateMonitor subscriptions active")

    # ------------------------------------------------------------------
    # Callbacks — execute on the MultiThreadedExecutor thread
    # ------------------------------------------------------------------

    def _on_state(self, msg: VehicleState) -> None:
        """Forward the fields of ``drone_interfaces/VehicleState``."""
        self._bridge.update_state(
            connected=msg.connected,
            armed=msg.armed,
            in_air=msg.in_air,
            landed=msg.landed,
            offboard=msg.offboard,
            flight_mode=msg.flight_mode,
            status=msg.status,
            relative_altitude_m=msg.relative_altitude_m,
            armable=msg.armable,
            local_position_ok=msg.local_position_ok,
            global_position_ok=msg.global_position_ok,
            home_position_ok=msg.home_position_ok,
        )

    def _on_odometry(self, msg: Odometry) -> None:
        """Capture ENU position and heading for the map panel."""
        q = msg.pose.pose.orientation
        self._bridge.update_state(
            position_x=msg.pose.pose.position.x,
            position_y=msg.pose.pose.position.y,
            position_z=msg.pose.pose.position.z,
            yaw_deg=_yaw_deg_from_quaternion(q.x, q.y, q.z, q.w),
        )

    def _on_battery(self, msg: BatteryState) -> None:
        """Capture battery voltage and remaining percentage."""
        self._bridge.update_state(
            battery_voltage_v=msg.voltage,
            battery_remaining_percent=msg.percentage * 100.0,
        )
