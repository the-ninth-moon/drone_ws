"""Subscribe to ROS 1 telemetry and update the shared ``RosBridge`` snapshot."""

from __future__ import annotations

import logging
from typing import Any

import rospy
from drone_interfaces.msg import VehicleState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState

from .ros_bridge import RosBridge

_logger = logging.getLogger("drone_web.state_monitor")


class StateMonitor:
    """Attaches subscriptions to the live node and routes data to the bridge."""

    def __init__(self, bridge: RosBridge) -> None:
        self._bridge = bridge
        self._subs: list[Any] = []

    def attach(self, node: Any) -> None:
        if not node:
            _logger.warning("StateMonitor.attach() called with no node")
            return
        self._subs = [
            rospy.Subscriber("/drone/state", VehicleState, self._on_state, queue_size=10),
            rospy.Subscriber("/drone/telemetry/odometry", Odometry, self._on_odometry, queue_size=10),
            rospy.Subscriber("/drone/telemetry/battery", BatteryState, self._on_battery, queue_size=10),
        ]
        _logger.info("StateMonitor subscriptions active")

    def _on_state(self, msg: VehicleState) -> None:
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
        self._bridge.update_state(
            position_x=msg.pose.pose.position.x,
            position_y=msg.pose.pose.position.y,
            position_z=msg.pose.pose.position.z,
        )

    def _on_battery(self, msg: BatteryState) -> None:
        self._bridge.update_state(
            battery_voltage_v=msg.voltage,
            battery_remaining_percent=msg.percentage * 100.0,
        )
