"""ROS 2 telemetry subscriber with thread-safe snapshots.

Subscribes to ``/drone/state``, ``/drone/telemetry/odometry`` and
``/drone/telemetry/battery``.  Callbacks update a locked snapshot so that
the UDP reporting timers (which run on the ROS executor thread) can read
consistent data without blocking the subscription callbacks.
"""

from __future__ import annotations

import logging
import threading

from drone_interfaces.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

_logger = logging.getLogger("drone_client.telemetry")


class TelemetryReporter:
    def __init__(self, node: Node) -> None:
        self._node = node
        self._lock = threading.Lock()

        # Mirror the fields of drone_interfaces/VehicleState + extras.
        self._connected = False
        self._armed = False
        self._in_air = False
        self._landed = True
        self._offboard = False
        self._failsafe = False
        self._flight_mode = "UNKNOWN"
        self._status = "starting"
        self._relative_altitude_m = 0.0

        # Position / GPS from odometry.
        self._latitude_deg: float | None = None
        self._longitude_deg: float | None = None
        self._absolute_altitude_m: float | None = None
        self._position_enu = {"east": 0.0, "north": 0.0, "up": 0.0}
        self._velocity_enu = {"east": 0.0, "north": 0.0, "up": 0.0}

        # Battery.
        self._voltage_v = 0.0
        self._current_a = 0.0
        self._remaining_percent = 0.0

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def start(self) -> None:
        node = self._node
        if node is None:
            return
        node.create_subscription(VehicleState, "/drone/state", self._on_state, 10)
        node.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_odometry, 10)
        node.create_subscription(BatteryState, "/drone/telemetry/battery", self._on_battery, 10)
        _logger.info("TelemetryReporter subscriptions active")

    # ------------------------------------------------------------------
    # Callbacks (fire on ROS executor thread)
    # ------------------------------------------------------------------

    def _on_state(self, msg: VehicleState) -> None:
        with self._lock:
            self._connected = msg.connected
            self._armed = msg.armed
            self._in_air = msg.in_air
            self._landed = msg.landed
            self._offboard = msg.offboard
            self._failsafe = msg.failsafe
            self._flight_mode = msg.flight_mode
            self._status = msg.status
            self._relative_altitude_m = msg.relative_altitude_m

    def _on_odometry(self, msg: Odometry) -> None:
        with self._lock:
            self._position_enu = {
                "east": msg.pose.pose.position.x,
                "north": msg.pose.pose.position.y,
                "up": msg.pose.pose.position.z,
            }
            self._velocity_enu = {
                "east": msg.twist.twist.linear.x,
                "north": msg.twist.twist.linear.y,
                "up": msg.twist.twist.linear.z,
            }

    def _on_battery(self, msg: BatteryState) -> None:
        with self._lock:
            self._voltage_v = msg.voltage
            self._current_a = msg.current
            self._remaining_percent = msg.percentage * 100.0

    # ------------------------------------------------------------------
    # Thread-safe snapshots
    # ------------------------------------------------------------------

    def get_vehicle_state(self) -> dict:
        """Return a dict suitable for ``encode_vehicle_state``."""
        with self._lock:
            return {
                "connected": self._connected,
                "armed": self._armed,
                "in_air": self._in_air,
                "landed": self._landed,
                "offboard": self._offboard,
                "failsafe": self._failsafe,
                "flight_mode": self._flight_mode,
                "status": self._status,
                "relative_altitude_m": self._relative_altitude_m,
            }

    def get_telemetry(self) -> dict:
        """Return a dict suitable for ``encode_telemetry``.

        Only populates fields that have valid data.
        """
        with self._lock:
            data: dict = {}
            if self._latitude_deg is not None:
                data["latitude_deg"] = self._latitude_deg
                data["longitude_deg"] = self._longitude_deg
                data["absolute_altitude_m"] = self._absolute_altitude_m
            data["position_enu_m"] = dict(self._position_enu)
            data["velocity_enu_m_s"] = dict(self._velocity_enu)
            return data

    def get_battery(self) -> dict:
        """Return a dict suitable for ``encode_battery``."""
        with self._lock:
            return {
                "voltage_v": self._voltage_v,
                "current_a": self._current_a,
                "remaining_percent": self._remaining_percent,
            }

    # ------------------------------------------------------------------
    # Convenience accessors
    # ------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def in_air(self) -> bool:
        with self._lock:
            return self._in_air

    @property
    def armed(self) -> bool:
        with self._lock:
            return self._armed

    @property
    def landed(self) -> bool:
        with self._lock:
            return self._landed

    @property
    def offboard(self) -> bool:
        with self._lock:
            return self._offboard
