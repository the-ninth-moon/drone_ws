"""ROS 2 telemetry subscriber with thread-safe snapshots.

Subscribes to ``/drone/state``, ``/drone/telemetry/odometry`` and
``/drone/telemetry/battery``.  Callbacks update a locked snapshot so that
the UDP reporting timers (which run on the ROS executor thread) can read
consistent data without blocking the subscription callbacks.
"""

from __future__ import annotations

import logging
import math
import threading
import time

from drone_interfaces.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, NavSatFix

from .enu_heading import heading_from_quaternion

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
        self._failsafe_known = False
        self._armable: bool | None = None
        self._flight_mode = "UNKNOWN"
        self._status = "starting"
        self._relative_altitude_m = 0.0

        # Position / GPS from odometry.
        self._latitude_deg: float | None = None
        self._longitude_deg: float | None = None
        self._absolute_altitude_m: float | None = None
        self._position_enu: dict[str, float] | None = None
        self._velocity_enu: dict[str, float] | None = None
        # Compass heading for the V1 ``heading_deg`` field (None = unknown).
        self._heading_deg: float | None = None

        # Battery.
        self._voltage_v: float | None = None
        self._current_a: float | None = None
        self._remaining_percent: float | None = None

        # ROS headers may use simulation time, so V1 reports a null source
        # timestamp and a monotonic local-receipt age until a true wall-clock
        # sensor timestamp is available.
        self._state_received_at: float | None = None
        self._odom_received_at: float | None = None
        self._gps_received_at: float | None = None
        self._battery_received_at: float | None = None

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def start(self) -> None:
        node = self._node
        if node is None:
            return
        node.create_subscription(VehicleState, "/drone/state", self._on_state, 10)
        node.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_odometry, 10)
        node.create_subscription(NavSatFix, "/drone/telemetry/gps/fix", self._on_gps, 10)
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
            self._failsafe_known = bool(getattr(msg, "failsafe_known", False))
            self._armable = msg.armable if bool(getattr(msg, "health_known", False)) else None
            self._flight_mode = msg.flight_mode
            self._status = msg.status
            self._relative_altitude_m = msg.relative_altitude_m
            self._state_received_at = time.monotonic()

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
            self._odom_received_at = time.monotonic()
            orientation = msg.pose.pose.orientation
            self._heading_deg = heading_from_quaternion(
                orientation.w, orientation.x, orientation.y, orientation.z,
            )

    def _on_gps(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            return
        with self._lock:
            self._latitude_deg = msg.latitude
            self._longitude_deg = msg.longitude
            self._absolute_altitude_m = msg.altitude
            self._gps_received_at = time.monotonic()

    def _on_battery(self, msg: BatteryState) -> None:
        with self._lock:
            self._voltage_v = msg.voltage
            self._current_a = msg.current
            self._remaining_percent = msg.percentage * 100.0
            self._battery_received_at = time.monotonic()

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
            if self._position_enu is not None:
                data["position_enu_m"] = dict(self._position_enu)
            if self._velocity_enu is not None:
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

    def get_v1_vehicle_state(self, *, velocity_control_active: bool, velocity_control_ready: bool) -> dict:
        """Return a V1 payload without inventing facts from stale ROS data."""
        with self._lock:
            age_ms = self._age_ms(self._state_received_at)
            if age_ms is None:
                return self._unknown_state("starting")
            if age_ms > 1000:
                return self._unknown_state("degraded")
            connected = self._connected
            if not connected:
                return {
                    "sample_timestamp_ms": None, "sample_age_ms": age_ms,
                    "connected": False, "armed": None, "in_air": None, "landed": None,
                    "velocity_control_active": None, "velocity_control_ready": None,
                    "failsafe": None, "armable": None, "flight_mode": None,
                    "status": "disconnected", "relative_altitude_m": None,
                }
            return {
                "sample_timestamp_ms": None, "sample_age_ms": age_ms,
                "connected": True, "armed": self._armed, "in_air": self._in_air,
                "landed": self._landed, "velocity_control_active": velocity_control_active,
                "velocity_control_ready": velocity_control_ready,
                "failsafe": self._failsafe if self._failsafe_known else None,
                "armable": self._armable, "flight_mode": self._flight_mode,
                "status": "connected", "relative_altitude_m": self._relative_altitude_m,
            }

    def get_v1_telemetry(self) -> dict | None:
        """Return only fresh ENU/GPS groups, or None when none are available."""
        with self._lock:
            data: dict = {"sample_timestamp_ms": None}
            ages: list[int] = []
            odom_age = self._age_ms(self._odom_received_at)
            odom_fresh = odom_age is not None and odom_age <= 1000
            if odom_fresh:
                if self._position_enu is not None:
                    data["position_enu_m"] = dict(self._position_enu)
                if self._velocity_enu is not None:
                    data["velocity_enu_m_s"] = dict(self._velocity_enu)
                ages.append(odom_age)
            # heading_deg is required by the contract: the heading is derived from
            # the same odometry sample, so it is null exactly when odometry is.
            heading = self._heading_deg if odom_fresh else None
            data["heading_deg"] = round(heading, 1) if heading is not None else None
            gps_age = self._age_ms(self._gps_received_at)
            if gps_age is not None and gps_age <= 1000 and all(
                value is not None for value in (self._latitude_deg, self._longitude_deg, self._absolute_altitude_m)
            ):
                data["gps"] = {
                    "latitude_deg": self._latitude_deg,
                    "longitude_deg": self._longitude_deg,
                    "absolute_altitude_m": self._absolute_altitude_m,
                }
                ages.append(gps_age)
            if not ages:
                return None
            data["sample_age_ms"] = max(ages)
            return data

    def get_v1_battery(self) -> dict | None:
        with self._lock:
            age_ms = self._age_ms(self._battery_received_at)
            if age_ms is None or age_ms > 5000:
                return None
            values = {
                "voltage_v": self._nonnegative_or_none(self._voltage_v),
                "current_a": self._finite_or_none(self._current_a),
                # PX4 may publish an initialization sentinel (for example
                # -1) before a battery estimate is available.  V1 treats an
                # unknown value as null; never clamp it and falsely report a
                # valid charge level.
                "remaining_percent": self._bounded_or_none(self._remaining_percent, 0.0, 100.0),
            }
            if all(value is None for value in values.values()):
                return None
            return {"sample_timestamp_ms": None, "sample_age_ms": age_ms, **values}

    @staticmethod
    def _finite_or_none(value: float | None) -> float | None:
        return value if value is not None and math.isfinite(value) else None

    @classmethod
    def _nonnegative_or_none(cls, value: float | None) -> float | None:
        value = cls._finite_or_none(value)
        return value if value is not None and value >= 0.0 else None

    @classmethod
    def _bounded_or_none(cls, value: float | None, lower: float, upper: float) -> float | None:
        value = cls._finite_or_none(value)
        return value if value is not None and lower <= value <= upper else None

    @staticmethod
    def _age_ms(received_at: float | None) -> int | None:
        return None if received_at is None else int((time.monotonic() - received_at) * 1000)

    @staticmethod
    def _unknown_state(status: str) -> dict:
        return {
            "sample_timestamp_ms": None, "sample_age_ms": None,
            "connected": False, "armed": None, "in_air": None, "landed": None,
            "velocity_control_active": None, "velocity_control_ready": None,
            "failsafe": None, "armable": None, "flight_mode": None,
            "status": status, "relative_altitude_m": None,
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

    @property
    def armable(self) -> bool | None:
        with self._lock:
            return self._armable

    @property
    def relative_altitude_m(self) -> float | None:
        with self._lock:
            return self._relative_altitude_m if self._state_received_at is not None else None

    @property
    def failsafe(self) -> bool | None:
        with self._lock:
            return self._failsafe if self._failsafe_known else None

    @property
    def vertical_speed_enu_m_s(self) -> float | None:
        """Return fresh ENU vertical speed when odometry is available."""
        with self._lock:
            age_ms = self._age_ms(self._odom_received_at)
            if age_ms is None or age_ms > 1000 or self._velocity_enu is None:
                return None
            value = self._velocity_enu.get("up")
            return value if isinstance(value, (int, float)) and math.isfinite(value) else None

    @property
    def state_is_fresh(self) -> bool:
        with self._lock:
            age_ms = self._age_ms(self._state_received_at)
            return age_ms is not None and age_ms <= 1000
