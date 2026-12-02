"""ROS 1 telemetry subscriber producing UDP Control Protocol v2.1 state groups."""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any

import rospy
from drone_interfaces.msg import VehicleState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix

from . import contract

_logger = logging.getLogger("drone_client.telemetry")


def _quat_to_euler_enu_flu(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Return (heading_deg_cw_from_north, roll_deg, pitch_deg) from ROS ENU/FLU quaternion."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll_rad = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    # FLU: +pitch rotation around Left(+Y) is nose-down, so nose-up positive is -asin(sinp).
    pitch_rad = -math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw_enu_rad = math.atan2(siny_cosp, cosy_cosp)

    heading_deg = round((90.0 - math.degrees(yaw_enu_rad)) % 360.0, 1)
    if heading_deg >= 360.0 or heading_deg < 0.0:
        heading_deg = 0.0
    roll_deg = max(-180.0, min(180.0, round(math.degrees(roll_rad), 1)))
    pitch_deg = max(-90.0, min(90.0, round(math.degrees(pitch_rad), 1)))
    return heading_deg, roll_deg, pitch_deg


class TelemetryReporter:
    def __init__(self, node: Any = None, home_override: dict[str, float] | None = None) -> None:
        self._node = node
        self._lock = threading.Lock()

        self._connected = False
        self._armed = False
        self._in_air = False
        self._landed = True
        self._flight_phase = ""
        self._offboard = False
        self._failsafe = False
        self._failsafe_known = False
        self._armable: bool | None = None
        self._flight_mode = "UNKNOWN"
        self._status = "starting"
        self._relative_altitude_m = 0.0

        self._latitude_deg: float | None = None
        self._longitude_deg: float | None = None
        self._absolute_altitude_m: float | None = None
        self._position_enu: dict[str, float] | None = None
        self._velocity_enu: dict[str, float] | None = None
        self._heading_deg: float | None = None
        self._roll_deg: float | None = None
        self._pitch_deg: float | None = None
        self._home: dict[str, float] | None = dict(home_override) if home_override else None

        self._voltage_v: float | None = None
        self._current_a: float | None = None
        self._remaining_percent: float | None = None

        self._state_received_at: float | None = None
        self._odom_received_at: float | None = None
        self._gps_received_at: float | None = None
        self._battery_received_at: float | None = None

        self._subs: list[Any] = []

    def start(self) -> None:
        node = self._node
        if node is not None and hasattr(node, "create_subscription"):
            node.create_subscription(VehicleState, "/drone/state", self._on_state, 10)
            node.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_odometry, 10)
            node.create_subscription(NavSatFix, "/drone/telemetry/gps/fix", self._on_gps, 10)
            node.create_subscription(BatteryState, "/drone/telemetry/battery", self._on_battery, 10)
        else:
            self._subs = [
                rospy.Subscriber("/drone/state", VehicleState, self._on_state, queue_size=10),
                rospy.Subscriber("/drone/telemetry/odometry", Odometry, self._on_odometry, queue_size=10),
                rospy.Subscriber("/drone/telemetry/gps/fix", NavSatFix, self._on_gps, queue_size=10),
                rospy.Subscriber("/drone/telemetry/battery", BatteryState, self._on_battery, queue_size=10),
            ]
        _logger.info("TelemetryReporter subscriptions active")

    def _on_state(self, msg: VehicleState) -> None:
        with self._lock:
            self._connected = bool(msg.connected)
            self._armed = bool(msg.armed)
            self._in_air = bool(msg.in_air)
            self._landed = bool(msg.landed)
            self._flight_phase = str(getattr(msg, "flight_phase", "") or "")
            self._offboard = bool(msg.offboard)
            self._failsafe = bool(msg.failsafe)
            self._failsafe_known = bool(getattr(msg, "failsafe_known", False))
            self._armable = bool(msg.armable) if bool(getattr(msg, "health_known", False)) else None
            self._flight_mode = str(msg.flight_mode or "UNKNOWN")
            self._status = str(msg.status or "")
            self._relative_altitude_m = float(msg.relative_altitude_m)
            self._state_received_at = time.monotonic()

    def _on_odometry(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear
        ori = msg.pose.pose.orientation
        heading_deg, roll_deg, pitch_deg = _quat_to_euler_enu_flu(ori.w, ori.x, ori.y, ori.z)
        with self._lock:
            if all(math.isfinite(v) for v in (pos.x, pos.y, pos.z)):
                self._position_enu = {
                    "east": round(float(pos.x), 3),
                    "north": round(float(pos.y), 3),
                    "up": round(float(pos.z), 3),
                }
            if all(math.isfinite(v) for v in (vel.x, vel.y, vel.z)):
                self._velocity_enu = {
                    "east": round(float(vel.x), 3),
                    "north": round(float(vel.y), 3),
                    "up": round(float(vel.z), 3),
                }
            if all(math.isfinite(v) for v in (heading_deg, roll_deg, pitch_deg)):
                self._heading_deg = heading_deg
                self._roll_deg = roll_deg
                self._pitch_deg = pitch_deg
            self._odom_received_at = time.monotonic()

    def _on_gps(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            return
        lat, lon, alt = float(msg.latitude), float(msg.longitude), float(msg.altitude)
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            return
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0 and -500.0 <= alt <= 20000.0):
            return
        with self._lock:
            self._latitude_deg = round(lat, 7)
            self._longitude_deg = round(lon, 7)
            self._absolute_altitude_m = round(alt, 3)
            self._gps_received_at = time.monotonic()
            if self._home is None:
                self._home = {
                    "latitude_deg": self._latitude_deg,
                    "longitude_deg": self._longitude_deg,
                    "altitude_m": self._absolute_altitude_m,
                }

    def _on_battery(self, msg: BatteryState) -> None:
        with self._lock:
            self._voltage_v = float(msg.voltage)
            self._current_a = float(msg.current)
            self._remaining_percent = float(msg.percentage) * 100.0
            self._battery_received_at = time.monotonic()

    def snapshot(self, now: float | None = None) -> dict[str, Any]:
        """Thread-safe snapshot for local prechecks and guidance."""
        now = time.monotonic() if now is None else now
        with self._lock:
            state_age = self._age_ms(self._state_received_at, now)
            odom_age = self._age_ms(self._odom_received_at, now)
            gps_age = self._age_ms(self._gps_received_at, now)
            battery_age = self._age_ms(self._battery_received_at, now)
            state_fresh = state_age is not None and state_age <= contract.MAX_AGE_MS["facts"]
            odom_fresh = odom_age is not None and odom_age <= contract.MAX_AGE_MS["pose"]
            gps_fresh = (
                gps_age is not None
                and gps_age <= contract.MAX_AGE_MS["gps"]
                and self._latitude_deg is not None
                and self._longitude_deg is not None
                and self._absolute_altitude_m is not None
            )
            return {
                "state_fresh": state_fresh,
                "state_age_ms": state_age,
                "connected": bool(self._connected and state_fresh),
                "armed": self._armed,
                "in_air": self._in_air,
                "landed": self._landed,
                "flight_phase": self._resolve_flight_phase(self._in_air, self._landed),
                "offboard": self._offboard,
                "failsafe": self._failsafe if self._failsafe_known else None,
                "armable": self._armable,
                "flight_mode": self._flight_mode,
                "relative_altitude_m": self._relative_altitude_m,
                "pose_fresh": odom_fresh,
                "odom_age_ms": odom_age,
                "position_enu": dict(self._position_enu) if (odom_fresh and self._position_enu) else None,
                "velocity_enu": dict(self._velocity_enu) if (odom_fresh and self._velocity_enu) else None,
                "heading_deg": self._heading_deg if odom_fresh else None,
                "roll_deg": self._roll_deg if odom_fresh else None,
                "pitch_deg": self._pitch_deg if odom_fresh else None,
                "gps_fresh": gps_fresh,
                "gps_age_ms": gps_age,
                "battery_age_ms": battery_age,
                "home": dict(self._home) if self._home is not None else None,
            }

    def get_v2_state(
        self,
        now: float | None = None,
        *,
        control_active: bool,
        control_ready: bool,
        task_block: dict[str, Any] | None = None,
        reports: tuple[str, ...] = ("facts", "pose", "battery", "gps", "home", "task"),
    ) -> dict[str, Any]:
        """Build a contract-v2.1 ``state`` payload (B501-B509)."""
        now = time.monotonic() if now is None else now
        with self._lock:
            state_age = self._age_ms(self._state_received_at, now)
            odom_age = self._age_ms(self._odom_received_at, now)
            gps_age = self._age_ms(self._gps_received_at, now)
            battery_age = self._age_ms(self._battery_received_at, now)

            if state_age is None or state_age > contract.MAX_AGE_MS["facts"] or not self._connected:
                facts: dict[str, Any] = {
                    "age_ms": state_age if (state_age is not None and state_age <= contract.MAX_AGE_MS["facts"]) else 0,
                    "connected": False,
                    "armed": None,
                    "in_air": None,
                    "landed": None,
                    "flight_phase": None,
                    "armable": None,
                    "failsafe": None,
                    "mode": None,
                    "relative_altitude_m": None,
                    "control": {"active": False, "ready": False},
                }
            else:
                mode = self._flight_mode[:64] if self._flight_mode else None
                rel_alt = round(self._relative_altitude_m, 3) if math.isfinite(self._relative_altitude_m) else None
                landed_val = self._landed and not self._in_air
                facts = {
                    "age_ms": state_age,
                    "connected": True,
                    "armed": self._armed,
                    "in_air": self._in_air,
                    "landed": landed_val,
                    "flight_phase": self._resolve_flight_phase(self._in_air, landed_val),
                    "armable": self._armable,
                    "failsafe": self._failsafe if self._failsafe_known else None,
                    "mode": mode,
                    "relative_altitude_m": rel_alt,
                    "control": {
                        "active": bool(control_active),
                        # Contract semantic rule: control.active requires control.ready.
                        "ready": bool(control_active or control_ready),
                    },
                }

            if odom_age is not None and odom_age <= contract.MAX_AGE_MS["pose"]:
                pose: dict[str, Any] = {
                    "age_ms": odom_age,
                    "heading_deg": self._heading_deg,
                    "position_enu_m": dict(self._position_enu) if self._position_enu is not None else None,
                    "velocity_enu_m_s": dict(self._velocity_enu) if self._velocity_enu is not None else None,
                }
                if self._roll_deg is not None:
                    pose["roll_deg"] = self._roll_deg
                if self._pitch_deg is not None:
                    pose["pitch_deg"] = self._pitch_deg
            else:
                pose = {
                    "age_ms": 0,
                    "heading_deg": None,
                    "position_enu_m": None,
                    "velocity_enu_m_s": None,
                }

            data: dict[str, Any] = {"facts": facts, "pose": pose}

            if "battery" in reports and battery_age is not None and battery_age <= contract.MAX_AGE_MS["battery"]:
                remaining = self._bounded_or_none(self._remaining_percent, 0.0, 100.0, 1)
                voltage = self._bounded_or_none(self._voltage_v, 0.0, 1000.0, 2)
                current = self._bounded_or_none(self._current_a, -1000.0, 1000.0, 2)
                if any(v is not None for v in (remaining, voltage, current)):
                    data["battery"] = {
                        "age_ms": battery_age,
                        "remaining_percent": remaining,
                        "voltage_v": voltage,
                        "current_a": current,
                    }

            if (
                "gps" in reports
                and gps_age is not None
                and gps_age <= contract.MAX_AGE_MS["gps"]
                and self._latitude_deg is not None
                and self._longitude_deg is not None
                and self._absolute_altitude_m is not None
            ):
                data["gps"] = {
                    "age_ms": gps_age,
                    "latitude_deg": self._latitude_deg,
                    "longitude_deg": self._longitude_deg,
                    "absolute_altitude_m": self._absolute_altitude_m,
                    "fix_type": 3,
                }

            if "home" in reports and self._home is not None:
                data["home"] = {
                    "age_ms": None,
                    "latitude_deg": self._home["latitude_deg"],
                    "longitude_deg": self._home["longitude_deg"],
                    "altitude_m": self._home["altitude_m"],
                }

            if (
                "task" in reports
                and task_block is not None
                and task_block.get("age_ms", 0) <= contract.MAX_AGE_MS["task"]
            ):
                data["task"] = task_block

            return data

    # ------------------------------------------------------------------ helpers

    def _resolve_flight_phase(self, in_air: bool, landed: bool) -> str:
        phase = self._flight_phase
        if phase not in ("ground", "taking_off", "airborne", "landing"):
            if self._flight_mode == "TAKEOFF":
                phase = "taking_off"
            elif self._flight_mode == "LAND":
                phase = "landing"
            elif in_air:
                phase = "airborne"
            else:
                phase = "ground"
        if phase == "ground" and in_air:
            phase = "airborne"
        elif phase == "airborne" and landed:
            phase = "ground"
        return phase

    @staticmethod
    def _finite_or_none(value: float | None) -> float | None:
        return value if value is not None and math.isfinite(value) else None

    @classmethod
    def _bounded_or_none(cls, value: float | None, lower: float, upper: float, digits: int) -> float | None:
        val = cls._finite_or_none(value)
        if val is None or not (lower <= val <= upper):
            return None
        return round(val, digits)

    @staticmethod
    def _age_ms(received_at: float | None, now: float) -> int | None:
        if received_at is None:
            return None
        return max(0, int((now - received_at) * 1000))

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def armed(self) -> bool:
        with self._lock:
            return self._armed

    @property
    def in_air(self) -> bool:
        with self._lock:
            return self._in_air

    @property
    def landed(self) -> bool:
        with self._lock:
            return self._landed

    @property
    def vertical_speed_enu_m_s(self) -> float | None:
        with self._lock:
            age = self._age_ms(self._odom_received_at, time.monotonic())
            if age is None or age > contract.MAX_AGE_MS["pose"] or not self._velocity_enu:
                return None
            return self._velocity_enu.get("up")

    @property
    def state_is_fresh(self) -> bool:
        with self._lock:
            age = self._age_ms(self._state_received_at, time.monotonic())
            return age is not None and age <= contract.MAX_AGE_MS["facts"]
