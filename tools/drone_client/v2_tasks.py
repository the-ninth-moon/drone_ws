"""Long-running ``goto`` task guidance and progress tracking for Protocol v2.0."""

from __future__ import annotations

import math
from typing import Any

from . import contract

METERS_PER_DEG_LAT = 111320.0
DEFAULT_TASK_TIMEOUT_S = 180.0


def geo_to_enu(
    home: dict[str, float],
    latitude_deg: float,
    longitude_deg: float,
    relative_altitude_m: float | None,
    current_up_m: float,
) -> tuple[float, float, float]:
    """Convert WGS84 target coordinates into local ENU relative to home."""
    north = (latitude_deg - home["latitude_deg"]) * METERS_PER_DEG_LAT
    scale_lon = max(1e-6, math.cos(math.radians(home["latitude_deg"])))
    east = (longitude_deg - home["longitude_deg"]) * (METERS_PER_DEG_LAT * scale_lon)
    up = float(current_up_m if relative_altitude_m is None else relative_altitude_m)
    return east, north, up


def enu_velocity_to_ros_body(
    ve: float, vn: float, vu: float, yaw_rate_deg_s: float, heading_deg: float
) -> tuple[float, float, float, float]:
    """Convert ENU linear velocity + CW deg/s yaw rate to ROS FLU body Twist."""
    yaw_rad = math.radians(heading_deg)
    forward = vn * math.cos(yaw_rad) + ve * math.sin(yaw_rad)
    right = ve * math.cos(yaw_rad) - vn * math.sin(yaw_rad)
    return forward, -right, vu, -math.radians(yaw_rate_deg_s)


class GotoTask:
    """Proportional ENU guidance for ``goto`` issuing ROS body Twist commands."""

    def __init__(
        self,
        request_id: str,
        params: dict[str, Any],
        *,
        home: dict[str, float] | None,
        current_pos: dict[str, float],
        max_speed_m_s: float,
        max_up_m_s: float,
        max_yaw_rate_deg_s: float,
        acceptance_radius_m: float,
        now: float,
        started_at_ms: int,
        timeout_s: float = DEFAULT_TASK_TIMEOUT_S,
    ) -> None:
        position = params["position"]
        frame = position["frame"]
        if frame == "wgs84":
            if home is None:
                raise ValueError("home position is unavailable for wgs84 goto")
            east, north, up = geo_to_enu(
                home,
                float(position["latitude_deg"]),
                float(position["longitude_deg"]),
                position.get("relative_altitude_m"),
                float(current_pos["up"]),
            )
        else:
            east = float(position["east_m"])
            north = float(position["north_m"])
            up = float(position["up_m"])

        self.request_id = request_id
        self.frame = frame
        self.goal_east = east
        self.goal_north = north
        self.goal_up = up
        requested_speed = params.get("speed_m_s")
        self.speed_m_s = float(max_speed_m_s if requested_speed is None else requested_speed)
        self.max_up_m_s = float(max_up_m_s)
        self.max_yaw_rate_deg_s = float(max_yaw_rate_deg_s)
        self.yaw_deg = None if params.get("yaw_deg") is None else float(params["yaw_deg"])
        self.radius = float(acceptance_radius_m)
        self.timeout_s = float(timeout_s)
        self.started_at = now
        self.started_at_ms = int(started_at_ms)
        self.phase = "starting"
        self.percent = 0.0
        self.cancelled = False
        self.arrived = False
        self.initial_distance = max(
            math.hypot(self.goal_east - float(current_pos["east"]), self.goal_north - float(current_pos["north"])),
            1e-3,
        )

    def horizontal_distance_from(self, pos: dict[str, float]) -> float:
        return math.hypot(self.goal_east - float(pos["east"]), self.goal_north - float(pos["north"]))

    def update(
        self, pos: dict[str, float], heading_deg: float, now: float
    ) -> tuple[str, tuple[float, float, float, float]]:
        """Step guidance; return ``(outcome, (ros_vx, ros_vy, ros_vz, ros_yaw_rad_s))``."""
        if self.cancelled:
            return "cancelled", (0.0, 0.0, 0.0, 0.0)
        if self.arrived:
            return "arrived", (0.0, 0.0, 0.0, 0.0)

        de = self.goal_east - float(pos["east"])
        dn = self.goal_north - float(pos["north"])
        du = self.goal_up - float(pos["up"])
        distance = math.hypot(de, dn)

        if distance <= self.radius and abs(du) <= self.radius:
            self.phase = "finishing"
            self.percent = 100.0
            self.arrived = True
            return "arrived", (0.0, 0.0, 0.0, 0.0)

        if now - self.started_at > self.timeout_s:
            return "timeout", (0.0, 0.0, 0.0, 0.0)

        horiz_speed = min(self.speed_m_s, max(0.3, 1.2 * distance))
        if distance > 1e-6:
            ve = de / distance * horiz_speed
            vn = dn / distance * horiz_speed
        else:
            ve = vn = 0.0
        vu = max(-min(0.6, self.max_up_m_s), min(min(0.6, self.max_up_m_s), du))

        yaw_rate_deg_s = 0.0
        if self.yaw_deg is not None:
            err_deg = ((self.yaw_deg - heading_deg + 180.0) % 360.0) - 180.0
            yaw_rate_deg_s = max(-self.max_yaw_rate_deg_s, min(self.max_yaw_rate_deg_s, 1.5 * err_deg))

        travelled = 1.0 - min(distance / self.initial_distance, 1.0)
        self.percent = max(self.percent, travelled * 100.0)
        if distance <= 2.0 * self.radius:
            self.phase = "finishing"
        elif now - self.started_at > 0.4:
            self.phase = "executing"
        if self.phase != "finishing":
            self.percent = min(self.percent, 99.0)

        body = enu_velocity_to_ros_body(ve, vn, vu, yaw_rate_deg_s, heading_deg)
        return "running", body

    def state_block(self, now: float) -> dict[str, Any]:
        return {
            "age_ms": 0,
            "id": self.request_id,
            "action": "goto",
            "phase": self.phase,
            "percent": round(self.percent, 1),
            "started_at_ms": self.started_at_ms,
        }

    def result_data(self, status: str, code: str, message: str, now: float) -> dict[str, Any]:
        return contract.result_data(
            self.request_id,
            status,
            code,
            message,
            elapsed_ms=int((now - self.started_at) * 1000),
        )
