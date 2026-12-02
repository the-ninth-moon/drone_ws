"""Coordinate conversions at the MAVSDK/ROS boundary."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BodyVelocity:
    forward_m_s: float
    right_m_s: float
    down_m_s: float
    yaw_speed_deg_s: float


def ros_body_to_mavsdk(forward: float, left: float, up: float, yaw_rate: float) -> BodyVelocity:
    """Convert ROS FLU Twist values to MAVSDK FRD body values."""
    return BodyVelocity(
        forward_m_s=forward,
        right_m_s=-left,
        down_m_s=-up,
        yaw_speed_deg_s=-math.degrees(yaw_rate),
    )


def ros_odom_to_mavsdk_body(
    east: float, north: float, up: float, yaw_rate: float, yaw_ned_deg: float
) -> BodyVelocity:
    """Convert ENU velocity into body FRD using the current NED yaw."""
    yaw = math.radians(yaw_ned_deg)
    down = -up
    forward = north * math.cos(yaw) + east * math.sin(yaw)
    right = east * math.cos(yaw) - north * math.sin(yaw)
    return BodyVelocity(
        forward_m_s=forward,
        right_m_s=right,
        down_m_s=down,
        yaw_speed_deg_s=-math.degrees(yaw_rate),
    )


def ned_to_enu(north: float, east: float, down: float) -> tuple[float, float, float]:
    """Convert a local NED vector to ROS ENU."""
    return east, north, -down


def mavsdk_quaternion_to_ros(q) -> tuple[float, float, float, float]:
    """Convert MAVSDK attitude (NED/FRD) to ROS attitude (ENU/FLU)."""
    w, x, y, z = q.w, q.x, q.y, q.z
    r00 = 1 - 2 * (y * y + z * z)
    r01 = 2 * (x * y - z * w)
    r02 = 2 * (x * z + y * w)
    r10 = 2 * (x * y + z * w)
    r11 = 1 - 2 * (x * x + z * z)
    r12 = 2 * (y * z - x * w)
    r20 = 2 * (x * z - y * w)
    r21 = 2 * (y * z + x * w)
    r22 = 1 - 2 * (x * x + y * y)
    # R_enu_ned * R_ned_frd * R_frd_flu.
    a = ((r10, r11, r12), (r00, r01, r02), (-r20, -r21, -r22))
    m = ((a[0][0], -a[0][1], -a[0][2]), (a[1][0], -a[1][1], -a[1][2]), (a[2][0], -a[2][1], -a[2][2]))
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        rw = 0.25 * s
        rx = (m[2][1] - m[1][2]) / s
        ry = (m[0][2] - m[2][0]) / s
        rz = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        rw = (m[2][1] - m[1][2]) / s
        rx = 0.25 * s
        ry = (m[0][1] + m[1][0]) / s
        rz = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        rw = (m[0][2] - m[2][0]) / s
        rx = (m[0][1] + m[1][0]) / s
        ry = 0.25 * s
        rz = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        rw = (m[1][0] - m[0][1]) / s
        rx = (m[0][2] + m[2][0]) / s
        ry = (m[1][2] + m[2][1]) / s
        rz = 0.25 * s
    return rw, rx, ry, rz
