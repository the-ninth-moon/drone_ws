"""Frame math for feeding a VIO/odometry source into PX4 external vision.

Conventions
-----------
VINS-Fusion publishes the *IMU body* pose in its own, gravity-aligned world
frame (``z`` up).  PX4's external-vision interface wants body FRD in local NED.
This module keeps every intermediate in explicit rotation matrices so the
mounting rotation between the camera/IMU and the airframe cannot be silently
lost in a quaternion sign.

The only calibration needed is ``C``: the rotation from the VIO body frame
(the D435i IMU frame) to the airframe body frame (FRD, x forward / y right /
z down).  Everything else is derived from one paired sample of VIO and PX4
while the vehicle is stationary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

import numpy as np

# ENU (ROS) <-> NED (PX4) and FLU <-> FRD axis permutations.
NED_FROM_ENU = np.array(
    [
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ]
)
FRD_FROM_FLU = np.diag([1.0, -1.0, -1.0])
ENU_FROM_NED = NED_FROM_ENU.T
FLU_FROM_FRD = FRD_FROM_FLU  # the permutation is its own inverse


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ZYX (yaw-pitch-roll) intrinsic rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def matrix_to_rpy(matrix: np.ndarray) -> tuple[float, float, float]:
    """Inverse of :func:`rpy_to_matrix`."""
    m = np.asarray(matrix, dtype=float)
    cp = math.hypot(m[0, 0], m[1, 0])
    pitch = math.atan2(-m[2, 0], cp)
    if cp > 1e-9:
        roll = math.atan2(m[2, 1], m[2, 2])
        yaw = math.atan2(m[1, 0], m[0, 0])
    else:  # gimbal lock
        roll = math.atan2(-m[1, 2], m[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def rpy_deg_to_matrix(rpy_deg: Iterable[float]) -> np.ndarray:
    r, p, y = (math.radians(float(v)) for v in rpy_deg)
    return rpy_to_matrix(r, p, y)


def matrix_to_quat(matrix: np.ndarray) -> np.ndarray:
    """Rotation matrix -> Hamilton quaternion ``[w, x, y, z]``."""
    m = np.asarray(matrix, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    return quat_normalize(np.array(q))


def quat_to_matrix(quat: Iterable[float]) -> np.ndarray:
    """Hamilton quaternion ``[w, x, y, z]`` -> rotation matrix."""
    w, x, y, z = quat_normalize(np.asarray(quat, dtype=float))
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def quat_normalize(quat: Iterable[float]) -> np.ndarray:
    q = np.asarray(quat, dtype=float)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid quaternion")
    return q / norm


def quat_angle(quat_a: Iterable[float], quat_b: Iterable[float]) -> float:
    """Angle in radians between two orientations (0 .. pi)."""
    a = quat_normalize(quat_a)
    b = quat_normalize(quat_b)
    dot = abs(float(np.dot(a, b)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def quat_from_mavsdk(attitude) -> np.ndarray:
    """MAVSDK ``AttitudeQuaternion`` (w, x, y, z) -> ``[w, x, y, z]``."""
    return quat_normalize(np.array([attitude.w, attitude.x, attitude.y, attitude.z]))


def ros_odom_enu_to_ned(
    position: tuple[float, float, float],
    quat_xyzw: tuple[float, float, float, float],
) -> tuple[np.ndarray, np.ndarray]:
    """ROS ENU/FLU odometry -> PX4 NED/FRD position and rotation."""
    p_enu = np.asarray(position, dtype=float)
    p_ned = NED_FROM_ENU @ p_enu
    x, y, z, w = quat_xyzw
    r_enu_flu = quat_to_matrix([w, x, y, z])
    r_ned_frd = NED_FROM_ENU @ r_enu_flu @ FRD_FROM_FLU
    return p_ned, r_ned_frd


def ned_frd_to_ros_odom(
    position_ned: np.ndarray, quat_ned_frd: Iterable[float]
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """PX4 NED/FRD -> ROS ENU/FLU (for the diagnostic topic)."""
    p_enu = ENU_FROM_NED @ np.asarray(position_ned, dtype=float)
    r_enu_flu = ENU_FROM_NED @ quat_to_matrix(quat_ned_frd) @ FLU_FROM_FRD
    w, x, y, z = matrix_to_quat(r_enu_flu)
    return (float(p_enu[0]), float(p_enu[1]), float(p_enu[2])), (float(x), float(y), float(z), float(w))


@dataclass
class VisionSample:
    """One VIO sample expressed in the VIO body/world convention."""

    position: np.ndarray  # IMU position in VIO world (m)
    quaternion: np.ndarray  # [w, x, y, z], IMU body -> VIO world
    velocity: np.ndarray  # IMU velocity in VIO world (m/s)


class VisionAligner:
    """Map a VIO world/body into PX4 local NED/FRD using one paired sample."""

    def __init__(self, mount_rpy_deg: Iterable[float]) -> None:
        self.mount_rpy_deg = tuple(float(v) for v in mount_rpy_deg)
        # C: rotation from the VIO/IMU body frame to the airframe body FRD.
        self.mount = rpy_deg_to_matrix(self.mount_rpy_deg)
        self.ned_from_vio: np.ndarray | None = None
        self.position_offset: np.ndarray | None = None
        self.samples = 0

    @property
    def aligned(self) -> bool:
        return self.ned_from_vio is not None

    def align(
        self,
        px4_position_ned: np.ndarray,
        px4_quat_ned_frd: Iterable[float],
        vio_position: np.ndarray,
        vio_quat_imu_world: Iterable[float],
    ) -> float:
        """Compute the constant VIO->NED transform.

        Returns the residual attitude error (radians) of the input pair; it is
        zero by construction and is only useful for logging/validation.
        """
        r_ned_frd = quat_to_matrix(px4_quat_ned_frd)
        r_vio_imu = quat_to_matrix(vio_quat_imu_world)
        self.ned_from_vio = r_ned_frd @ self.mount @ r_vio_imu.T
        self.position_offset = np.asarray(px4_position_ned, dtype=float) - self.ned_from_vio @ np.asarray(
            vio_position, dtype=float
        )
        self.samples = 0
        return self.attitude_residual(px4_quat_ned_frd, vio_quat_imu_world)

    def map(self, sample: VisionSample) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """VIO sample -> (position NED, quaternion NED/FRD, velocity body FRD)."""
        if self.ned_from_vio is None or self.position_offset is None:
            raise RuntimeError("VisionAligner used before align()")
        a = self.ned_from_vio
        p_ned = a @ sample.position + self.position_offset
        r_ned_frd = a @ quat_to_matrix(sample.quaternion) @ self.mount.T
        v_ned = a @ sample.velocity
        v_body_frd = r_ned_frd.T @ v_ned
        self.samples += 1
        return p_ned, matrix_to_quat(r_ned_frd), v_body_frd

    def attitude_residual(
        self, px4_quat_ned_frd: Iterable[float], vio_quat_imu_world: Iterable[float]
    ) -> float:
        """Angle between PX4's attitude and the mapped VIO attitude."""
        if self.ned_from_vio is None:
            return float("nan")
        r_est = self.ned_from_vio @ quat_to_matrix(vio_quat_imu_world) @ self.mount.T
        return quat_angle(matrix_to_quat(r_est), px4_quat_ned_frd)


def mount_candidates(step_deg: float = 90.0) -> list[tuple[float, float, float]]:
    """Axis-aligned mounting candidates (roll, pitch, yaw) in degrees."""
    values = [0.0, 90.0, 180.0, 270.0]
    if step_deg not in (90.0,):
        values = [float(v) for v in np.arange(0.0, 360.0, step_deg)]
    return [(r, p, y) for r in values for p in values for y in values]
