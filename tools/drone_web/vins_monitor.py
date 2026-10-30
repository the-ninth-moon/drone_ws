"""Live VINS-Fusion diagnostics for the legacy control page.

Derived from topics that exist in this VINS-Fusion build:

  ``/odometry``                  estimator output (IMU body in the VINS world)
  ``/point_cloud``               feature points used by the estimator
  ``/feature_tracker/feature``   features tracked by the frontend
  ``/drone/telemetry/vision``    what ``drone_px4_node`` forwards to PX4 (ROS ENU)
  ``/drone/telemetry/odometry``  PX4 EKF estimate (ROS ENU)
  ``/drone/telemetry/gps/fix``   GPS fix

VINS does not publish a quality number, so the panel infers it from the feature
count, the estimator rate, and how closely the forwarded pose agrees with the
pose the EKF is actually using.
"""

from __future__ import annotations

import threading
import time
from collections import deque

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud

from .vins_metrics import (
    distance,
    fusion_verdict,
    horizontal_distance,
    quat_angle_deg,
    rate_hz,
)

RATE_WINDOW_S = 2.0
FRESH_S = 1.0


def _position(msg: Odometry) -> list[float]:
    p = msg.pose.pose.position
    return [p.x, p.y, p.z]


def _orientation(msg: Odometry) -> tuple[float, float, float, float]:
    q = msg.pose.pose.orientation
    return (q.x, q.y, q.z, q.w)


def _age_ms(age: float | None) -> int | None:
    return None if age is None else int(age * 1000.0)


class VinsMonitor:
    """Collect VINS/EKF signals and expose one thread-safe snapshot."""

    def __init__(self, node) -> None:
        self._node = node
        self._lock = threading.Lock()
        self._odom_times: deque[float] = deque(maxlen=240)
        self._vision_times: deque[float] = deque(maxlen=240)

        self._odom: dict | None = None
        self._odom_at: float | None = None
        self._vision: dict | None = None
        self._vision_at: float | None = None
        self._px4: dict | None = None
        self._px4_at: float | None = None
        self._features: int | None = None
        self._features_at: float | None = None
        self._points: int | None = None
        self._points_at: float | None = None
        self._gps_fix: int | None = None
        self._gps_at: float | None = None

        node.create_subscription(Odometry, "/odometry", self._on_odom, 20)
        node.create_subscription(PointCloud, "/point_cloud", self._on_points, 10)
        node.create_subscription(
            PointCloud, "/feature_tracker/feature", self._on_features, 10
        )
        node.create_subscription(Odometry, "/drone/telemetry/vision", self._on_vision, 20)
        node.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_px4, 20)
        node.create_subscription(NavSatFix, "/drone/telemetry/gps/fix", self._on_gps, 10)

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        twist = msg.twist.twist.linear
        with self._lock:
            self._odom = {
                "position": _position(msg),
                "orientation": _orientation(msg),
                "velocity": [twist.x, twist.y, twist.z],
            }
            self._odom_at = now
            self._odom_times.append(now)

    def _on_vision(self, msg: Odometry) -> None:
        now = time.monotonic()
        with self._lock:
            self._vision = {
                "position": _position(msg),
                "orientation": _orientation(msg),
            }
            self._vision_at = now
            self._vision_times.append(now)

    def _on_px4(self, msg: Odometry) -> None:
        now = time.monotonic()
        with self._lock:
            self._px4 = {
                "position": _position(msg),
                "orientation": _orientation(msg),
            }
            self._px4_at = now

    def _on_features(self, msg: PointCloud) -> None:
        now = time.monotonic()
        with self._lock:
            self._features = len(msg.points)
            self._features_at = now

    def _on_points(self, msg: PointCloud) -> None:
        now = time.monotonic()
        with self._lock:
            self._points = len(msg.points)
            self._points_at = now

    def _on_gps(self, msg: NavSatFix) -> None:
        now = time.monotonic()
        with self._lock:
            self._gps_fix = int(msg.status.status)
            self._gps_at = now

    # ------------------------------------------------------------------
    # Snapshot
    # ------------------------------------------------------------------

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            odom, odom_at = self._odom, self._odom_at
            vision, vision_at = self._vision, self._vision_at
            px4, px4_at = self._px4, self._px4_at
            features, features_at = self._features, self._features_at
            points, points_at = self._points, self._points_at
            gps_fix, gps_at = self._gps_fix, self._gps_at
            odom_times = list(self._odom_times)
            vision_times = list(self._vision_times)

        def age(at: float | None) -> float | None:
            return None if at is None else now - at

        def fresh(value: float | None) -> bool:
            return value is not None and value <= FRESH_S

        odom_age = age(odom_at)
        vision_age = age(vision_at)
        px4_age = age(px4_at)
        features_age = age(features_at)
        points_age = age(points_at)
        gps_age = age(gps_at)

        if odom_at is None and features_at is None:
            state = "off"
        elif odom_at is None:
            # Frontend is producing features but the estimator has no output
            # yet: VINS-Fusion needs motion to finish initialisation.
            state = "waiting"
        elif fresh(odom_age):
            state = "ok"
        else:
            state = "stale"

        delta_h_m = None
        delta_v_m = None
        delta_m = None
        attitude_deg = None
        if fresh(vision_age) and fresh(px4_age) and vision and px4:
            delta_h_m = horizontal_distance(vision["position"], px4["position"])
            delta_v_m = abs(vision["position"][2] - px4["position"][2])
            delta_m = distance(vision["position"], px4["position"])
            attitude_deg = quat_angle_deg(vision["orientation"], px4["orientation"])

        level, verdict = fusion_verdict(
            ev_age_s=vision_age,
            gps_fix=gps_fix if fresh(gps_age) else None,
            delta_h_m=delta_h_m,
        )

        speed = None
        if fresh(odom_age) and odom:
            velocity = odom["velocity"]
            speed = sum(v * v for v in velocity) ** 0.5

        return {
            "state": state,
            "rate_hz": rate_hz(odom_times, now, RATE_WINDOW_S),
            "age_ms": _age_ms(odom_age),
            "features": features if fresh(features_age) else None,
            "points": points if fresh(points_age) else None,
            "position": odom["position"] if fresh(odom_age) and odom else None,
            "velocity": odom["velocity"] if fresh(odom_age) and odom else None,
            "speed_m_s": speed,
            "forward_rate_hz": rate_hz(vision_times, now, RATE_WINDOW_S),
            "forward_age_ms": _age_ms(vision_age),
            "forward_position": vision["position"] if fresh(vision_age) and vision else None,
            "px4_position": px4["position"] if fresh(px4_age) and px4 else None,
            "delta_m": delta_m,
            "delta_h_m": delta_h_m,
            "delta_v_m": delta_v_m,
            "attitude_deg": attitude_deg,
            "gps_fix": gps_fix if fresh(gps_age) else None,
            "level": level,
            "verdict": verdict,
        }