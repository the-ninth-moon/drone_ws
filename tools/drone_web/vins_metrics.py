"""Pure helpers for the VINS diagnostics panel (no ROS imports).

Kept separate from ``vins_monitor`` so the inference rules can be unit tested
without a ROS environment.
"""

from __future__ import annotations

import math

# sensor_msgs/NavSatStatus: this node publishes FIX (0) for MAVSDK fix_type >= 2
# and NO_FIX (-1) otherwise, so anything >= 0 is a usable GPS solution.
GPS_FIX_THRESHOLD = 0
# A forwarded external-vision sample older than this is treated as "not there".
EV_FRESH_S = 1.0
# Position agreement between the forwarded VINS pose and the EKF pose that we
# are willing to call "fused".
AGREE_M = 1.0


def normalize_quat(quat: tuple[float, float, float, float]):
    """Return a unit ``(x, y, z, w)`` quaternion, or None when degenerate."""
    x, y, z, w = quat
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return None
    return (x / norm, y / norm, z / norm, w / norm)


def quat_angle_deg(a: tuple[float, float, float, float], b: tuple[float, float, float, float]):
    """Angle in degrees between two ``(x, y, z, w)`` orientations."""
    qa, qb = normalize_quat(a), normalize_quat(b)
    if qa is None or qb is None:
        return None
    dot = abs(sum(x * y for x, y in zip(qa, qb)))
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


def distance(a, b) -> float:
    """Euclidean distance between two 3-vectors."""
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def horizontal_distance(a, b) -> float:
    """Distance in the horizontal plane only (x, y)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def rate_hz(timestamps, now: float, window_s: float = 2.0):
    """Message rate over the most recent *window_s* seconds, or None."""
    recent = [t for t in timestamps if now - t <= window_s]
    if len(recent) < 2:
        return None
    span = recent[-1] - recent[0]
    return (len(recent) - 1) / span if span > 0 else None


def fusion_verdict(*, ev_age_s, gps_fix, delta_h_m, agree_m: float = AGREE_M):
    """Infer which aiding sources the EKF is actually using.

    MAVSDK does not expose PX4's ``estimator_status_flags``, so this is an
    inference: is the forwarded external vision fresh, does GPS have a fix, and
    does the EKF pose track the forwarded VINS pose.  Only the *horizontal*
    agreement is used: the EKF height datum can deliberately differ from the
    VINS origin (e.g. barometric ``EKF2_HGT_REF``), so a constant vertical
    offset is not evidence that external vision is being ignored.

    Returns ``(level, text)`` where level is one of
    ``fused``/``mismatch``/``ev_only``/``gps_only``/``none``.
    """
    ev = ev_age_s is not None and ev_age_s <= EV_FRESH_S
    gps = gps_fix is not None and gps_fix >= GPS_FIX_THRESHOLD
    if ev and gps:
        if delta_h_m is None:
            return "fused", "GPS + VINS 都有数据（偏差待测）"
        if delta_h_m <= agree_m:
            return "fused", "GPS + VINS 融合（EKF 与 VINS 水平一致）"
        return "mismatch", "GPS + VINS 都有数据，但水平偏差 %.2f m" % delta_h_m
    if ev:
        return "ev_only", "仅 VINS（外部视觉）提供定位"
    if gps:
        return "gps_only", "仅 GPS（VINS 未转发给 PX4）"
    return "none", "无水平定位源"