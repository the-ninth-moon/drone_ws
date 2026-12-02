"""Pure ENU attitude helper shared by the V1 telemetry reporter.

The V1 wire contract reports ``heading_deg`` clockwise from north, while ROS
publishes orientation in ENU (yaw counter-clockwise from east), so the mapping
is ``heading = (90 - yaw) mod 360``.  Keeping this conversion free of ROS and
MAVSDK types makes it testable without a running flight controller.
"""

from __future__ import annotations

import math


def heading_from_quaternion(w: float, x: float, y: float, z: float) -> float | None:
    """Return the compass heading in ``0..360`` for an ENU quaternion.

    Returns ``None`` when the quaternion is not a usable rotation, so the caller
    reports ``heading_deg: null`` instead of inventing a direction.
    """
    values = (w, x, y, z)
    if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in values):
        return None
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-6:
        return None
    w, x, y, z = (value / norm for value in values)
    yaw_enu = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    heading = (90.0 - math.degrees(yaw_enu)) % 360.0
    # ``%`` can round a tiny negative angle up to exactly 360.0; 360 and 0 are
    # the same direction, and 0 keeps the value inside [0, 360).
    return 0.0 if heading >= 360.0 - 1e-9 else heading
