"""Thin velocity-control interface for the web panel.

Published commands use ``frame_id="base_link"`` (FLU: x-forward, y-left,
z-up) which matches the contract documented in ``开发指南.md``.  The
``drone_px4_node`` applies its own limit / timeout policy, so this module
does not duplicate those limits.
"""

from __future__ import annotations

from .ros_bridge import RosBridge


class VelocityControl:
    """Publish velocity setpoints on behalf of web-button interactions."""

    def __init__(self, bridge: RosBridge) -> None:
        self._bridge = bridge

    def forward(self, speed: float) -> None:
        """Move forward (+x in FLU)."""
        self._bridge.publish_velocity(x=speed)

    def backward(self, speed: float) -> None:
        """Move backward (-x in FLU)."""
        self._bridge.publish_velocity(x=-speed)

    def left(self, speed: float) -> None:
        """Move left (+y in FLU)."""
        self._bridge.publish_velocity(y=speed)

    def right(self, speed: float) -> None:
        """Move right (-y in FLU)."""
        self._bridge.publish_velocity(y=-speed)

    def up(self, speed: float) -> None:
        """Ascend (+z in FLU)."""
        self._bridge.publish_velocity(z=speed)

    def down(self, speed: float) -> None:
        """Descend (-z in FLU)."""
        self._bridge.publish_velocity(z=-speed)

    def rotate_cw(self, yaw_rate: float) -> None:
        """Yaw clockwise (negative angular-z in FLU → negative yaw in PX4)."""
        self._bridge.publish_velocity(yaw=-yaw_rate)

    def rotate_ccw(self, yaw_rate: float) -> None:
        """Yaw counter-clockwise (positive angular-z in FLU)."""
        self._bridge.publish_velocity(yaw=yaw_rate)

    def stop(self) -> None:
        """Zero all velocity axes immediately."""
        self._bridge.stop_velocity()
