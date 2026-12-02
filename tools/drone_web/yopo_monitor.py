"""Live YOPO autonomy-stack diagnostics for the legacy control page.

Only standard message types are used, so the page keeps working even when the
YOPO overlay workspace is not sourced:

  ``/move_base_simple/goal``  goal sent by the map click (or the V1 agent)
  ``/sim/odom``               odometry relayed by yopo_px4_bridge into YOPO
  ``/depth_image``            depth relayed by yopo_px4_bridge into YOPO
  ``/drone/cmd_vel``          the bridge's output, i.e. what YOPO asks PX4 to do

Whether the policy node itself is alive is inferred from the number of
subscribers on the goal topic (the YOPO node subscribes to it).
"""

from __future__ import annotations

import threading
import time
from collections import deque

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

from .vins_metrics import rate_hz
from .yopo_metrics import stack_verdict

try:  # quadrotor_msgs comes from the YOPO Controller workspace (optional)
    from quadrotor_msgs.msg import PositionCommand
except ImportError:  # the page still works without the YOPO overlay
    PositionCommand = None

RATE_WINDOW_S = 2.0


def _age_ms(age: float | None) -> int | None:
    return None if age is None else int(age * 1000.0)


class YopoMonitor:
    """Collect YOPO/bridge signals and expose one thread-safe snapshot."""

    def __init__(self, node) -> None:
        self._node = node
        self._lock = threading.Lock()
        self._goal_times: deque[float] = deque(maxlen=120)
        self._odom_times: deque[float] = deque(maxlen=240)
        self._depth_times: deque[float] = deque(maxlen=240)
        self._cmd_times: deque[float] = deque(maxlen=240)
        self._yopo_times: deque[float] = deque(maxlen=240)
        self._yopo_at: float | None = None

        self._goal: list[float] | None = None
        self._goal_at: float | None = None
        self._goal_count = 0
        self._odom_at: float | None = None
        self._depth_at: float | None = None
        self._cmd_at: float | None = None
        self._cmd_linear = [0.0, 0.0, 0.0]
        self._cmd_yaw = 0.0

        node.create_subscription(PoseStamped, "/move_base_simple/goal", self._on_goal, 10)
        node.create_subscription(Odometry, "/sim/odom", self._on_odom, 20)
        node.create_subscription(Image, "/depth_image", self._on_depth, 5)
        node.create_subscription(TwistStamped, "/drone/cmd_vel", self._on_cmd, 20)
        if PositionCommand is not None:
            node.create_subscription(
                PositionCommand, "/so3_control/pos_cmd", self._on_pos_cmd, 20
            )

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _on_goal(self, msg: PoseStamped) -> None:
        now = time.monotonic()
        p = msg.pose.position
        with self._lock:
            self._goal = [p.x, p.y, p.z]
            self._goal_at = now
            self._goal_count += 1
            self._goal_times.append(now)

    def _on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        with self._lock:
            self._odom_at = now
            self._odom_times.append(now)

    def _on_depth(self, msg: Image) -> None:
        now = time.monotonic()
        with self._lock:
            self._depth_at = now
            self._depth_times.append(now)

    def _on_pos_cmd(self, msg) -> None:
        now = time.monotonic()
        with self._lock:
            self._yopo_at = now
            self._yopo_times.append(now)

    def _on_cmd(self, msg: TwistStamped) -> None:
        now = time.monotonic()
        linear = msg.twist.linear
        with self._lock:
            self._cmd_at = now
            self._cmd_linear = [linear.x, linear.y, linear.z]
            self._cmd_yaw = msg.twist.angular.z
            self._cmd_times.append(now)

    # ------------------------------------------------------------------
    # Snapshot
    # ------------------------------------------------------------------

    def snapshot(self, goal_subscribers: int | None = None) -> dict:
        now = time.monotonic()
        with self._lock:
            goal, goal_at = self._goal, self._goal_at
            goal_count = self._goal_count
            odom_at, depth_at, cmd_at = self._odom_at, self._depth_at, self._cmd_at
            cmd_linear, cmd_yaw = list(self._cmd_linear), self._cmd_yaw
            goal_times = list(self._goal_times)
            odom_times = list(self._odom_times)
            depth_times = list(self._depth_times)
            cmd_times = list(self._cmd_times)
            yopo_at = self._yopo_at
            yopo_times = list(self._yopo_times)

        def age(at: float | None) -> float | None:
            return None if at is None else now - at

        goal_age = age(goal_at)
        odom_age = age(odom_at)
        depth_age = age(depth_at)
        cmd_age = age(cmd_at)
        yopo_age = age(yopo_at)

        level, verdict = stack_verdict(
            yopo_trackable=PositionCommand is not None,
            yopo_age_s=yopo_age,
            goal_age_s=goal_age,
            odom_age_s=odom_age,
            depth_age_s=depth_age,
            cmd_age_s=cmd_age,
        )

        return {
            "goal_subscribers": goal_subscribers,
            "goal": goal,
            "goal_age_ms": _age_ms(goal_age),
            "goal_count": goal_count,
            "goal_rate_hz": rate_hz(goal_times, now, RATE_WINDOW_S),
            "odom_rate_hz": rate_hz(odom_times, now, RATE_WINDOW_S),
            "odom_age_ms": _age_ms(odom_age),
            "depth_rate_hz": rate_hz(depth_times, now, RATE_WINDOW_S),
            "depth_age_ms": _age_ms(depth_age),
            "yopo_rate_hz": rate_hz(yopo_times, now, RATE_WINDOW_S),
            "yopo_age_ms": _age_ms(yopo_age),
            "yopo_trackable": PositionCommand is not None,
            "cmd_rate_hz": rate_hz(cmd_times, now, RATE_WINDOW_S),
            "cmd_age_ms": _age_ms(cmd_age),
            "cmd_linear": cmd_linear if cmd_at is not None else None,
            "cmd_yaw": cmd_yaw if cmd_at is not None else None,
            "level": level,
            "verdict": verdict,
        }