#!/usr/bin/env python3
"""A/B check: does a direct re-target behave like clear-then-goal?

Both sequences finish with the same relative goal (6 m perpendicular to where
the aircraft currently is), so the only difference is whether the previous goal
was cleared first.  For each case it reports the direction of the motion in the
first seconds against the bearing to the new goal (0 deg = straight at it).

Usage:  ROS_DOMAIN_ID=42 python3 tools/yopo_retarget_check.py [--case a|b|both]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Recorder(Node):
    def __init__(self) -> None:
        super().__init__("retarget_check")
        self.samples: list[tuple[float, float, float]] = []
        self.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_odom, 20)
        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.samples.append((time.monotonic(), p.x, p.y))

    def clear(self) -> None:
        self.samples.clear()

    def send_goal(self, x: float, y: float) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = 2.0
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)


def pump(node: Node, seconds: float) -> None:
    """Sleep while keeping ROS subscriptions alive."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def post(path: str) -> dict:
    request = urllib.request.Request(f"http://127.0.0.1:8000{path}", method="POST")
    with urllib.request.urlopen(request, timeout=5) as response:
        return json.loads(response.read().decode())


def run_case(node: Recorder, label: str, clear_first: bool, pre_goal: float = 6.0) -> None:
    if not node.samples:
        print(f"[{label}] no odometry", file=sys.stderr)
        return
    _, x0, y0 = node.samples[-1]
    # A first goal, so a "previous trajectory" exists when the next one arrives.
    node.send_goal(x0 + pre_goal, y0)
    pump(node, 8.0)

    if clear_first:
        post("/api/yopo/clear-goal")
        pump(node, 2.5)

    _, x, y = node.samples[-1]
    gx, gy = x, y + pre_goal             # perpendicular to the first leg
    node.clear()
    sent = time.monotonic()
    node.send_goal(gx, gy)
    pump(node, 10.0)

    samples = node.samples
    if len(samples) < 10:
        print(f"[{label}] not enough samples")
        return
    moved = math.hypot(samples[-1][1] - x, samples[-1][2] - y)
    early = [s for s in samples if s[0] - sent <= 3.0]
    if len(early) >= 2:
        dt = early[-1][0] - early[0][0]
        vx = (early[-1][1] - early[0][1]) / dt if dt > 0 else 0.0
        vy = (early[-1][2] - early[0][2]) / dt if dt > 0 else 0.0
    else:
        vx = vy = 0.0
    bearing = math.degrees(math.atan2(gy - y, gx - x))
    speed = math.hypot(vx, vy)
    if speed > 0.02:
        off = (math.degrees(math.atan2(vy, vx)) - bearing + 180) % 360 - 180
        off_text = f"{off:6.1f}°"
    else:
        off_text = "     -"
    print(
        f"[{label}] 目标方位 {bearing:6.1f}°  前 3 s 速度 {speed:4.2f} m/s  "
        f"方向偏差 {off_text}  10 s 位移 {moved:4.2f} m",
        flush=True,
    )
    post("/api/yopo/clear-goal")   # leave the vehicle idle between cases
    pump(node, 2.0)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=("a", "b", "both"), default="both")
    args = parser.parse_args()

    rclpy.init()
    node = Recorder()
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not node.samples:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.samples:
            print("no /drone/telemetry/odometry: is the flight node running?", file=sys.stderr)
            return 1
        if args.case in ("a", "both"):
            run_case(node, "直接点新目标", clear_first=False)
        if args.case in ("b", "both"):
            run_case(node, "清除后再点  ", clear_first=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())