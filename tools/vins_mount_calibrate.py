#!/usr/bin/env python3
"""Find the VIO-body -> airframe-FRD mounting rotation.

VINS publishes the D435i IMU pose in its own world frame.  To feed PX4 we need
the constant rotation ``C`` between the VIO body (IMU) frame and the airframe
body frame (FRD).  A wrong ``C`` is invisible while stationary, because the
VIO->NED alignment absorbs it; it only shows up when the vehicle rotates.

Procedure (props OFF, vehicle disarmed, PX4 connected, VINS running):

    ros2 run drone_px4_node ...            # or the drone-hardware service
    tools/vins_mount_calibrate.py          # start this first
    # then pick the drone up and rotate it by hand:
    #   yaw +/-90 deg, roll +/-60 deg, pitch +/-45 deg, slowly, for ~20 s

The script records synchronized VINS/PX4 attitude pairs, tries every mounting
candidate and prints the one with the lowest RMS attitude residual.  Put the
result in ``hardware.yaml`` as ``vision_mount_rpy_deg``.

This tool is read-only: it does not send anything to PX4.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "drone_px4_node"))

from drone_px4_node.vision_transform import (  # noqa: E402
    matrix_to_rpy,
    quat_normalize,
    quat_to_matrix,
    ros_odom_enu_to_ned,
    rpy_deg_to_matrix,
)


class Collector(Node):
    def __init__(self, vio_topic: str, px4_topic: str, max_pair_dt: float) -> None:
        super().__init__("vins_mount_calibrate")
        self.max_pair_dt = max_pair_dt
        self.vio = None
        self.px4 = None
        self.pairs: list[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
        self.create_subscription(Odometry, vio_topic, self._on_vio, 20)
        self.create_subscription(Odometry, px4_topic, self._on_px4, 20)

    def _on_vio(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self.vio = (
            time.monotonic(),
            np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]),
            quat_normalize([q.w, q.x, q.y, q.z]),
        )
        # Pair on arrival time, not header time: VINS stamps are camera time and
        # are ~40 ms behind the PX4 attitude published by drone_px4_node.
        if self.px4 is not None and abs(self.vio[0] - self.px4[0]) <= self.max_pair_dt:
            self.pairs.append((self.px4[1], self.px4[2], self.vio[1], self.vio[2]))

    def _on_px4(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        position = (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z)
        p_ned, r_ned_frd = ros_odom_enu_to_ned(position, (q.x, q.y, q.z, q.w))
        self.px4 = (time.monotonic(), p_ned, r_ned_frd)


def _errors(pairs, mount: np.ndarray) -> np.ndarray:
    r_px4 = np.stack([p[1] for p in pairs])
    r_vio = np.stack([quat_to_matrix(p[3]) for p in pairs])
    a = r_px4[0] @ mount @ r_vio[0].T
    r_est = a @ r_vio @ mount.T
    trace = np.einsum("nij,nij->n", r_est, r_px4)
    cos_angle = np.clip((trace - 1.0) * 0.5, -1.0, 1.0)
    return np.arccos(cos_angle)


def _rms(pairs, mount: np.ndarray) -> float:
    errors = _errors(pairs, mount)
    return float(np.sqrt(np.mean(errors**2)))


def _evaluate(pairs, candidates):
    results = [( _rms(pairs, rpy_deg_to_matrix(rpy)), rpy_deg_to_matrix(rpy)) for rpy in candidates]
    results.sort(key=lambda item: item[0])
    return results


def _motion_deg(pairs) -> float:
    r0 = pairs[0][1]
    worst = 0.0
    for _, r, _, _ in pairs:
        trace = float(np.trace(r0.T @ r))
        worst = max(worst, math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) * 0.5)))))
    return worst


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vio-topic", default="/odometry")
    parser.add_argument("--px4-topic", default="/drone/telemetry/odometry")
    parser.add_argument("--duration", type=float, default=25.0, help="recording time (s)")
    parser.add_argument("--pair-dt", type=float, default=0.12, help="max VINS/PX4 arrival gap (s)")
    parser.add_argument("--refine-deg", type=float, default=8.0, help="finite-difference step around the best candidate")
    parser.add_argument("--refine-range", type=float, default=30.0, help="search +/- this many degrees around the best candidate")
    parser.add_argument("--max-position", type=float, default=5.0, help="warn if the VIO position moves more than this (m)")
    parser.add_argument("--max-jump", type=float, default=2.0, help="warn if the VIO jumps more than this between samples (m)")
    args = parser.parse_args()

    rclpy.init()
    node = Collector(args.vio_topic, args.px4_topic, args.pair_dt)
    print(f"recording {args.duration:.0f}s from {args.vio_topic} + {args.px4_topic}")
    print("rotate the drone by hand: yaw +/-90, roll +/-60, pitch +/-45 (props OFF!)")
    try:
        end = node.get_clock().now().nanoseconds * 1e-9 + args.duration
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.get_clock().now().nanoseconds * 1e-9 >= end:
                break
    finally:
        pairs = list(node.pairs)
        node.destroy_node()
        rclpy.shutdown()

    if len(pairs) < 30:
        print(f"ERROR: only {len(pairs)} synchronized pairs. Is VINS initialised (/odometry publishing)?")
        return 2
    motion = _motion_deg(pairs)
    print(f"collected {len(pairs)} pairs, observed motion {motion:.1f} deg")
    if motion < 15.0:
        print("ERROR: not enough rotation. Re-run and rotate the drone by hand (props OFF).")
        return 2

    # A diverged VINS (common after fast hand rotations in a low-texture scene)
    # makes both the attitude and the result meaningless.  Check position first.
    vio_positions = np.stack([p[2] for p in pairs])
    displacement = np.linalg.norm(vio_positions - vio_positions[0], axis=1)
    max_displacement = float(displacement.max())
    jumps = np.linalg.norm(np.diff(vio_positions, axis=0), axis=1)
    max_jump = float(jumps.max()) if jumps.size else 0.0
    print(f"VIO position: max displacement {max_displacement:.2f} m, max sample jump {max_jump:.2f} m")
    diverged = max_displacement > args.max_position or max_jump > args.max_jump
    if diverged:
        print(
            "WARNING: VINS position diverged during the recording "
            f"(limits: displacement {args.max_position:.1f} m, jump {args.max_jump:.1f} m)."
        )

    # Stage 1: axis-aligned candidates.
    axis = [(r, p, y) for r in (0.0, 90.0, 180.0, 270.0) for p in (0.0, 90.0, 180.0, 270.0) for y in (0.0, 90.0, 180.0, 270.0)]
    best = _evaluate(pairs, axis)[:5]

    # Stage 2: local search *around the best rotation matrix* (not in Euler
    # space, which is singular/ambiguous).  A body-frame RPY perturbation
    # covers every nearby rotation and always includes zero.
    seed_matrix = best[0][1]
    span = np.arange(-args.refine_range, args.refine_range + 1e-9, args.refine_deg)
    local = [seed_matrix @ rpy_deg_to_matrix((r, p, y)) for r in span for p in span for y in span]
    refined = sorted(((_rms(pairs, m), m) for m in local), key=lambda item: item[0])[:5]
    all_results = sorted(best + refined, key=lambda item: item[0])

    # Canonicalise to the Euler representation with the smallest pitch (the
    # same rotation has two solutions; e.g. [90,0,90] == [270,180,270]).
    def canonical(matrix: np.ndarray):
        roll, pitch, yaw = matrix_to_rpy(matrix)
        candidates = [(roll, pitch, yaw), (roll + math.pi, math.pi - pitch, yaw + math.pi)]
        r, p, y = min(candidates, key=lambda item: abs(item[1]))
        return (math.degrees(r), math.degrees(p), math.degrees(y))

    unique = []
    seen = set()
    for rms, matrix in all_results:
        rpy = canonical(matrix)
        key = tuple(round(v, 1) for v in rpy)
        if key in seen:
            continue
        seen.add(key)
        unique.append((rms, rpy))
        if len(unique) >= 5:
            break

    print("\nbest mounting candidates (rms attitude residual over the recording):")
    for rms, rpy in unique:
        print(
            "  rpy=(%7.1f, %7.1f, %7.1f) deg   rms=%6.2f deg"
            % (rpy[0], rpy[1], rpy[2], math.degrees(rms))
        )
    rms, rpy = unique[0]
    print("\nPut this in src/drone_bringup/config/hardware.yaml:")
    print("    vision_mount_rpy_deg: [%.1f, %.1f, %.1f]" % (rpy[0], rpy[1], rpy[2]))
    if math.degrees(rms) > 5.0:
        print("WARNING: residual is large; check that the PX4 and VINS timestamps are aligned and the IMU is the same one.")
    if diverged:
        print(
            "\nRESULT UNRELIABLE: VINS position diverged. Restart it "
            "(`drone-manager restart vins_hardware`), keep the camera facing a textured scene, "
            "rotate slowly (~30 deg/s), and re-run this tool."
        )
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
