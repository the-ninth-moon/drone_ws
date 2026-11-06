#!/usr/bin/env python3
"""Bench harness for tuning YOPO flight in PX4 SITL (usable on hardware too).

It drives one flight case end to end — arm, take off, hand over with a goal,
record, land — and prints the metrics that matter when tuning speed:

``stutter``      how often the actual speed dips and recovers while YOPO is
                 pushing forward.  This is the "一卡一卡" symptom: the setpoint
                 is fine but the vehicle stops accelerating for a moment.
``track err``    horizontal distance between YOPO's reference position and the
                 vehicle (large = the bridge gain cannot keep up, small = good).
``ref/act speed`` reference velocity vs achieved velocity (lag).
``cmd max``      largest commanded body speed; must stay at or below the cap.

Example (SITL, domain 42)::

    cd ~/drone_ws && ./tools/yopo_tune.sh --alt 2 --goal 0,9 --relative --duration 30

Run it through ``tools/yopo_tune.sh``: ``quadrotor_msgs`` lives in the YOPO
Controller workspace, so a bare ``source install/setup.bash`` is not enough.

The goal is sent through ``/move_base_simple/goal`` exactly like the web page
does, so the bridge's goal gate and automatic Offboard hand-over are exercised
too.  There is no takeoff/offboard trick here: if YOPO needs an extra hint,
the harness will show it as "never left the ground".
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import threading
import time
from dataclasses import dataclass, field

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

try:
    from quadrotor_msgs.msg import PositionCommand
except ImportError as exc:  # pragma: no cover - environment problem, not logic
    raise SystemExit(
        "quadrotor_msgs is missing: it comes from the YOPO workspace, not from "
        "drone_ws/install.\n"
        "  source /opt/ros/humble/setup.bash\n"
        "  source ~/YOPO/Controller/install/setup.bash\n"
        "  source ~/drone_ws/install/setup.bash\n"
        "or just use ./tools/yopo_tune.sh (same arguments).\n"
        f"({exc})"
    )

try:
    from drone_interfaces.msg import VehicleState
    from drone_interfaces.srv import Takeoff
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "drone_interfaces is missing: source ~/drone_ws/install/setup.bash "
        f"first (or use ./tools/yopo_tune.sh). ({exc})"
    )


@dataclass
class Sample:
    t: float
    px: float
    py: float
    pz: float
    vx: float
    vy: float
    vz: float
    yaw_deg: float
    cmd_x: float
    cmd_y: float
    cmd_z: float
    cmd_yaw: float
    ref_x: float
    ref_y: float
    ref_z: float
    ref_vx: float
    ref_vy: float
    mode: str
    offboard: bool
    following: bool


@dataclass
class Trace:
    samples: list[Sample] = field(default_factory=list)
    goal: tuple[float, float] = (0.0, 0.0)
    goal_t: float = 0.0
    notes: list[str] = field(default_factory=list)


class TuneNode(Node):
    def __init__(self) -> None:
        super().__init__("yopo_tune")
        self.lock = threading.Lock()
        self.trace = Trace()
        self._state = VehicleState()
        self._state_at = 0.0
        self._odom = None
        self._goal_pos = (0.0, 0.0)
        self._have_goal = False
        self._cmd = (0.0, 0.0, 0.0, 0.0)
        self._ref = None
        self._ref_at = 0.0
        self._following = False
        self._t0 = time.monotonic()

        self.create_subscription(VehicleState, "/drone/state", self._on_state, 10)
        self.create_subscription(Odometry, "/drone/telemetry/odometry", self._on_odom, 10)
        self.create_subscription(TwistStamped, "/drone/cmd_vel", self._on_cmd, 10)
        self.create_subscription(PositionCommand, "/so3_control/pos_cmd", self._on_ref, 10)
        self.create_subscription(Bool, "/yopo_px4_bridge/following", self._on_following, 10)

        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        self._arm_cli = self.create_client(SetBool, "/drone/control/arm")
        self._takeoff_cli = self.create_client(Takeoff, "/drone/control/takeoff")
        self._offboard_cli = self.create_client(SetBool, "/drone/control/offboard")
        self._land_cli = self.create_client(Trigger, "/drone/control/land")
        self._clear_cli = self.create_client(Trigger, "/yopo_px4_bridge/clear_goal")
        self.create_timer(0.05, self._sample)

    # ------------------------------------------------------------- callbacks
    def _on_state(self, msg: VehicleState) -> None:
        self._state = msg
        self._state_at = time.monotonic()

    def _on_odom(self, msg: Odometry) -> None:
        with self.lock:
            self._odom = msg

    def _on_cmd(self, msg: TwistStamped) -> None:
        self._cmd = (
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z,
            msg.twist.angular.z,
        )

    def _on_ref(self, msg: PositionCommand) -> None:
        self._ref = (
            msg.position.x,
            msg.position.y,
            msg.position.z,
            msg.velocity.x,
            msg.velocity.y,
            msg.velocity.z,
        )
        self._ref_at = time.monotonic()

    def _on_following(self, msg: Bool) -> None:
        self._following = bool(msg.data)

    def _sample(self) -> None:
        with self.lock:
            odom = self._odom
        if odom is None:
            return
        p = odom.pose.pose.position
        v = odom.twist.twist.linear
        q = odom.pose.pose.orientation
        yaw = math.degrees(
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        )
        ref = self._ref if (time.monotonic() - self._ref_at) < 0.5 else None
        now = time.monotonic() - self._t0
        self.trace.samples.append(
            Sample(
                t=now,
                px=p.x, py=p.y, pz=p.z,
                vx=v.x, vy=v.y, vz=v.z,
                yaw_deg=yaw,
                cmd_x=self._cmd[0], cmd_y=self._cmd[1], cmd_z=self._cmd[2],
                cmd_yaw=self._cmd[3],
                ref_x=ref[0] if ref else float("nan"),
                ref_y=ref[1] if ref else float("nan"),
                ref_z=ref[2] if ref else float("nan"),
                ref_vx=ref[3] if ref else float("nan"),
                ref_vy=ref[4] if ref else float("nan"),
                mode=str(self._state.flight_mode),
                offboard=bool(self._state.offboard),
                following=self._following,
            )
        )

    # -------------------------------------------------------------- services
    def state(self) -> VehicleState:
        return self._state

    def state_age(self) -> float:
        return time.monotonic() - self._state_at

    def call(self, client, request, timeout: float = 10.0):
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=timeout):
                return None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                try:
                    return future.result()
                except Exception as exc:  # noqa: BLE001
                    print(f"  ! service error: {exc}", flush=True)
                    return None
            time.sleep(0.05)
        print("  ! service timeout", flush=True)
        return None

    def wait_for(self, predicate, label: str, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.2)
        print(f"  ! timeout waiting for {label}", flush=True)
        return False

    def send_goal(self, x: float, y: float, z: float = 2.0) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        with self.lock:
            self._goal_pos = (x, y)
            self._have_goal = True
            self.trace.goal = (x, y)
            self.trace.goal_t = time.monotonic() - self._t0

    def clear_goal(self) -> str:
        response = self.call(self._clear_cli, Trigger.Request())
        with self.lock:
            self._have_goal = False
        return "" if response is None else str(response.message)


# ------------------------------------------------------------------ analysis
def _horiz_speed(s: Sample) -> float:
    return math.hypot(s.vx, s.vy)


def analyse(trace: Trace) -> dict:
    samples = trace.samples
    if not samples:
        return {"error": "no telemetry recorded"}
    out: dict = {}
    gx, gy = trace.goal
    flight = [s for s in samples if s.t >= trace.goal_t]
    if not flight:
        flight = samples

    speeds = [_horiz_speed(s) for s in flight]
    cmd_speeds = [math.hypot(s.cmd_x, s.cmd_y) for s in flight]
    out["samples"] = len(samples)
    out["duration_s"] = round(samples[-1].t - flight[0].t, 2)
    out["speed_mean"] = round(sum(speeds) / len(speeds), 3)
    out["speed_max"] = round(max(speeds), 3)
    out["cmd_max"] = round(max(cmd_speeds), 3)
    out["offboard_frac"] = round(sum(1 for s in flight if s.offboard) / len(flight), 2)
    out["following_frac"] = round(sum(1 for s in flight if s.following) / len(flight), 2)

    # tracking error against YOPO's reference (only where a reference exists)
    errs = [
        math.hypot(s.ref_x - s.px, s.ref_y - s.py)
        for s in flight
        if not math.isnan(s.ref_x)
    ]
    refs = [
        math.hypot(s.ref_vx, s.ref_vy)
        for s in flight
        if not math.isnan(s.ref_vx)
    ]
    if errs:
        out["track_rms"] = round(math.sqrt(sum(e * e for e in errs) / len(errs)), 3)
        out["track_max"] = round(max(errs), 3)
    if refs:
        out["ref_speed_mean"] = round(sum(refs) / len(refs), 3)

    # Stutter: a speed wobble is a local minimum that drops at least 0.12 m/s
    # below the running peak and recovers within 1.5 s.  Counting those per
    # second gives a compact "how jerky did it look" number.
    peaks: list[int] = []
    i = 0
    n = len(speeds)
    last_trough = -10.0
    while i < n:
        if speeds[i] >= 0.3:
            break
        i += 1
    while i < n - 1:
        window_end = min(i + 1 + int(1.5 / 0.05), n)
        if speeds[i] < max(speeds[max(0, i - int(1.0 / 0.05)):window_end]) - 0.12:
            if flight[i].t - last_trough > 0.4:
                peaks.append(i)
                last_trough = flight[i].t
        i += 1
    cruise = [s for s in flight if _horiz_speed(s) > 0.2]
    cruise_time = (cruise[-1].t - cruise[0].t) if len(cruise) > 2 else 0.0
    out["troughs"] = len(peaks)
    out["stutter_per_s"] = (
        round(len(peaks) / cruise_time, 2) if cruise_time > 1.0 else 0.0
    )

    # Goal approach: first time inside 1 m / 0.5 m, final distance, overshoot.
    def first_within(radius: float) -> float | None:
        for s in flight:
            if math.hypot(s.px - gx, s.py - gy) <= radius:
                return round(s.t - trace.goal_t, 2)
        return None

    final = flight[-1]
    out["goal_dist_final"] = round(math.hypot(final.px - gx, final.py - gy), 2)
    out["t_1m"] = first_within(1.0)
    out["t_05m"] = first_within(0.5)
    path = sum(
        math.hypot(flight[i + 1].px - flight[i].px, flight[i + 1].py - flight[i].py)
        for i in range(len(flight) - 1)
    )
    straight = math.hypot(final.px - flight[0].px, final.py - flight[0].py)
    out["path_len"] = round(path, 2)
    out["path_ratio"] = round(path / straight, 2) if straight > 0.5 else None
    out["alt_drift"] = round(max(s.pz for s in flight) - min(s.pz for s in flight), 2)

    # Acceleration / jerk proxies from the achieved velocity.
    acc = []
    for a, b in zip(flight, flight[1:]):
        dt = b.t - a.t
        if dt <= 0:
            continue
        acc.append(
            math.hypot(b.vx - a.vx, b.vy - a.vy) / dt
        )
    if acc:
        out["acc_mean"] = round(sum(acc) / len(acc), 2)
        out["acc_max"] = round(max(acc), 2)
        out["acc_flips"] = sum(
            1 for a, b in zip(acc, acc[1:]) if (a > 0.25) != (b > 0.25)
        )
    return out


def write_csv(trace: Trace, path: str) -> None:
    fields = [f for f in Sample.__dataclass_fields__]
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["goal_x", "goal_y", "goal_t"] + fields)
        for s in trace.samples:
            writer.writerow(
                [trace.goal[0], trace.goal[1], f"{trace.goal_t:.3f}"]
                + [f"{getattr(s, f)}" for f in fields]
            )


# ---------------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--alt", type=float, default=2.0, help="takeoff altitude (m)")
    parser.add_argument(
        "--goal",
        default="8,0",
        help="goal as x,y in the local ENU frame (m); with --relative it is an offset",
    )
    parser.add_argument(
        "--relative",
        action="store_true",
        help="treat --goal as a delta from the current position.  YOPO declares "
        "arrival inside 5 m, so repeats of a fixed goal are silently ignored "
        "once the aircraft landed near it; relative goals also keep the "
        "geometry identical between runs.",
    )
    parser.add_argument("--duration", type=float, default=25.0, help="record seconds")
    parser.add_argument("--warmup", type=float, default=5.0, help="hover before goal")
    parser.add_argument("--csv", default="", help="write the raw trace here")
    parser.add_argument(
        "--no-takeoff", action="store_true", help="assume already airborne+offboard"
    )
    parser.add_argument(
        "--no-land", action="store_true", help="leave the vehicle flying afterwards"
    )
    parser.add_argument(
        "--clear-after",
        type=float,
        default=0.0,
        help="clear the goal N seconds after it was sent (0 = never)",
    )
    args, ros_args = parser.parse_known_args(argv)

    try:
        gx, gy = (float(v) for v in args.goal.split(","))
    except ValueError:
        print("--goal must be 'x,y'", file=sys.stderr)
        return 2

    rclpy.init(args=ros_args)
    node = TuneNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    rc = 0
    try:
        if not node.wait_for(lambda: node.state().connected, "PX4 connection", 20.0):
            print("PX4 is not connected; nothing to fly", file=sys.stderr)
            rc = 1
            return rc

        if not args.no_takeoff:
            if not node.wait_for(lambda: node.state().armable, "armable", 40.0):
                print("vehicle never became armable", file=sys.stderr)
                rc = 1
                return rc
            request = SetBool.Request()
            request.data = True
            if node.call(node._arm_cli, request) is None:
                print("arm call failed", file=sys.stderr)
                rc = 1
                return rc
            takeoff = Takeoff.Request()
            takeoff.altitude_m = float(args.alt)
            if node.call(node._takeoff_cli, takeoff, timeout=15.0) is None:
                print("takeoff call failed", file=sys.stderr)
                rc = 1
                return rc
            climb = max(0.5, args.alt * 0.7)
            if not node.wait_for(
                lambda: node.state().in_air
                and node.state().relative_altitude_m >= climb,
                f"climb to {climb:.1f} m",
                45.0,
            ):
                print("vehicle did not climb; aborting", file=sys.stderr)
                rc = 1
                return rc
            print(f"airborne at {node.state().relative_altitude_m:.1f} m", flush=True)

        print(f"hovering {args.warmup:.0f} s before the goal ...", flush=True)
        time.sleep(max(0.0, args.warmup))

        if args.relative:
            with node.lock:
                odom = node._odom
            if odom is None:
                print("--relative needs odometry; none received yet", file=sys.stderr)
                rc = 1
                return rc
            gx += odom.pose.pose.position.x
            gy += odom.pose.pose.position.y
        print(f"goal ({gx:.1f}, {gy:.1f}) m", flush=True)
        node.send_goal(gx, gy, args.alt)

        started = time.monotonic()
        cleared = False
        while time.monotonic() - started < args.duration:
            if args.clear_after > 0 and not cleared:
                if time.monotonic() - started >= args.clear_after:
                    print(f"clearing goal: {node.clear_goal()}", flush=True)
                    cleared = True
            time.sleep(0.2)
        if args.clear_after > 0 and not cleared:
            print(f"clearing goal: {node.clear_goal()}", flush=True)

        metrics = analyse(node.trace)
        print("\n=== metrics ===")
        for key, value in metrics.items():
            print(f"  {key:<16} {value}")
        if args.csv:
            write_csv(node.trace, args.csv)
            print(f"  trace written to {args.csv}")

        if not args.no_land and not args.no_takeoff:
            print("landing ...", flush=True)
            # Order matters: stop YOPO first, then leave Offboard, then land.
            # A bridge that still has an active goal would re-engage Offboard
            # and cancel the descent.
            node.clear_goal()
            request = SetBool.Request()
            request.data = False
            node.call(node._offboard_cli, request, timeout=10.0)
            node.call(node._land_cli, Trigger.Request(), timeout=20.0)
            if node.wait_for(lambda: not node.state().in_air, "landing", 60.0):
                request = SetBool.Request()
                request.data = False
                node.call(node._arm_cli, request)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())