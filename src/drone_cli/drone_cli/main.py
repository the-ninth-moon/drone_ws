#!/usr/bin/env python3
"""drone — PX4 drone control CLI. No manual lease management needed."""

import argparse
import sys
import rclpy
from .commands import DroneCLI


def main():
    parser = argparse.ArgumentParser(prog="drone", description="PX4 drone control CLI")
    parser.add_argument("--json", action="store_true", help="JSON output")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("status", help="Show drone status")
    telem = sub.add_parser("telemetry", help="Stream telemetry")
    telem.add_argument("sub", choices=["imu", "gps"])

    sub.add_parser("release", help="Force-release any stuck lease")
    sub.add_parser("arm", help="Arm (auto-lease)")
    sub.add_parser("disarm", help="Disarm (auto-lease)")
    sub.add_parser("rtl", help="Return to launch (auto-lease)")

    sm = sub.add_parser("set-mode", help="Set flight mode (auto-lease)")
    sm.add_argument("--mode", type=str, required=True, help="HOLD, MANUAL, EXTERNAL_CONTROL")

    to = sub.add_parser("takeoff", help="Take off (auto-lease)")
    to.add_argument("--altitude", type=float, default=3.0)
    to.add_argument("--timeout", type=int, default=30)

    vel = sub.add_parser("velocity", help="Send velocity (auto-lease, Ctrl+C to stop)")
    vel.add_argument("--vx", type=float, default=0.0)
    vel.add_argument("--vy", type=float, default=0.0)
    vel.add_argument("--vz", type=float, default=0.0)
    vel.add_argument("--yaw-rate", type=float, default=0.0)
    vel.add_argument("--frame", type=str, default="odom")
    vel.add_argument("--duration", type=float, default=2.0)

    la = sub.add_parser("land", help="Land (auto-lease)")
    la.add_argument("--timeout", type=int, default=60)

    args = parser.parse_args()
    rclpy.init(args=sys.argv[:1])
    node = DroneCLI()
    node.json_mode = args.json

    try:
        cmd = args.command
        if cmd == "status":       node.cmd_status(args)
        elif cmd == "telemetry":  node.cmd_telemetry(args)
        elif cmd == "release":    node.cmd_release(args)
        elif cmd == "arm":        node.cmd_arm(args)
        elif cmd == "disarm":     node.cmd_disarm(args)
        elif cmd == "set-mode":   node.cmd_set_mode(args)
        elif cmd == "takeoff":    node.cmd_takeoff(args)
        elif cmd == "velocity":   node.cmd_velocity(args)
        elif cmd == "land":       node.cmd_land(args)
        elif cmd == "rtl":        node.cmd_rtl(args)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
