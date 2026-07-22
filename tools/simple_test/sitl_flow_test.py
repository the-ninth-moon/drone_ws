#!/usr/bin/env python3
"""Run a deterministic SITL takeoff/velocity/yaw/land regression flow."""

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff


class FlowTest(Node):
    def __init__(self):
        super().__init__("sitl_flow_test")
        self.state = None
        self.odom = None
        self.create_subscription(VehicleState, "/drone/state", self._state, 10)
        self.create_subscription(Odometry, "/drone/telemetry/odometry", self._odom, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, "/drone/cmd_vel", 10)

    def _state(self, msg):
        self.state = msg

    def _odom(self, msg):
        self.odom = msg

    def wait_service(self, service_type, name):
        client = self.create_client(service_type, name)
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_service(timeout_sec=0.5):
                return client
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"service unavailable: {name}")

    def call(self, client, request, timeout=10.0):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service call timed out: {client.srv_name}")
        return future.result()

    def publish_velocity(self, x, yaw_rate, duration):
        start = time.monotonic()
        while time.monotonic() - start < duration and rclpy.ok():
            message = TwistStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "base_link"
            message.twist.linear.x = x
            message.twist.angular.z = yaw_rate
            self.cmd_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd_pub.publish(TwistStamped())

    def wait_state(self, predicate, label, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self.state and predicate(self.state):
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"state timeout: {label}")

    def wait_odom(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self.odom:
                return self.odom
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError("odometry timeout")

    def wait_odom_update(self, previous, timeout=10.0):
        previous_stamp = (
            previous.header.stamp.sec,
            previous.header.stamp.nanosec,
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self.odom:
                current_stamp = (
                    self.odom.header.stamp.sec,
                    self.odom.header.stamp.nanosec,
                )
                if current_stamp != previous_stamp:
                    return self.odom
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError("odometry update timeout")

    def arm_when_ready(self, client, timeout=30.0):
        request = SetBool.Request()
        request.data = True
        deadline = time.monotonic() + timeout
        last_message = "unknown"
        while time.monotonic() < deadline and rclpy.ok():
            result = self.call(client, request, timeout=5.0)
            if result.success:
                return
            last_message = result.message
            rclpy.spin_once(self, timeout_sec=1.0)
        raise RuntimeError(f"arm rejected: {last_message}")

    @staticmethod
    def yaw_from_odom(odom):
        q = odom.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--altitude", type=float, default=2.0)
    parser.add_argument("--forward-speed", type=float, default=0.5)
    parser.add_argument("--forward-seconds", type=float, default=3.0)
    parser.add_argument("--yaw-rate", type=float, default=0.5)
    parser.add_argument("--yaw-seconds", type=float, default=2.0)
    args = parser.parse_args()
    rclpy.init()
    node = FlowTest()
    land = None
    try:
        node.wait_state(lambda state: state.connected, "connected", timeout=30.0)
        arm = node.wait_service(SetBool, "/drone/control/arm")
        takeoff = node.wait_service(Takeoff, "/drone/control/takeoff")
        offboard = node.wait_service(SetBool, "/drone/control/offboard")
        land = node.wait_service(Trigger, "/drone/control/land")

        node.arm_when_ready(arm)
        node.wait_state(lambda state: state.armed, "armed")

        request = Takeoff.Request()
        request.altitude_m = args.altitude
        result = node.call(takeoff, request, timeout=15.0)
        if not result.accepted:
            raise RuntimeError(f"takeoff rejected: {result.message}")
        node.wait_state(lambda state: state.in_air, "in_air", timeout=30.0)
        # Let PX4 finish the vertical takeoff transition before changing to Offboard.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        request = SetBool.Request()
        request.data = True
        result = node.call(offboard, request)
        if not result.success:
            raise RuntimeError(f"offboard rejected: {result.message}")
        node.wait_state(lambda state: state.offboard, "offboard")

        before_forward = node.wait_odom()
        node.publish_velocity(args.forward_speed, 0.0, args.forward_seconds)
        after_forward = node.wait_odom_update(before_forward)
        displacement = math.hypot(
            after_forward.pose.pose.position.x - before_forward.pose.pose.position.x,
            after_forward.pose.pose.position.y - before_forward.pose.pose.position.y,
        )
        # SITL acceleration and estimator settling make the traveled distance
        # lower than speed * duration.  Require clear movement while keeping
        # this regression tolerant of physics/backend timing differences.
        minimum_displacement = max(0.15, abs(args.forward_speed * args.forward_seconds) * 0.05)
        if displacement < minimum_displacement:
            raise RuntimeError(
                f"forward displacement too small: {displacement:.3f} m "
                f"(before=({before_forward.pose.pose.position.x:.3f},"
                f"{before_forward.pose.pose.position.y:.3f}), after=({after_forward.pose.pose.position.x:.3f},"
                f"{after_forward.pose.pose.position.y:.3f}))"
            )

        before_yaw = node.yaw_from_odom(after_forward)
        node.publish_velocity(0.0, args.yaw_rate, args.yaw_seconds)
        after_yaw = node.yaw_from_odom(node.wait_odom_update(after_forward))
        yaw_delta = abs(math.atan2(math.sin(after_yaw - before_yaw), math.cos(after_yaw - before_yaw)))
        if yaw_delta < max(0.2, abs(args.yaw_rate * args.yaw_seconds) * 0.15):
            raise RuntimeError(f"yaw change too small: {math.degrees(yaw_delta):.1f} deg")
        print(
            f"motion: displacement={displacement:.3f} m, "
            f"yaw_delta={math.degrees(yaw_delta):.1f} deg"
        )
        node.wait_state(lambda state: state.connected, "connected after motion")

        result = node.call(land, Trigger.Request(), timeout=15.0)
        if not result.success:
            raise RuntimeError(f"land rejected: {result.message}")
        node.wait_state(lambda state: state.landed, "landed", timeout=40.0)

        request = SetBool.Request()
        request.data = False
        result = node.call(arm, request)
        if not result.success:
            raise RuntimeError(f"disarm rejected: {result.message}")
        print("SITL_FLOW_PASS")
        return 0
    except Exception as exc:  # noqa: BLE001
        print(f"SITL_FLOW_FAIL: {exc}", file=sys.stderr)
        return 1
    finally:
        # Never leave the simulated vehicle airborne when a diagnostic
        # assertion fails.  The normal path already lands explicitly.
        if land is not None and node.state and node.state.in_air and rclpy.ok():
            try:
                node.call(land, Trigger.Request(), timeout=15.0)
                node.wait_state(lambda state: state.landed, "cleanup landed", timeout=40.0)
            except Exception as cleanup_error:  # noqa: BLE001
                print(f"SITL cleanup warning: {cleanup_error}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
