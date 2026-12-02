#!/usr/bin/env python3
"""Run a deterministic SITL takeoff/velocity/yaw/land regression flow (ROS 1)."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rospy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool, SetBoolRequest, Trigger, TriggerRequest

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff, TakeoffRequest


class FlowTest:
    def __init__(self):
        self.state = None
        self.odom = None
        self._state_sub = rospy.Subscriber("/drone/state", VehicleState, self._state, queue_size=10)
        self._odom_sub = rospy.Subscriber("/drone/telemetry/odometry", Odometry, self._odom, queue_size=10)
        self.cmd_pub = rospy.Publisher("/drone/cmd_vel", TwistStamped, queue_size=10)

    def _state(self, msg):
        self.state = msg

    def _odom(self, msg):
        self.odom = msg

    def wait_service(self, service_type, name):
        try:
            rospy.wait_for_service(name, timeout=20.0)
        except rospy.ROSException as exc:
            raise RuntimeError(f"service unavailable: {name}") from exc
        return name, rospy.ServiceProxy(name, service_type)

    def call(self, client, request, timeout=10.0):
        name, proxy = client
        try:
            return proxy(request)
        except rospy.ServiceException as exc:
            raise RuntimeError(f"service call failed: {name}: {exc}") from exc

    def publish_velocity(self, x, yaw_rate, duration):
        start = time.monotonic()
        while time.monotonic() - start < duration and not rospy.is_shutdown():
            message = TwistStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = "base_link"
            message.twist.linear.x = x
            message.twist.angular.z = yaw_rate
            self.cmd_pub.publish(message)
            time.sleep(0.05)
        self.cmd_pub.publish(TwistStamped())

    def wait_state(self, predicate, label, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.state and predicate(self.state):
                return
            time.sleep(0.1)
        raise RuntimeError(f"state timeout: {label}")

    def wait_odom(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.odom:
                return self.odom
            time.sleep(0.1)
        raise RuntimeError("odometry timeout")

    def wait_odom_update(self, previous, timeout=10.0):
        previous_stamp = (
            previous.header.stamp.secs,
            previous.header.stamp.nsecs,
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.odom:
                current_stamp = (
                    self.odom.header.stamp.secs,
                    self.odom.header.stamp.nsecs,
                )
                if current_stamp != previous_stamp:
                    return self.odom
            time.sleep(0.05)
        raise RuntimeError("odometry update timeout")

    def arm_when_ready(self, client, timeout=30.0):
        request = SetBoolRequest()
        request.data = True
        deadline = time.monotonic() + timeout
        last_message = "unknown"
        while time.monotonic() < deadline and not rospy.is_shutdown():
            result = self.call(client, request, timeout=5.0)
            if result.success:
                return
            last_message = result.message
            time.sleep(1.0)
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
    rospy.init_node("sitl_flow_test")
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

        request = TakeoffRequest()
        request.altitude_m = args.altitude
        result = node.call(takeoff, request, timeout=15.0)
        if not result.accepted:
            raise RuntimeError(f"takeoff rejected: {result.message}")
        node.wait_state(lambda state: state.in_air, "in_air", timeout=30.0)
        altitude_threshold = args.altitude - max(0.2, args.altitude * 0.15)
        node.wait_state(
            lambda state: state.relative_altitude_m >= altitude_threshold,
            f"altitude >= {altitude_threshold:.1f}m",
            timeout=30.0,
        )
        time.sleep(1.0)

        request = SetBoolRequest()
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

        result = node.call(land, TriggerRequest(), timeout=15.0)
        if not result.success:
            raise RuntimeError(f"land rejected: {result.message}")
        node.wait_state(lambda state: state.landed, "landed", timeout=40.0)

        request = SetBoolRequest()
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
        if land is not None and node.state and node.state.in_air and not rospy.is_shutdown():
            try:
                node.call(land, TriggerRequest(), timeout=15.0)
                node.wait_state(lambda state: state.landed, "cleanup landed", timeout=40.0)
            except Exception as cleanup_error:  # noqa: BLE001
                print(f"SITL cleanup warning: {cleanup_error}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
