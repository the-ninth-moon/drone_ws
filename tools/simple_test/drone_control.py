#!/usr/bin/env python3
"""Single-command PX4 keyboard controller (ROS 1).

The script waits for PX4, then lets the operator start the flight with ``T``.
It talks to the project's ROS 1 facade only; MAVLink remains owned by
``drone_px4_node``.
"""

from __future__ import annotations

import argparse
import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import SetBool, SetBoolRequest, Trigger, TriggerRequest

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff, TakeoffRequest


class DroneControl:
    def __init__(self, speed: float, yaw_rate: float):
        self.speed = speed
        self.yaw_rate = yaw_rate
        self.state: VehicleState | None = None
        self.publisher = rospy.Publisher("/drone/cmd_vel", TwistStamped, queue_size=10)
        self._state_sub = rospy.Subscriber("/drone/state", VehicleState, self._on_state, queue_size=10)

    def _on_state(self, message: VehicleState) -> None:
        self.state = message

    def _call(self, service_type, name: str, request, timeout: float = 10.0):
        try:
            rospy.wait_for_service(name, timeout=timeout)
        except rospy.ROSException as exc:
            raise RuntimeError(f"service unavailable: {name}") from exc
        proxy = rospy.ServiceProxy(name, service_type)
        try:
            return proxy(request)
        except rospy.ServiceException as exc:
            raise RuntimeError(f"service call failed ({name}): {exc}") from exc

    def wait_state(self, predicate, label: str, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.state is not None and predicate(self.state):
                return
            time.sleep(0.1)
        raise RuntimeError(f"state timeout: {label}")

    def publish_key(self, key: str) -> None:
        message = TwistStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "base_link"
        if key == "w":
            message.twist.linear.x = self.speed
        elif key == "s":
            message.twist.linear.x = -self.speed
        elif key == "a":
            message.twist.linear.y = self.speed
        elif key == "d":
            message.twist.linear.y = -self.speed
        elif key == "q":
            message.twist.angular.z = self.yaw_rate
        elif key == "e":
            message.twist.angular.z = -self.yaw_rate
        elif key == "u":
            message.twist.linear.z = self.speed
        elif key == "i":
            message.twist.linear.z = -self.speed
        self.publisher.publish(message)

    def arm(self, enabled: bool) -> None:
        request = SetBoolRequest()
        request.data = enabled
        result = self._call(SetBool, "/drone/control/arm", request)
        if not result.success:
            raise RuntimeError(result.message)

    def takeoff(self, altitude: float) -> None:
        request = TakeoffRequest()
        request.altitude_m = altitude
        result = self._call(Takeoff, "/drone/control/takeoff", request, timeout=15.0)
        if not result.accepted:
            raise RuntimeError(result.message)

    def set_offboard(self, enabled: bool) -> None:
        request = SetBoolRequest()
        request.data = enabled
        result = self._call(SetBool, "/drone/control/offboard", request)
        if not result.success:
            raise RuntimeError(result.message)

    def land(self) -> None:
        result = self._call(Trigger, "/drone/control/land", TriggerRequest(), timeout=15.0)
        if not result.success:
            raise RuntimeError(result.message)


def wait_connection(node: DroneControl) -> None:
    print("等待 PX4 MAVLink 连接...", flush=True)
    node.wait_state(lambda state: state.connected, "connected")


def start_flight(node: DroneControl, altitude: float) -> None:
    if node.state is None or not node.state.armed:
        node.arm(True)
    print(f"起飞至 {altitude:.1f} m（再次按 T 可重试）...", flush=True)
    node.takeoff(altitude)
    node.wait_state(lambda state: state.in_air, "in_air", timeout=40.0)
    climb_threshold = max(0.5, min(altitude * 0.5, altitude - 0.2))
    node.wait_state(
        lambda state: state.relative_altitude_m >= climb_threshold,
        f"altitude >= {climb_threshold:.1f} m",
        timeout=40.0,
    )
    node.set_offboard(True)
    print("已进入 Offboard，开始 WASD 控制。", flush=True)


def shutdown(node: DroneControl) -> None:
    if rospy.is_shutdown():
        return
    try:
        node.publish_key("x")
    except Exception:
        return
    state = node.state
    if state is None or not state.connected:
        return
    if state.in_air:
        print("正在自动降落...", flush=True)
        try:
            node.land()
            node.wait_state(lambda current: current.landed, "landed", timeout=45.0)
            print("已降落。", flush=True)
        except RuntimeError as exc:
            print(f"自动降落失败: {exc}", file=sys.stderr, flush=True)
    if node.state is not None and node.state.armed:
        try:
            node.arm(False)
            print("已上锁。", flush=True)
        except RuntimeError as exc:
            print(f"自动上锁失败: {exc}", file=sys.stderr, flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description="自动起飞/降落的 PX4 WASD 控制器")
    parser.add_argument("--altitude", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=0.5)
    parser.add_argument("--yaw-rate", type=float, default=0.5)
    args = parser.parse_args()
    if not sys.stdin.isatty():
        print("drone_control 需要在交互式终端中运行", file=sys.stderr)
        return 2

    rospy.init_node("drone_control")
    node = DroneControl(args.speed, args.yaw_rate)
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        wait_connection(node)
        print("按 T 起飞；W/S 前后  A/D 左右  U/I 升降  Q/E 旋转  L 降落", flush=True)
        tty.setcbreak(sys.stdin.fileno())
        flight_active = False
        while not rospy.is_shutdown():
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            key = sys.stdin.read(1).lower() if ready else "x"
            if key in ("\x03", "l"):
                break
            if key == "t" and not flight_active:
                try:
                    start_flight(node, args.altitude)
                    flight_active = True
                except RuntimeError as exc:
                    print(f"起飞失败: {exc}", file=sys.stderr, flush=True)
            elif flight_active:
                node.publish_key(key)
        return 0
    except (KeyboardInterrupt, RuntimeError) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print(f"控制流程失败: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        shutdown(node)


if __name__ == "__main__":
    raise SystemExit(main())
