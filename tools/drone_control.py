#!/usr/bin/env python3
"""
PX4 无人机交互控制台

实时显示：姿态/速度/位置/高度/模式/解锁状态
键盘控制：O 进入 Offboard | WASD 水平移动 | Q/E 偏航 | R/F 上升/下降 |
T 起飞 | H 悬停 | L 降落 | 空格 零速 | ESC 退出
"""

import sys
import time
import math
import threading
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from drone_interfaces.msg import VehicleState, VelocityCommand
from drone_interfaces.srv import Arm, SetFlightMode, ReturnToLaunch
from drone_interfaces.action import Takeoff, Land
from rclpy.action import ActionClient
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


# ── Terminal keyboard input ──

def get_key():
    """Non-blocking read of a single keypress. Returns None if no key pressed."""
    if select.select([sys.stdin], [], [], 0.0)[0]:
        return sys.stdin.read(1)
    return None


# ── ROS Node ──

class DroneTerminal(Node):
    def __init__(self):
        super().__init__("drone_terminal")

        # ── State ──
        self.attitude = (0.0, 0.0, 0.0)  # roll, pitch, yaw (deg)
        self.angular_vel = (0.0, 0.0, 0.0)
        self.linear_accel = (0.0, 0.0, 0.0)
        self.position = (0.0, 0.0, 0.0)  # x, y, z (ENU, m)
        self.velocity = (0.0, 0.0, 0.0)
        self.altitude = 0.0
        self.armed = False
        self.landed = True
        self.flight_mode = "N/A"
        self.connected = False

        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_vz = 0.0
        self.target_yaw = 0.0
        self.velocity_enabled = False
        self.running = True

        # ── Subscribers ──
        self.create_subscription(Odometry, "/drone/telemetry/local_odometry",
            self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/drone/telemetry/imu",
            self._on_imu, qos_profile_sensor_data)
        self.create_subscription(VehicleState, "/drone/telemetry/vehicle_state",
            self._on_state, 1)

        # ── Service clients ──
        self.arm_cli = self.create_client(Arm, "/drone/control/arm")
        self.mode_cli = self.create_client(SetFlightMode, "/drone/control/set_flight_mode")
        self.rtl_cli = self.create_client(ReturnToLaunch, "/drone/control/return_to_launch")

        # ── Action clients ──
        self.takeoff_cli = ActionClient(self, Takeoff, "/drone/control/takeoff")
        self.land_cli = ActionClient(self, Land, "/drone/control/land")

        # ── Publisher ──
        self.vel_pub = self.create_publisher(VelocityCommand, "/drone/control/velocity_command", 1)

    # ── Callbacks ──

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.position = (p.x, p.y, p.z)
        self.altitude = p.z
        self.velocity = (v.x, v.y, v.z)

    def _on_imu(self, msg: Imu):
        q = msg.orientation
        # Quaternion → Euler (roll, pitch, yaw)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(2.0 * (q.w * q.y - q.z * q.x))
        self.attitude = (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
        self.angular_vel = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)

    def _on_state(self, msg: VehicleState):
        self.armed = msg.armed
        self.landed = msg.landed_state == msg.LANDED_ON_GROUND
        self.flight_mode = msg.flight_mode
        self.connected = msg.connected

    # ── Commands ──

    def cmd_arm(self):
        if not self.arm_cli.wait_for_service(timeout_sec=2.0):
            print("[ARM] Arm service unavailable")
            return False
        req = Arm.Request()
        req.arm = True
        req.force = False
        future = self.arm_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.done() and future.result() is not None and future.result().success

    def cmd_set_mode(self, mode):
        if not self.mode_cli.wait_for_service(timeout_sec=2.0):
            print("[MODE] SetFlightMode service unavailable")
            return False
        req = SetFlightMode.Request()
        req.mode = mode
        future = self.mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            print(f"[MODE] {mode} timed out")
            return False
        response = future.result()
        if not response.success:
            print(f"[MODE] {mode} rejected: {response.reason}")
            return False
        print(f"[MODE] {response.reason}")
        return True

    def stop_velocity(self):
        self.target_vx = self.target_vy = self.target_vz = self.target_yaw = 0.0
        for _ in range(5):
            self.send_velocity(0.0, 0.0, 0.0, 0.0)
            time.sleep(0.05)

    def cmd_enable_velocity_control(self):
        if not self.armed or self.landed:
            print("[OFFBOARD] Take off before enabling velocity control")
            return False
        self.stop_velocity()
        self.velocity_enabled = False
        if not self.cmd_set_mode("EXTERNAL_CONTROL"):
            return False

        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.flight_mode == "OFFBOARD":
                self.velocity_enabled = True
                print("[OFFBOARD] Active. Motion keys are enabled.")
                return True

        print("[OFFBOARD] PX4 did not confirm OFFBOARD mode")
        self.cmd_set_mode("HOLD")
        return False

    def cmd_hold(self):
        self.velocity_enabled = False
        self.stop_velocity()
        return self.cmd_set_mode("HOLD")

    def cmd_takeoff(self, altitude=3.0):
        if not self.takeoff_cli.wait_for_server(timeout_sec=3.0):
            return False
        goal = Takeoff.Goal()
        goal.target_altitude = altitude
        goal.timeout.sec = 45
        future = self.takeoff_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            return False
        gh = future.result()
        if not gh.accepted:
            return False
        result_future = gh.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        return result_future.result().result.success

    def cmd_land(self):
        if not self.land_cli.wait_for_server(timeout_sec=3.0):
            return False
        goal = Land.Goal()
        goal.timeout.sec = 60
        future = self.land_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            return False
        gh = future.result()
        if not gh.accepted:
            return False
        result_future = gh.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        return result_future.result().result.success

    def send_velocity(self, vx, vy, vz, yaw_rate):
        msg = VelocityCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        msg.twist.angular.z = float(yaw_rate)
        msg.valid_for.sec = 0
        msg.valid_for.nanosec = 300_000_000
        self.vel_pub.publish(msg)

    def set_velocity_target(self, vx, vy, vz, yaw_rate):
        if not self.velocity_enabled:
            print("[VELOCITY] Press O and wait for OFFBOARD before moving")
            return False
        self.target_vx = float(vx)
        self.target_vy = float(vy)
        self.target_vz = float(vz)
        self.target_yaw = float(yaw_rate)
        return True


# ── Display ──

def render(node: DroneTerminal):
    """Clear screen and render HUD."""
    sys.stdout.write("\033[2J\033[H")  # clear screen, cursor home

    r, p, y = node.attitude
    vx, vy, vz = node.velocity
    ax, ay, az = node.angular_vel
    px, py, pz = node.position

    landed_str = "ON_GROUND" if node.landed else "IN_AIR"
    armed_str = "ARMED" if node.armed else "DISARMED"
    conn_str = "✓" if node.connected else "✗"

    print(f"╔══════════════════════════════════════════════════════════╗")
    print(f"║  PX4 Drone Control Terminal                              ║")
    print(f"╠══════════════════════════════════════════════════════════╣")
    print(f"║  Connected: {conn_str}  │  Mode: {node.flight_mode:<14}  │  {armed_str:<10}  │  {landed_str:<12} ║")
    print(f"╠══════════════════════════════════════════════════════════╣")
    print(f"║  Attitude (deg)   │  Roll: {r:+7.1f}  Pitch: {p:+7.1f}  Yaw: {y:+7.1f}  ║")
    print(f"║  Angular Vel (r/s)│  X: {ax:+7.2f}  Y: {ay:+7.2f}  Z: {az:+7.2f}  ║")
    print(f"║  Position (ENU m) │  X: {px:+7.2f}  Y: {py:+7.2f}  Z: {pz:+7.2f}  ║")
    print(f"║  Velocity (m/s)   │  Vx:{vx:+7.2f}  Vy:{vy:+7.2f}  Vz:{vz:+7.2f}  ║")
    print(f"╠══════════════════════════════════════════════════════════╣")
    print(f"║  Target:  Vx:{node.target_vx:+5.1f}  Vy:{node.target_vy:+5.1f}  Vz:{node.target_vz:+5.1f}  Yaw:{node.target_yaw:+5.1f}  ║")
    print(f"╠══════════════════════════════════════════════════════════╣")
    control = "OFFBOARD ACTIVE" if node.velocity_enabled else "VELOCITY LOCKED"
    print(f"║  Velocity: {control:<43}║")
    print(f"║  O: Offboard │ W/S: fwd/back │ A/D: left/right │ Q/E: yaw ║")
    print(f"║  R/F: up/down │ H/SPACE: hold │ T: takeoff │ L: land      ║")
    print(f"╚══════════════════════════════════════════════════════════╝")


# ── Main ──

def main():
    rclpy.init()
    node = DroneTerminal()

    # Save terminal settings and set raw mode
    old_settings = termios.tcgetattr(sys.stdin)
    tty.setraw(sys.stdin)

    # Velocity publisher thread
    def vel_loop():
        rate = node.create_rate(20.0)
        while node.running and rclpy.ok():
            if node.velocity_enabled:
                node.send_velocity(node.target_vx, node.target_vy,
                                   node.target_vz, node.target_yaw)
            rate.sleep()

    vel_thread = threading.Thread(target=vel_loop, daemon=True)
    vel_thread.start()

    speed = 0.5      # m/s, conservative for an interactive terminal
    yaw_speed = 0.3  # rad/s

    try:
        print("Starting terminal...")
        while node.running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            render(node)

            key = get_key()
            if key is None:
                time.sleep(0.05)
                continue

            # ── WASDQE + R/F ──
            if key == 'w' or key == 'W':
                node.set_velocity_target(speed, 0.0, 0.0, 0.0)
            elif key == 's' or key == 'S':
                node.set_velocity_target(-speed, 0.0, 0.0, 0.0)
            elif key == 'a' or key == 'A':
                node.set_velocity_target(0.0, speed, 0.0, 0.0)
            elif key == 'd' or key == 'D':
                node.set_velocity_target(0.0, -speed, 0.0, 0.0)
            elif key == 'q' or key == 'Q':
                node.set_velocity_target(0.0, 0.0, 0.0, yaw_speed)
            elif key == 'e' or key == 'E':
                node.set_velocity_target(0.0, 0.0, 0.0, -yaw_speed)
            elif key == 'r' or key == 'R':
                node.set_velocity_target(0.0, 0.0, speed, 0.0)
            elif key == 'f' or key == 'F':
                node.set_velocity_target(0.0, 0.0, -speed, 0.0)
            elif key == ' ' or key == 'h' or key == 'H':
                node.cmd_hold()

            # ── Enable Offboard ──
            elif key == 'o' or key == 'O':
                print("\n[OFFBOARD] Starting zero-setpoint pre-send...")
                node.cmd_enable_velocity_control()

            # ── Takeoff ──
            elif key == 't' or key == 'T':
                print("\n[TAKEOFF] Arming + taking off to 3m...")
                if node.cmd_arm():
                    print("[TAKEOFF] Armed. Waiting for takeoff...")
                    if node.cmd_takeoff(3.0):
                        print("[TAKEOFF] Done! Press O before using motion keys.")
                    else:
                        print("[TAKEOFF] Failed!")
                else:
                    print("[TAKEOFF] Arm failed!")

            # ── Land ──
            elif key == 'l' or key == 'L':
                if node.velocity_enabled:
                    node.cmd_hold()
                print("\n[LAND] Landing...")
                if node.cmd_land():
                    print("[LAND] Done!")
                else:
                    print("[LAND] Failed!")

            # ── Quit ──
            elif ord(key) == 27:  # ESC
                print("\n[QUIT]")
                break

            # Ctrl+C
            elif ord(key) == 3:
                print("\n[QUIT]")
                break

    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.velocity_enabled = False
        node.stop_velocity()
        # Restore terminal
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print("\nTerminal restored. Goodbye.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
