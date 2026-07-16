"""CLI command implementations — lease is auto-managed transparently."""

import sys
import time
import signal

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from drone_interfaces.msg import VehicleState, ControlStatus, VelocityCommand
from drone_interfaces.srv import Arm, SetFlightMode, ReturnToLaunch
from drone_interfaces.action import Takeoff, Land
from rclpy.action import ActionClient
from sensor_msgs.msg import Imu, NavSatFix

from .formatter import print_status, print_result, print_telemetry, print_action_feedback
from .lease_manager import LeaseManager


class DroneCLI(Node):
    def __init__(self):
        super().__init__("drone_cli")
        self.lease = LeaseManager(self)
        self.json_mode = False

        self.arm_client = self.create_client(Arm, "/drone/control/arm")
        self.mode_client = self.create_client(SetFlightMode, "/drone/control/set_flight_mode")
        self.rtl_client = self.create_client(ReturnToLaunch, "/drone/control/return_to_launch")
        self.takeoff_client = ActionClient(self, Takeoff, "/drone/control/takeoff")
        self.land_client = ActionClient(self, Land, "/drone/control/land")
        self.vel_pub = self.create_publisher(VelocityCommand, "/drone/control/velocity_command", 1)

    def _with_lease(self, fn):
        """Wrap a function with auto-lease acquire+release."""
        try:
            lid = self.lease.acquire()
        except RuntimeError as e:
            print_result({"error": str(e)}, self.json_mode)
            return
        try:
            fn(lid)
        finally:
            self.lease.release()

    # ── status ──
    def cmd_status(self, _args):
        vs = None; cs = None
        def vs_cb(msg): nonlocal vs; vs = msg
        def cs_cb(msg): nonlocal cs; cs = msg
        vs_sub = self.create_subscription(VehicleState, "/drone/telemetry/vehicle_state", vs_cb, 1)
        cs_sub = self.create_subscription(ControlStatus, "/drone/control/status", cs_cb, 1)
        start = time.time()
        while (vs is None or cs is None) and time.time() - start < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(vs_sub); self.destroy_subscription(cs_sub)

        landed_map = {0: "UNKNOWN", 1: "ON_GROUND", 2: "IN_AIR", 3: "TAKING_OFF", 4: "LANDING"}
        print_status({
            "connected": vs.connected if vs else False,
            "flight_mode": vs.flight_mode if vs else "N/A",
            "armed": vs.armed if vs else False,
            "landed_state": landed_map.get(vs.landed_state if vs else 0, "N/A"),
            "failsafe": vs.failsafe if vs else False,
            "gps_valid": vs.gps_valid if vs else False,
            "position_valid": vs.position_valid if vs else False,
            "system_status": vs.system_status if vs else "N/A",
            "control_state": cs.control_state if cs else "N/A",
            "has_active_lease": cs.has_active_lease if cs else False,
            "active_requester": cs.active_requester if cs else "N/A",
        }, self.json_mode)

    # ── telemetry ──
    def cmd_telemetry(self, args):
        if args.sub == "imu":
            def cb(msg):
                print_telemetry({"stamp": f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}",
                    "ang_x": f"{msg.angular_velocity.x:.4f}", "ang_y": f"{msg.angular_velocity.y:.4f}",
                    "ang_z": f"{msg.angular_velocity.z:.4f}", "acc_z": f"{msg.linear_acceleration.z:.4f}"}, self.json_mode)
            sub = self.create_subscription(Imu, "/drone/telemetry/imu", cb, qos_profile_sensor_data)
        elif args.sub == "gps":
            def cb(msg):
                print_telemetry({"lat": f"{msg.latitude:.6f}", "lon": f"{msg.longitude:.6f}",
                    "alt": f"{msg.altitude:.2f}", "fix": msg.status.status}, self.json_mode)
            sub = self.create_subscription(NavSatFix, "/drone/telemetry/gps/fix", cb, qos_profile_sensor_data)
        else:
            print_result({"error": f"Unknown: {args.sub}"}, self.json_mode); return
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.5)
        except KeyboardInterrupt:
            pass
        self.destroy_subscription(sub)

    # ── release (clear stuck leases) ──
    def cmd_release(self, _args):
        print_result({"error": "Refusing to preempt another controller. Wait for lease expiry."}, self.json_mode)

    # ── arm ──
    def cmd_arm(self, _args):
        def do_arm(lid):
            vehicle_state = None
            def state_cb(msg):
                nonlocal vehicle_state
                vehicle_state = msg
            state_sub = self.create_subscription(
                VehicleState, "/drone/telemetry/vehicle_state", state_cb, 1)
            if not self.arm_client.wait_for_service(timeout_sec=2.0):
                self.destroy_subscription(state_sub)
                print_result({"error": "Arm service not available"}, self.json_mode); return
            req = Arm.Request(); req.lease_id = lid; req.arm = True; req.force = False
            future = self.arm_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if future.done():
                r = future.result()
                if r.success:
                    deadline = time.monotonic() + 5.0
                    while time.monotonic() < deadline and not (
                            vehicle_state is not None and vehicle_state.armed):
                        rclpy.spin_once(self, timeout_sec=0.1)
                    confirmed = vehicle_state is not None and vehicle_state.armed
                    print_result({
                        "success": confirmed,
                        "reason": "Armed confirmed by PX4" if confirmed
                                  else "Arm command was not confirmed by PX4",
                    }, self.json_mode)
                else:
                    print_result({"success": False, "reason": r.reason}, self.json_mode)
            else:
                print_result({"error": "Arm timed out. Check drone status to verify."}, self.json_mode)
            self.destroy_subscription(state_sub)
        self._with_lease(do_arm)

    # ── disarm ──
    def cmd_disarm(self, _args):
        def do_disarm(lid):
            if not self.arm_client.wait_for_service(timeout_sec=2.0):
                print_result({"error": "Arm service not available"}, self.json_mode); return
            req = Arm.Request(); req.lease_id = lid; req.arm = False; req.force = False
            future = self.arm_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.done():
                r = future.result()
                print_result({"success": r.success, "reason": r.reason}, self.json_mode)
            else:
                print_result({"error": "Disarm timed out"}, self.json_mode)
        self._with_lease(do_disarm)

    # ── mode ──
    def cmd_set_mode(self, args):
        def do_mode(lid):
            if not self.mode_client.wait_for_service(timeout_sec=2.0):
                print_result({"error": "SetFlightMode not available"}, self.json_mode); return
            req = SetFlightMode.Request(); req.lease_id = lid; req.mode = args.mode
            future = self.mode_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.done():
                r = future.result()
                print_result({"success": r.success, "reason": r.reason}, self.json_mode)
            else:
                print_result({"error": "SetFlightMode timed out"}, self.json_mode)
        self._with_lease(do_mode)

    # ── rtl ──
    def cmd_rtl(self, _args):
        def do_rtl(lid):
            if not self.rtl_client.wait_for_service(timeout_sec=2.0):
                print_result({"error": "RTL not available"}, self.json_mode); return
            req = ReturnToLaunch.Request(); req.lease_id = lid
            future = self.rtl_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if future.done():
                r = future.result()
                print_result({"accepted": r.accepted, "reason": r.reason}, self.json_mode)
            else:
                print_result({"error": "RTL timed out"}, self.json_mode)
        self._with_lease(do_rtl)

    # ── takeoff ──
    def cmd_takeoff(self, args):
        def do_takeoff(lid):
            if not self.takeoff_client.wait_for_server(timeout_sec=3.0):
                print_result({"error": "Takeoff server not available"}, self.json_mode); return
            goal = Takeoff.Goal(); goal.lease_id = lid
            goal.target_altitude = args.altitude; goal.timeout.sec = args.timeout
            print(f"Takeoff: target={args.altitude}m, timeout={args.timeout}s")

            def fb_cb(fb_msg):
                print_action_feedback(fb_msg.feedback, self.json_mode)

            send_future = self.takeoff_client.send_goal_async(goal, feedback_callback=fb_cb)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
            if not send_future.done():
                print_result({"error": "Takeoff send timed out"}, self.json_mode); return
            gh = send_future.result()
            if not gh.accepted:
                print_result({"error": "Takeoff rejected"}, self.json_mode); return

            result_future = gh.get_result_async()
            start = time.time()
            while rclpy.ok() and time.time() - start < args.timeout + 10:
                rclpy.spin_once(self, timeout_sec=0.2)
                if result_future.done():
                    r = result_future.result().result
                    print_result({"success": r.success, "reason": r.reason}, self.json_mode)
                    return
            print_result({"error": "Takeoff timed out"}, self.json_mode)
        self._with_lease(do_takeoff)

    # ── land ──
    def cmd_land(self, args):
        def do_land(lid):
            if not self.land_client.wait_for_server(timeout_sec=3.0):
                print_result({"error": "Land server not available"}, self.json_mode); return
            goal = Land.Goal(); goal.lease_id = lid; goal.timeout.sec = args.timeout
            print(f"Land: timeout={args.timeout}s")

            def fb_cb(fb_msg):
                print_action_feedback(fb_msg.feedback, self.json_mode)

            send_future = self.land_client.send_goal_async(goal, feedback_callback=fb_cb)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
            if not send_future.done():
                print_result({"error": "Land send timed out"}, self.json_mode); return
            gh = send_future.result()
            if not gh.accepted:
                print_result({"error": "Land rejected"}, self.json_mode); return

            result_future = gh.get_result_async()
            start = time.time()
            while rclpy.ok() and time.time() - start < args.timeout + 10:
                rclpy.spin_once(self, timeout_sec=0.2)
                if result_future.done():
                    r = result_future.result().result
                    print_result({"success": r.success, "reason": r.reason}, self.json_mode)
                    return
            print_result({"error": "Land timed out"}, self.json_mode)
        self._with_lease(do_land)

    # ── velocity ──
    def cmd_velocity(self, args):
        def do_vel(lid):
            seq = 0; stop = [False]
            def on_sigint(sig, frame): stop[0] = True
            old = signal.signal(signal.SIGINT, on_sigint)
            print(f"Velocity: vx={args.vx} vy={args.vy} vz={args.vz} yaw={args.yaw_rate} "
                  f"frame={args.frame} duration={args.duration}s (Ctrl+C to stop)")
            rate = self.create_rate(20.0); start_time = time.time()
            try:
                while rclpy.ok() and not stop[0]:
                    if args.duration > 0 and time.time() - start_time >= args.duration:
                        break
                    msg = VelocityCommand()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = args.frame; msg.lease_id = lid; msg.sequence = seq
                    msg.twist.linear.x = float(args.vx); msg.twist.linear.y = float(args.vy)
                    msg.twist.linear.z = float(args.vz); msg.twist.angular.z = float(args.yaw_rate)
                    msg.valid_for.sec = 0; msg.valid_for.nanosec = 250_000_000
                    seq += 1; self.vel_pub.publish(msg); rate.sleep()
            finally:
                signal.signal(signal.SIGINT, old)
                zero = VelocityCommand()
                zero.header.stamp = self.get_clock().now().to_msg()
                zero.header.frame_id = args.frame; zero.lease_id = lid; zero.sequence = seq + 1
                zero.valid_for.sec = 0; zero.valid_for.nanosec = 300_000_000
                for _ in range(5): self.vel_pub.publish(zero); time.sleep(0.05)
                print("\nVelocity stopped")
        self._with_lease(do_vel)
