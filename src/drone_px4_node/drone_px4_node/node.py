"""ROS 2 facade for the PX4 MAVSDK connection."""

from __future__ import annotations

import math
import threading
from concurrent.futures import TimeoutError
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, NavSatStatus
from std_srvs.srv import SetBool, Trigger

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff
from mavsdk import telemetry

from .command_store import CommandStore
from .frame_transform import mavsdk_quaternion_to_ros
from .mavsdk_connection import MavsdkConnection
from .offboard_stream import OffboardStream
from .vision_bridge import VisionBridge


@dataclass
class Snapshot:
    connected: bool = False
    connection_status: str = "starting"
    armed: bool = False
    in_air: bool = False
    landed: bool = True
    flight_phase: str = ""
    offboard: bool = False
    flight_mode: str = "UNKNOWN"
    position: object | None = None
    position_velocity_ned: object | None = None
    quaternion: object | None = None
    euler: object | None = None
    imu: object | None = None
    battery: object | None = None
    gps_info: object | None = None
    health: object | None = None


class DronePx4Node(Node):
    def __init__(self) -> None:
        super().__init__("drone_px4_node")
        self.declare_parameter("connection_uri", "udpin://0.0.0.0:14540")
        # gRPC port of *this* node's mavsdk_server.  Two flight cores can run on
        # the same machine (real aircraft over serial + SITL over UDP); they must
        # not share the default 50051 or one silently reads the other's state.
        self.declare_parameter("mavsdk_server_port", 50051)
        self.declare_parameter("command_timeout_s", 0.3)
        self.declare_parameter("max_speed_m_s", 3.0)
        self.declare_parameter("max_yaw_rate_rad_s", 1.5)
        self.declare_parameter("simulation", False)
        self.declare_parameter("sitl_takeoff_altitude_acceptance_m", 0.0)
        # PX4's COM_ARM_WO_GPS=1 permits arming without a global/home position.
        # MAVSDK's is_armable is stricter and includes both, which would block
        # an EV-only indoor setup even though PX4 accepts the arm command.
        self.declare_parameter("arm_require_global_position", True)
        uri = self.get_parameter("connection_uri").get_parameter_value().string_value
        timeout = self.get_parameter("command_timeout_s").value
        max_speed = self.get_parameter("max_speed_m_s").value
        max_yaw = self.get_parameter("max_yaw_rate_rad_s").value
        self._simulation = self.get_parameter("simulation").get_parameter_value().bool_value
        self._sitl_takeoff_altitude_acceptance_m = float(
            self.get_parameter("sitl_takeoff_altitude_acceptance_m").value
        )
        self._arm_require_global_position = bool(
            self.get_parameter("arm_require_global_position").value
        )
        if not 0.0 <= self._sitl_takeoff_altitude_acceptance_m <= 1.0:
            raise ValueError("sitl_takeoff_altitude_acceptance_m must be within [0, 1]")

        self._lock = threading.Lock()
        self._snapshot = Snapshot()
        self._commands = CommandStore(timeout, max_speed, max_yaw)
        self._connection = MavsdkConnection(
            uri,
            self._on_telemetry,
            self._on_connection,
            server_port=int(self.get_parameter("mavsdk_server_port").value),
        )
        self._offboard = None
        self._shutting_down = False

        self.state_pub = self.create_publisher(VehicleState, "/drone/state", 10)
        self.odom_pub = self.create_publisher(Odometry, "/drone/telemetry/odometry", 10)
        self.imu_pub = self.create_publisher(Imu, "/drone/telemetry/imu", 10)
        self.gps_pub = self.create_publisher(NavSatFix, "/drone/telemetry/gps/fix", 10)
        self.battery_pub = self.create_publisher(BatteryState, "/drone/telemetry/battery", 10)
        self.cmd_sub = self.create_subscription(TwistStamped, "/drone/cmd_vel", self._on_cmd_vel, 10)
        self.arm_srv = self.create_service(SetBool, "/drone/control/arm", self._arm)
        self.takeoff_srv = self.create_service(Takeoff, "/drone/control/takeoff", self._takeoff)
        self.land_srv = self.create_service(Trigger, "/drone/control/land", self._land)
        self.offboard_srv = self.create_service(SetBool, "/drone/control/offboard", self._offboard_control)
        self.reboot_srv = self.create_service(Trigger, "/drone/control/reboot", self._reboot)
        self.create_timer(0.05, self._publish_state)
        # 20 Hz, not 10: this odometry is YOPO's position feedback, and a
        # 10 Hz feedback loop is visible as stop-and-go flight.  The upstream
        # LOCAL_POSITION_NED rate is raised to match in mavsdk_connection.
        self.create_timer(0.05, self._publish_telemetry)
        # Optional VIO -> PX4 external vision (same MAVSDK link, no extra port).
        self._vision = VisionBridge(self, self._connection, self._snapshot_copy)

        self.get_logger().info(f"connecting to PX4 MAVLink via MAVSDK: {uri}")
        self._connection.start()

    def _snapshot_copy(self) -> Snapshot:
        with self._lock:
            return Snapshot(**self._snapshot.__dict__)

    def _on_connection(self, connected: bool, status: str) -> None:
        if self._shutting_down:
            return
        with self._lock:
            self._snapshot.connected = connected
            self._snapshot.connection_status = status
            if not connected:
                self._snapshot.flight_phase = ""
        if connected:
            self.get_logger().info(status)
            if self._connection.system and self._offboard is None:
                self._offboard = OffboardStream(self._connection.system, self._commands, self._get_yaw)
        else:
            # The MAVSDK System is replaced after a reconnect; discard the
            # old Offboard wrapper so the next connection gets a fresh one.
            self._offboard = None
            self.get_logger().warning(status)

    def _on_telemetry(self, name: str, value: object) -> None:
        if name == "status_text":
            self.get_logger().info(f"PX4: {value.text}")
            return
        disarm = False
        with self._lock:
            if name == "armed":
                self._snapshot.armed = bool(value)
                disarm = not bool(value)
            elif name == "in_air":
                # Use the two-state signal only until MAVSDK reports a known
                # landed state. Its inverse cannot distinguish transitions.
                if not self._snapshot.flight_phase:
                    self._snapshot.in_air = bool(value)
                    self._snapshot.landed = not bool(value)
            elif name == "landed_state":
                phase = {
                    telemetry.LandedState.ON_GROUND: "ground",
                    telemetry.LandedState.TAKING_OFF: "taking_off",
                    telemetry.LandedState.IN_AIR: "airborne",
                    telemetry.LandedState.LANDING: "landing",
                }.get(value, "")
                self._snapshot.flight_phase = phase
                if phase:
                    self._snapshot.landed = phase == "ground"
                    self._snapshot.in_air = phase == "airborne"
            elif name == "flight_mode":
                self._snapshot.flight_mode = str(value)
                self._snapshot.offboard = value == telemetry.FlightMode.OFFBOARD
            elif name == "attitude_quaternion":
                self._snapshot.quaternion = value
            elif name == "attitude_euler":
                self._snapshot.euler = value
            elif name == "imu":
                self._snapshot.imu = value
            elif hasattr(self._snapshot, name):
                setattr(self._snapshot, name, value)
        if disarm:
            self._release_offboard_after_landing()

    def _release_offboard_after_landing(self) -> None:
        """Stop the offboard stream once the vehicle is disarmed.

        A still-running stream keeps PX4 in OFFBOARD after a landing (the mode
        follows the incoming setpoints), and PX4 then refuses to arm:
        ``arm failed: COMMAND_DENIED``.  Releasing the stream puts the vehicle
        back into HOLD so the next takeoff works.

        Called from the MAVSDK event loop thread, so it must not block: the
        stop coroutine is scheduled and observed through a done-callback.
        """
        if self._shutting_down or self._offboard is None or not self._offboard.active:
            return
        self.get_logger().info("disarmed on the ground: releasing offboard")
        future = self._connection.submit(self._offboard.stop())
        if future is None:
            return

        def _done(fut) -> None:
            try:
                fut.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f"could not release offboard: {exc}")

        future.add_done_callback(_done)

    def _get_yaw(self) -> float:
        with self._lock:
            return float(self._snapshot.euler.yaw_deg) if self._snapshot.euler else 0.0

    def _on_cmd_vel(self, message: TwistStamped) -> None:
        frame = message.header.frame_id or "base_link"
        accepted, reason = self._commands.update(
            message.twist.linear.x,
            message.twist.linear.y,
            message.twist.linear.z,
            message.twist.angular.z,
            frame,
        )
        if not accepted:
            self.get_logger().warning(f"ignored cmd_vel: {reason}")

    def _result(self, future, timeout: float = 5.0):
        if future is None:
            return False, "MAVSDK connection is not ready"
        try:
            future.result(timeout=timeout)
            return True, "accepted"
        except TimeoutError:
            return False, "MAVSDK command timed out"
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def _arm(self, request, response):
        if not self._snapshot.connected:
            response.success = False
            response.message = "PX4 is not connected"
            return response
        if request.data:
            health = self._snapshot.health
            if health is not None and not self._armable(health):
                response.success = False
                response.message = "PX4 not ready to arm: " + self._arm_blockers(health)
                return response
            future = self._connection.submit(self._connection.system.action.arm())
        else:
            future = self._connection.submit(self._connection.system.action.disarm())
        response.success, response.message = self._result(future)
        return response

    def _armable(self, health) -> bool:
        """Arming readiness, optionally without a global/home position.

        With ``arm_require_global_position=false`` this mirrors PX4's own
        ``COM_ARM_WO_GPS=1`` policy: gyro/accel/mag calibration and a valid
        local position are enough.  PX4 still enforces RC/safety-switch checks.
        """
        if health is None:
            return False
        if not (
            health.is_gyrometer_calibration_ok
            and health.is_accelerometer_calibration_ok
            and health.is_magnetometer_calibration_ok
            and health.is_local_position_ok
        ):
            return False
        if self._arm_require_global_position:
            return bool(health.is_global_position_ok and health.is_home_position_ok)
        return True

    def _arm_blockers(self, health) -> str:
        checks = []
        if not health.is_gyrometer_calibration_ok:
            checks.append("gyro cal")
        if not health.is_accelerometer_calibration_ok:
            checks.append("accel cal")
        if not health.is_magnetometer_calibration_ok:
            checks.append("mag cal")
        if not health.is_local_position_ok:
            checks.append("local position")
        if self._arm_require_global_position:
            if not health.is_global_position_ok:
                checks.append("global position")
            if not health.is_home_position_ok:
                checks.append("home position")
        return ", ".join(checks) if checks else "preflight checks failed (check RC/safety switch)"

    def _takeoff(self, request, response):
        if not self._snapshot.connected:
            response.accepted = False
            response.message = "PX4 is not connected"
            return response
        altitude = max(0.5, min(20.0, float(request.altitude_m)))
        coroutine = self._takeoff_async(altitude)
        success, message = self._result(self._connection.submit(coroutine), timeout=8.0)
        response.accepted, response.message = success, message
        return response

    async def _takeoff_async(self, altitude: float):
        # Arming is a separate, explicit operator action.  In particular,
        # never hide an arm attempt inside takeoff: the UDP V1 controller
        # must be able to distinguish an accepted arm from a rejected takeoff.
        # PX4/MAVSDK may reject this request when the vehicle is still locked.
        # PX4's NAV_MC_ALT_RAD default is 0.8 m.  With that value an Auto
        # Takeoff request for 2 m can legitimately complete around 1.2 m,
        # which is incompatible with the V1 readiness contract (the target
        # must actually be reached before velocity control is enabled).
        # This is deliberately a SITL-only commissioning setting: real
        # aircraft retain their flight-controller parameters and must be
        # verified during hardware acceptance instead.
        if self._simulation and self._sitl_takeoff_altitude_acceptance_m > 0.0:
            await self._connection.system.param.set_param_float(
                "NAV_MC_ALT_RAD", self._sitl_takeoff_altitude_acceptance_m
            )
        await self._connection.system.action.set_takeoff_altitude(altitude)
        await self._connection.system.action.takeoff()

    def _land(self, _request, response):
        self._commands.clear()
        future = self._connection.submit(self._land_async())
        response.success, response.message = self._result(future, timeout=8.0)
        return response

    async def _land_async(self):
        if self._offboard:
            await self._offboard.stop()
        await self._connection.system.action.land()

    def _offboard_control(self, request, response):
        if not self._snapshot.connected or self._offboard is None:
            response.success = False
            response.message = "PX4 is not connected"
            return response
        future = self._connection.submit(self._offboard.start() if request.data else self._offboard.stop())
        response.success, response.message = self._result(future, timeout=5.0)
        return response

    def _reboot(self, _request, response):
        if self._simulation:
            response.success = False
            response.message = (
                "flight controller reboot is not supported in simulation (SITL)"
            )
            return response
        if not self._snapshot.connected or self._connection.system is None:
            response.success = False
            response.message = "PX4 is not connected"
            return response
        if self._snapshot.in_air or self._snapshot.armed:
            response.success = False
            response.message = "refusing to reboot while armed or airborne; disarm first"
            return response
        self._commands.clear()
        future = self._connection.submit(self._connection.system.action.reboot())
        response.success, response.message = self._result(future, timeout=5.0)
        return response

    def _publish_state(self) -> None:
        if not rclpy.ok():
            return
        with self._lock:
            snapshot = Snapshot(**self._snapshot.__dict__)
        message = VehicleState()
        message.connected = snapshot.connected
        message.armed = snapshot.armed
        message.in_air = snapshot.in_air
        message.landed = snapshot.landed
        message.flight_phase = snapshot.flight_phase if snapshot.connected else ""
        message.offboard = snapshot.offboard
        # MAVSDK does not currently provide a failsafe stream in this node.
        # Keep the legacy bool for ROS compatibility, but make its validity
        # explicit so the UDP adapter can report an unknown value.
        message.failsafe = False
        message.failsafe_known = False
        health = snapshot.health
        message.health_known = health is not None
        message.armable = self._armable(health)
        message.local_position_ok = bool(health.is_local_position_ok) if health else False
        message.global_position_ok = bool(health.is_global_position_ok) if health else False
        message.home_position_ok = bool(health.is_home_position_ok) if health else False
        message.flight_mode = snapshot.flight_mode
        message.status = snapshot.connection_status
        # PX4 SITL takeoff targets are relative to home, while the local
        # EKF origin can sit below the launch surface. Hardware may use
        # external vision without a valid global altitude.
        if (
            self._simulation
            and snapshot.position is not None
            and health is not None
            and health.is_home_position_ok
            and math.isfinite(snapshot.position.relative_altitude_m)
        ):
            message.relative_altitude_m = float(snapshot.position.relative_altitude_m)
        elif (
            snapshot.position_velocity_ned is not None
            and health is not None
            and health.is_local_position_ok
        ):
            message.relative_altitude_m = -float(snapshot.position_velocity_ned.position.down_m)
        elif snapshot.position is not None:
            message.relative_altitude_m = float(snapshot.position.relative_altitude_m)
        else:
            message.relative_altitude_m = 0.0
        self.state_pub.publish(message)

    def _publish_telemetry(self) -> None:
        if not rclpy.ok():
            return
        with self._lock:
            snapshot = Snapshot(**self._snapshot.__dict__)
        stamp = self.get_clock().now().to_msg()
        if snapshot.position_velocity_ned:
            pv = snapshot.position_velocity_ned
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "odom"
            odom.child_frame_id = "base_link"
            odom.pose.pose.position.x = pv.position.east_m
            odom.pose.pose.position.y = pv.position.north_m
            odom.pose.pose.position.z = -pv.position.down_m
            odom.twist.twist.linear.x = pv.velocity.east_m_s
            odom.twist.twist.linear.y = pv.velocity.north_m_s
            odom.twist.twist.linear.z = -pv.velocity.down_m_s
            if snapshot.quaternion:
                q = mavsdk_quaternion_to_ros(snapshot.quaternion)
                odom.pose.pose.orientation.w, odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z = q
            self.odom_pub.publish(odom)
        if snapshot.position:
            gps = NavSatFix()
            gps.header.stamp = stamp
            gps.header.frame_id = "gps"
            gps.latitude = snapshot.position.latitude_deg
            gps.longitude = snapshot.position.longitude_deg
            gps.altitude = snapshot.position.absolute_altitude_m
            gps.status.status = NavSatStatus.STATUS_FIX if snapshot.gps_info and snapshot.gps_info.fix_type.value >= 2 else NavSatStatus.STATUS_NO_FIX
            gps.status.service = NavSatStatus.SERVICE_GPS
            self.gps_pub.publish(gps)
        if snapshot.imu:
            raw = snapshot.imu
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = "base_link"
            imu.linear_acceleration.x = raw.acceleration_frd.forward_m_s2
            imu.linear_acceleration.y = -raw.acceleration_frd.right_m_s2
            imu.linear_acceleration.z = -raw.acceleration_frd.down_m_s2
            imu.angular_velocity.x = raw.angular_velocity_frd.forward_rad_s
            imu.angular_velocity.y = -raw.angular_velocity_frd.right_rad_s
            imu.angular_velocity.z = -raw.angular_velocity_frd.down_rad_s
            if snapshot.quaternion:
                q = mavsdk_quaternion_to_ros(snapshot.quaternion)
                imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = q
            self.imu_pub.publish(imu)
        if snapshot.battery:
            battery = BatteryState()
            battery.header.stamp = stamp
            battery.voltage = snapshot.battery.voltage_v
            battery.current = snapshot.battery.current_battery_a
            battery.percentage = snapshot.battery.remaining_percent / 100.0
            self.battery_pub.publish(battery)

    def destroy_node(self):
        self._shutting_down = True
        if self._offboard:
            self._result(self._connection.submit(self._offboard.stop()), timeout=2.0)
        self._connection.stop()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DronePx4Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
