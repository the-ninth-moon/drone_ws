"""ROS 1 facade for the PX4 MAVSDK connection."""

from __future__ import annotations

import threading
from concurrent.futures import TimeoutError
from dataclasses import dataclass

import rospy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, NavSatStatus
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse

from drone_interfaces.msg import VehicleState
from drone_interfaces.srv import Takeoff, TakeoffResponse
from mavsdk import telemetry

from .command_store import CommandStore
from .frame_transform import mavsdk_quaternion_to_ros
from .mavsdk_connection import MavsdkConnection
from .offboard_stream import OffboardStream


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


class DronePx4Node:
    def __init__(self) -> None:
        uri = str(rospy.get_param("~connection_uri", "udpin://0.0.0.0:14540"))
        timeout = float(rospy.get_param("~command_timeout_s", 0.3))
        max_speed = float(rospy.get_param("~max_speed_m_s", 3.0))
        max_yaw = float(rospy.get_param("~max_yaw_rate_rad_s", 1.5))
        self._simulation = bool(rospy.get_param("~simulation", False))
        self._sitl_takeoff_altitude_acceptance_m = float(
            rospy.get_param("~sitl_takeoff_altitude_acceptance_m", 0.0)
        )
        if not 0.0 <= self._sitl_takeoff_altitude_acceptance_m <= 1.0:
            raise ValueError("sitl_takeoff_altitude_acceptance_m must be within [0, 1]")

        self._lock = threading.Lock()
        self._snapshot = Snapshot()
        self._commands = CommandStore(timeout, max_speed, max_yaw)
        self._connection = MavsdkConnection(uri, self._on_telemetry, self._on_connection)
        self._offboard = None
        self._shutting_down = False
        self._destroyed = False

        self.state_pub = rospy.Publisher("/drone/state", VehicleState, queue_size=10)
        self.odom_pub = rospy.Publisher("/drone/telemetry/odometry", Odometry, queue_size=10)
        self.imu_pub = rospy.Publisher("/drone/telemetry/imu", Imu, queue_size=10)
        self.gps_pub = rospy.Publisher("/drone/telemetry/gps/fix", NavSatFix, queue_size=10)
        self.battery_pub = rospy.Publisher("/drone/telemetry/battery", BatteryState, queue_size=10)
        self.cmd_sub = rospy.Subscriber("/drone/cmd_vel", TwistStamped, self._on_cmd_vel, queue_size=10)
        self.arm_srv = rospy.Service("/drone/control/arm", SetBool, self._arm)
        self.takeoff_srv = rospy.Service("/drone/control/takeoff", Takeoff, self._takeoff)
        self.land_srv = rospy.Service("/drone/control/land", Trigger, self._land)
        self.offboard_srv = rospy.Service("/drone/control/offboard", SetBool, self._offboard_control)
        self.reboot_srv = rospy.Service("/drone/control/reboot", Trigger, self._reboot)
        self._state_timer = rospy.Timer(rospy.Duration(0.05), self._publish_state)
        self._telemetry_timer = rospy.Timer(rospy.Duration(0.1), self._publish_telemetry)

        rospy.loginfo("connecting to PX4 MAVLink via MAVSDK: %s", uri)
        self._connection.start()

    def _on_connection(self, connected: bool, status: str) -> None:
        if self._shutting_down:
            return
        with self._lock:
            self._snapshot.connected = connected
            self._snapshot.connection_status = status
        if connected:
            rospy.loginfo("%s", status)
            if self._connection.system and self._offboard is None:
                self._offboard = OffboardStream(self._connection.system, self._commands, self._get_yaw)
        else:
            # The MAVSDK System is replaced after a reconnect; discard the
            # old Offboard wrapper so the next connection gets a fresh one.
            self._offboard = None
            rospy.logwarn("%s", status)

    def _on_telemetry(self, name: str, value: object) -> None:
        if name == "status_text":
            rospy.loginfo("PX4: %s", value.text)
            return
        with self._lock:
            if name == "armed":
                self._snapshot.armed = bool(value)
            elif name == "in_air":
                self._snapshot.in_air = bool(value)
                if self._snapshot.flight_phase not in ("taking_off", "landing"):
                    self._snapshot.landed = not bool(value)
            elif name == "landed_state":
                self._snapshot.flight_phase = {
                    telemetry.LandedState.ON_GROUND: "ground",
                    telemetry.LandedState.TAKING_OFF: "taking_off",
                    telemetry.LandedState.IN_AIR: "airborne",
                    telemetry.LandedState.LANDING: "landing",
                }.get(value, "")
                self._snapshot.landed = value == telemetry.LandedState.ON_GROUND
                self._snapshot.in_air = value == telemetry.LandedState.IN_AIR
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
            rospy.logwarn("ignored cmd_vel: %s", reason)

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

    def _arm(self, request):
        with self._lock:
            connected = self._snapshot.connected
            health = self._snapshot.health
        if not connected:
            return SetBoolResponse(success=False, message="PX4 is not connected")
        if request.data:
            if health is not None and not health.is_armable:
                return SetBoolResponse(
                    success=False,
                    message="PX4 not ready to arm: " + self._arm_blockers(health),
                )
            future = self._connection.submit(self._connection.system.action.arm())
        else:
            future = self._connection.submit(self._connection.system.action.disarm())
        success, message = self._result(future)
        return SetBoolResponse(success=success, message=message)

    @staticmethod
    def _arm_blockers(health) -> str:
        checks = []
        if not health.is_gyrometer_calibration_ok:
            checks.append("gyro cal")
        if not health.is_accelerometer_calibration_ok:
            checks.append("accel cal")
        if not health.is_magnetometer_calibration_ok:
            checks.append("mag cal")
        if not health.is_local_position_ok:
            checks.append("local position")
        if not health.is_global_position_ok:
            checks.append("global position")
        if not health.is_home_position_ok:
            checks.append("home position")
        return ", ".join(checks) if checks else "preflight checks failed (check RC/safety switch)"

    def _takeoff(self, request):
        with self._lock:
            connected = self._snapshot.connected
        if not connected:
            return TakeoffResponse(accepted=False, message="PX4 is not connected")
        altitude = max(0.5, min(20.0, float(request.altitude_m)))
        coroutine = self._takeoff_async(altitude)
        success, message = self._result(self._connection.submit(coroutine), timeout=8.0)
        return TakeoffResponse(accepted=success, message=message)

    async def _takeoff_async(self, altitude: float):
        if self._simulation and self._sitl_takeoff_altitude_acceptance_m > 0.0:
            await self._connection.system.param.set_param_float(
                "NAV_MC_ALT_RAD", self._sitl_takeoff_altitude_acceptance_m
            )
        await self._connection.system.action.set_takeoff_altitude(altitude)
        await self._connection.system.action.takeoff()

    def _land(self, _request):
        self._commands.clear()
        future = self._connection.submit(self._land_async())
        success, message = self._result(future, timeout=8.0)
        return TriggerResponse(success=success, message=message)

    async def _land_async(self):
        if self._offboard:
            await self._offboard.stop()
        await self._connection.system.action.land()

    def _offboard_control(self, request):
        with self._lock:
            connected = self._snapshot.connected
        if not connected or self._offboard is None:
            return SetBoolResponse(success=False, message="PX4 is not connected")
        future = self._connection.submit(self._offboard.start() if request.data else self._offboard.stop())
        success, message = self._result(future, timeout=5.0)
        return SetBoolResponse(success=success, message=message)

    def _reboot(self, _request):
        if self._simulation:
            return TriggerResponse(
                success=False,
                message="flight controller reboot is not supported in simulation (SITL)",
            )
        with self._lock:
            connected = self._snapshot.connected
            in_air = self._snapshot.in_air
            armed = self._snapshot.armed
        if not connected or self._connection.system is None:
            return TriggerResponse(success=False, message="PX4 is not connected")
        if in_air or armed:
            return TriggerResponse(
                success=False,
                message="refusing to reboot while armed or airborne; disarm first",
            )
        self._commands.clear()
        future = self._connection.submit(self._connection.system.action.reboot())
        success, message = self._result(future, timeout=5.0)
        return TriggerResponse(success=success, message=message)

    def _publish_state(self, _event=None) -> None:
        if rospy.is_shutdown():
            return
        with self._lock:
            snapshot = Snapshot(**self._snapshot.__dict__)
        message = VehicleState()
        message.connected = snapshot.connected
        message.armed = snapshot.armed
        message.in_air = snapshot.in_air
        message.landed = snapshot.landed
        message.flight_phase = snapshot.flight_phase
        message.offboard = snapshot.offboard
        message.failsafe = False
        message.failsafe_known = False
        health = snapshot.health
        message.health_known = health is not None
        message.armable = bool(health.is_armable) if health else False
        message.local_position_ok = bool(health.is_local_position_ok) if health else False
        message.global_position_ok = bool(health.is_global_position_ok) if health else False
        message.home_position_ok = bool(health.is_home_position_ok) if health else False
        message.flight_mode = snapshot.flight_mode
        message.status = snapshot.connection_status
        message.relative_altitude_m = float(snapshot.position.relative_altitude_m) if snapshot.position else 0.0
        self.state_pub.publish(message)

    def _publish_telemetry(self, _event=None) -> None:
        if rospy.is_shutdown():
            return
        with self._lock:
            snapshot = Snapshot(**self._snapshot.__dict__)
        stamp = rospy.Time.now()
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

    def destroy_node(self) -> None:
        if self._destroyed:
            return
        self._destroyed = True
        self._shutting_down = True
        for timer in (self._state_timer, self._telemetry_timer):
            try:
                timer.shutdown()
            except Exception:
                pass
        if self._offboard:
            self._result(self._connection.submit(self._offboard.stop()), timeout=2.0)
        self._connection.stop()


def main(args=None) -> int:
    rospy.init_node("drone_px4_node")
    node = DronePx4Node()
    rospy.on_shutdown(node.destroy_node)
    try:
        rospy.spin()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass
    finally:
        node.destroy_node()
    return 0
