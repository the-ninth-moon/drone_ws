"""Forward a VIO/odometry source to PX4 as external vision.

The node owns the only MAVSDK connection, so the bridge uses the MAVSDK
``mocap`` plugin (MAVLink ``ODOMETRY``) on that same serial/UDP link.  No
MAVROS, uXRCE-DDS agent, extra serial port or mavlink-router is required.

Input  : ``nav_msgs/Odometry`` from VINS-Fusion (default ``/odometry``).
Output : MAVLink ODOMETRY (``frame_id=LOCAL_FRD``) to PX4, plus a diagnostic
         ``/drone/telemetry/vision`` topic in ROS ENU/FLU.

The VIO frame is aligned to PX4's local NED frame from one stationary sample,
so PX4's existing heading/mag/GPS reference is preserved and the EKF does not
jump when external vision starts.
"""

from __future__ import annotations

import math
import time
from typing import Callable

import numpy as np
from mavsdk import mocap
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

from .vision_transform import (
    VisionAligner,
    VisionSample,
    ned_frd_to_ros_odom,
    quat_from_mavsdk,
)

# PX4 only accepts ODOMETRY frames it knows.  MAVSDK's mocap plugin exposes
# exactly two: MOCAP_NED (deprecated; PX4 ignores it) and LOCAL_FRD.
_FRAME = mocap.Odometry.MavFrame.LOCAL_FRD
_ESTIMATOR = mocap.Odometry.MavEstimatorType.VIO


class VisionBridge:
    """Subscribe to VIO odometry and stream it to PX4 external vision."""

    def __init__(
        self,
        node: Node,
        connection,
        snapshot_fn: Callable[[], object],
    ) -> None:
        self._node = node
        self._connection = connection
        self._snapshot = snapshot_fn
        logger = node.get_logger()

        node.declare_parameter("vision_enabled", False)
        node.declare_parameter("vision_topic", "/odometry")
        node.declare_parameter("vision_mount_rpy_deg", [90.0, 0.0, 90.0])
        node.declare_parameter("vision_position_std_m", 0.05)
        node.declare_parameter("vision_roll_pitch_std_deg", 1.0)
        node.declare_parameter("vision_yaw_std_deg", 2.0)
        node.declare_parameter("vision_velocity_std_m_s", 0.10)
        node.declare_parameter("vision_quality_percent", 100)
        node.declare_parameter("vision_max_age_s", 0.35)
        node.declare_parameter("vision_max_rate_hz", 30.0)
        node.declare_parameter("vision_alignment_speed_m_s", 0.20)
        node.declare_parameter("vision_require_landed_for_alignment", True)
        # "zero" = the EKF local origin is the boot/takeoff point (fresh start,
        #          no GPS/EV yet; PX4's position fields may be garbage).
        # "px4"  = trust PX4's EKF position (GPS-aided, or re-alignment after
        #          EV has already been fused).
        node.declare_parameter("vision_alignment_position_mode", "zero")
        node.declare_parameter("vision_realign_gap_s", 2.0)
        node.declare_parameter("vision_debug_topic", "/drone/telemetry/vision")
        node.declare_parameter("vision_dry_run", False)
        # Divergence guard: stop feeding PX4 if VIO jumps or runs away.
        node.declare_parameter("vision_max_position_jump_m", 2.0)
        node.declare_parameter("vision_max_position_m", 50.0)
        node.declare_parameter("vision_max_speed_m_s", 5.0)

        self._enabled = bool(node.get_parameter("vision_enabled").value)
        self._topic = str(node.get_parameter("vision_topic").value)
        self._mount_rpy = [float(v) for v in node.get_parameter("vision_mount_rpy_deg").value]
        self._position_std = float(node.get_parameter("vision_position_std_m").value)
        self._rp_std = math.radians(float(node.get_parameter("vision_roll_pitch_std_deg").value))
        self._yaw_std = math.radians(float(node.get_parameter("vision_yaw_std_deg").value))
        self._velocity_std = float(node.get_parameter("vision_velocity_std_m_s").value)
        self._quality = int(node.get_parameter("vision_quality_percent").value)
        self._max_age = float(node.get_parameter("vision_max_age_s").value)
        self._max_rate = max(1.0, float(node.get_parameter("vision_max_rate_hz").value))
        self._alignment_speed = float(node.get_parameter("vision_alignment_speed_m_s").value)
        self._require_landed = bool(node.get_parameter("vision_require_landed_for_alignment").value)
        self._alignment_position_mode = str(
            node.get_parameter("vision_alignment_position_mode").value
        ).lower()
        self._realign_gap = float(node.get_parameter("vision_realign_gap_s").value)
        self._debug_topic = str(node.get_parameter("vision_debug_topic").value)
        self._dry_run = bool(node.get_parameter("vision_dry_run").value)
        self._max_jump = float(node.get_parameter("vision_max_position_jump_m").value)
        self._max_range = float(node.get_parameter("vision_max_position_m").value)
        self._max_speed = float(node.get_parameter("vision_max_speed_m_s").value)

        # Alignment state.
        self._aligner = VisionAligner(self._mount_rpy)
        self._reset_counter = 0
        self._last_vio_mono = 0.0
        self._last_stamp_s = 0.0
        self._last_send_mono = 0.0
        self._last_error_mono = 0.0
        self._last_residual = float("nan")
        self._sent = 0
        self._ever_sent = False
        self._send_errors = 0
        self._waiting_logged = 0.0
        self._last_report_mono = time.monotonic()
        self._stale = False
        self._fault = False
        self._fault_message = ""
        self._fault_logged_mono = 0.0
        self._last_position_ned: np.ndarray | None = None
        self._last_position_mono = 0.0

        self._pub = node.create_publisher(Odometry, self._debug_topic, 10)
        self._sub = None
        if self._topic:
            self._sub = node.create_subscription(Odometry, self._topic, self._on_odometry, 20)
        self._reset_srv = node.create_service(Trigger, "/drone/control/vision_reset", self._on_reset)
        self._timer = node.create_timer(1.0, self._report)

        if self._enabled:
            logger.info(
                "external vision enabled: %s -> PX4 ODOMETRY (mount rpy=%s deg, dry_run=%s)"
                % (self._topic, self._mount_rpy, self._dry_run)
            )
        else:
            logger.info("external vision disabled (vision_enabled=false)")

    # ------------------------------------------------------------------
    # Incoming VIO
    # ------------------------------------------------------------------

    @staticmethod
    def _finite(array: np.ndarray) -> bool:
        return bool(np.all(np.isfinite(array)))

    def _on_odometry(self, msg: Odometry) -> None:
        if not self._enabled:
            return
        now = time.monotonic()
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        previous_mono = self._last_vio_mono
        # VINS restarts (or a bag loops) invalidate the alignment.
        jump = abs(stamp_s - self._last_stamp_s) if self._last_stamp_s else 0.0
        if self._aligner.aligned and (stamp_s < self._last_stamp_s - 0.5 or jump > 5.0):
            self._drop_alignment("VIO timestamp jumped")
        if self._aligner.aligned and (now - previous_mono) > self._realign_gap:
            snapshot = self._snapshot()
            if snapshot.landed:
                self._drop_alignment("VIO stream restarted")
        self._last_stamp_s = stamp_s
        self._last_vio_mono = now

        # /imu_propagate arrives at ~200 Hz while at most vision_max_rate_hz
        # messages per second are forwarded.  Drop throttled samples here,
        # before any numpy work; this kept the node noticeably cheaper at
        # 30 Hz EV.  _last_send_mono stays 0 until the first forward, so
        # alignment (which happens before any send) is never gated.
        if (now - self._last_send_mono) < (1.0 / self._max_rate):
            return

        position = np.array(
            [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z],
            dtype=float,
        )
        orientation = msg.pose.pose.orientation
        quaternion = np.array(
            [orientation.w, orientation.x, orientation.y, orientation.z], dtype=float
        )
        velocity = np.array(
            [
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.linear.z,
            ],
            dtype=float,
        )
        if not (self._finite(position) and self._finite(quaternion) and self._finite(velocity)):
            return
        norm = float(np.linalg.norm(quaternion))
        if norm < 1e-6 or not math.isfinite(norm):
            return
        quaternion = quaternion / norm

        sample = VisionSample(position=position, quaternion=quaternion, velocity=velocity)

        if not self._aligner.aligned:
            self._try_align(sample)
            return
        if self._fault:
            return

        p_ned, q_ned_frd, v_body = self._aligner.map(sample)
        if not self._accept_position(p_ned, v_body, now):
            return
        snapshot = self._snapshot()
        if snapshot.quaternion is not None:
            self._last_residual = self._aligner.attitude_residual(
                quat_from_mavsdk(snapshot.quaternion), quaternion
            )
        self._forward(
            p_ned,
            q_ned_frd,
            v_body,
            int(msg.header.stamp.sec) * 1_000_000 + int(msg.header.stamp.nanosec) // 1000,
            now,
        )

    # ------------------------------------------------------------------
    # Alignment
    # ------------------------------------------------------------------

    def _accept_position(
        self, position_ned: np.ndarray, velocity_body_frd: np.ndarray, now: float
    ) -> bool:
        """Reject a VIO solution that jumps, runs away or reports an absurd speed.

        Losing VIO tracking can produce a multi-hundred-metre jump.  With EV as
        the only position source the EKF would follow it, so stop the feed
        instead of forwarding bad data.  PX4 then sees EV timeout and applies
        its own position-loss failsafe.
        """
        if not self._finite(position_ned):
            return False
        reason = ""
        distance = float(np.linalg.norm(position_ned))
        speed = float(np.linalg.norm(velocity_body_frd))
        if distance > self._max_range:
            reason = "position %.1f m exceeds %.1f m limit" % (distance, self._max_range)
        elif speed > self._max_speed:
            reason = "velocity %.1f m/s exceeds %.1f m/s limit" % (speed, self._max_speed)
        elif self._last_position_ned is not None and now - self._last_position_mono <= 0.5:
            jump = float(np.linalg.norm(position_ned - self._last_position_ned))
            if jump > self._max_jump:
                reason = "position jumped %.2f m in one sample (limit %.2f m)" % (
                    jump,
                    self._max_jump,
                )
        if reason:
            self._fault = True
            self._fault_message = reason
            self._node.get_logger().error(
                "external vision FAULT: %s; EV feed stopped. Land and re-align." % reason
            )
            return False
        self._last_position_ned = position_ned.copy()
        self._last_position_mono = now
        return True

    def _try_align(self, sample: VisionSample) -> None:
        snapshot = self._snapshot()
        now = time.monotonic()
        if not snapshot.connected:
            self._log_waiting(now, "PX4 not connected")
            return
        if snapshot.quaternion is None:
            self._log_waiting(now, "waiting for PX4 attitude")
            return
        if self._require_landed and not snapshot.landed:
            self._log_waiting(now, "airborne: alignment only on the ground")
            return
        position_ok = bool(snapshot.health.is_local_position_ok) if snapshot.health is not None else False
        # Default: always use the EKF origin.  Without GPS/EV PX4's local
        # position can look valid while being metres off (we measured -7 m z
        # while landed); using it after a VINS restart would shift the EV
        # origin and make PX4 fuse a false altitude.  "px4" is an explicit
        # opt-in for setups where the EKF position is known to be valid.
        use_px4_position = self._alignment_position_mode == "px4"
        if use_px4_position:
            if not position_ok:
                self._log_waiting(now, "PX4 has no valid local position")
                return
            velocity = snapshot.position_velocity_ned.velocity
            speed = math.sqrt(
                velocity.north_m_s**2 + velocity.east_m_s**2 + velocity.down_m_s**2
            )
            if speed > self._alignment_speed:
                self._log_waiting(now, "PX4 not stationary (%.2f m/s)" % speed)
                return
            position = snapshot.position_velocity_ned.position
            p_ned = np.array([position.north_m, position.east_m, position.down_m], dtype=float)
        else:
            # Without GPS/EV PX4 can report a plausible-looking but drifting
            # local position (we measured several metres of z error while
            # landed).  The EKF local origin is the boot/takeoff point, so
            # (0,0,0) is the correct reference for the first alignment.
            p_ned = np.zeros(3, dtype=float)
            if not self._ever_sent:
                self._log_waiting(now, "aligning VIO origin to the EKF origin (0,0,0)")
        q_ned_frd = quat_from_mavsdk(snapshot.quaternion)
        residual = self._aligner.align(p_ned, q_ned_frd, sample.position, sample.quaternion)
        self._last_residual = residual
        self._fault = False
        self._fault_message = ""
        self._last_position_ned = None
        # The EKF treats a changed reset_counter as an estimate reset.
        if self._ever_sent:
            self._reset_counter += 1
        self._node.get_logger().info(
            "external vision aligned: mount_rpy=%.0f/%.0f/%.0f deg, "
            "px4_p0=(%.2f, %.2f, %.2f) m, residual=%.2f deg, reset=%d"
            % (
                self._mount_rpy[0],
                self._mount_rpy[1],
                self._mount_rpy[2],
                p_ned[0],
                p_ned[1],
                p_ned[2],
                math.degrees(residual),
                self._reset_counter,
            )
        )

    def _drop_alignment(self, reason: str) -> None:
        if not self._aligner.aligned:
            return
        self._node.get_logger().warning("external vision alignment dropped: %s" % reason)
        self._aligner = VisionAligner(self._mount_rpy)
        self._fault = False
        self._fault_message = ""
        self._last_position_ned = None

    def _on_reset(self, _request, response):
        snapshot = self._snapshot()
        if not snapshot.landed:
            response.success = False
            response.message = "refusing to re-align external vision while airborne"
            return response
        self._drop_alignment("operator request")
        response.success = True
        response.message = "external vision will re-align on the next VIO sample"
        return response

    def _log_waiting(self, now: float, reason: str) -> None:
        if now - self._waiting_logged > 10.0:
            self._waiting_logged = now
            self._node.get_logger().warning("external vision waiting: %s" % reason)

    # ------------------------------------------------------------------
    # Forwarding
    # ------------------------------------------------------------------

    def _forward(
        self,
        position_ned: np.ndarray,
        quat_ned_frd: np.ndarray,
        velocity_body_frd: np.ndarray,
        stamp_us: int,
        now: float,
    ) -> None:
        if now - self._last_send_mono < 1.0 / self._max_rate:
            return
        if not (
            self._finite(position_ned)
            and self._finite(quat_ned_frd)
            and self._finite(velocity_body_frd)
        ):
            return

        self._last_send_mono = now
        self._publish_debug(position_ned, quat_ned_frd, now)
        if self._dry_run:
            self._sent += 1
            return

        system = self._connection.system
        if system is None:
            return

        odometry = mocap.Odometry(
            time_usec=int(stamp_us) if stamp_us > 0 else 0,
            frame_id=_FRAME,
            position_body=mocap.PositionBody(
                float(position_ned[0]), float(position_ned[1]), float(position_ned[2])
            ),
            q=mocap.Quaternion(
                float(quat_ned_frd[0]),
                float(quat_ned_frd[1]),
                float(quat_ned_frd[2]),
                float(quat_ned_frd[3]),
            ),
            speed_body=mocap.SpeedBody(
                float(velocity_body_frd[0]),
                float(velocity_body_frd[1]),
                float(velocity_body_frd[2]),
            ),
            angular_velocity_body=mocap.AngularVelocityBody(0.0, 0.0, 0.0),
            pose_covariance=mocap.Covariance(self._pose_covariance()),
            velocity_covariance=mocap.Covariance(self._velocity_covariance()),
            reset_counter=self._reset_counter,
            estimator_type=_ESTIMATOR,
            quality_percent=self._quality,
        )
        future = self._connection.submit(system.mocap.set_odometry(odometry))
        if future is None:
            self._note_send_error(now, "MAVSDK loop is not running")
            return
        future.add_done_callback(self._on_send_done)
        self._sent += 1
        self._ever_sent = True

    def _pose_covariance(self) -> list[float]:
        """21-entry upper triangle of the 6x6 pose covariance (x,y,z,r,p,y)."""
        covariance = [0.0] * 21
        pv = self._position_std**2
        covariance[0] = pv  # x
        covariance[6] = pv  # y
        covariance[11] = pv  # z
        covariance[15] = self._rp_std**2  # roll
        covariance[18] = self._rp_std**2  # pitch
        covariance[20] = self._yaw_std**2  # yaw
        return covariance

    def _velocity_covariance(self) -> list[float]:
        covariance = [0.0] * 21
        vv = self._velocity_std**2
        covariance[0] = vv
        covariance[6] = vv
        covariance[11] = vv
        return covariance

    def _on_send_done(self, future) -> None:
        try:
            future.result()
        except Exception as exc:  # noqa: BLE001
            self._note_send_error(time.monotonic(), str(exc))

    def _note_send_error(self, now: float, message: str) -> None:
        self._send_errors += 1
        if now - self._last_error_mono > 5.0:
            self._last_error_mono = now
            self._node.get_logger().warning(
                "external vision send failed (%d total): %s" % (self._send_errors, message)
            )

    def _publish_debug(self, position_ned: np.ndarray, quat_ned_frd: np.ndarray, now: float) -> None:
        # Called from _forward, which already throttles to vision_max_rate_hz,
        # so this topic mirrors the rate actually sent to PX4.  It used to be
        # capped at 10 Hz, which made the web page under-report the EV rate.
        position, quat = ned_frd_to_ros_odom(position_ned, quat_ned_frd)
        message = Odometry()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.child_frame_id = "base_link"
        message.pose.pose.position.x = position[0]
        message.pose.pose.position.y = position[1]
        message.pose.pose.position.z = position[2]
        message.pose.pose.orientation.x = quat[0]
        message.pose.pose.orientation.y = quat[1]
        message.pose.pose.orientation.z = quat[2]
        message.pose.pose.orientation.w = quat[3]
        self._pub.publish(message)

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------

    def _report(self) -> None:
        if not self._enabled:
            return
        logger = self._node.get_logger()
        if self._fault:
            now = time.monotonic()
            if now - self._fault_logged_mono > 10.0:
                self._fault_logged_mono = now
                logger.error(
                    "external vision FAULT active: %s (EV feed stopped; land and re-align)"
                    % self._fault_message
                )
            return
        if not self._aligner.aligned:
            return
        now = time.monotonic()
        elapsed = max(1e-3, now - self._last_report_mono)
        if elapsed < 5.0:
            return
        rate = self._sent / elapsed
        self._sent = 0
        self._last_report_mono = now
        if now - self._last_vio_mono > 2.0 * self._max_age:
            if not self._stale:
                self._stale = True
                logger.warning("external vision: VIO stream stale (no %s data)" % self._topic)
            return
        self._stale = False
        residual = math.degrees(self._last_residual) if math.isfinite(self._last_residual) else float("nan")
        logger.info(
            "external vision: %.1f Hz to PX4, attitude residual %.1f deg%s"
            % (rate, residual, " (dry run)" if self._dry_run else "")
        )
