"""Main ROS 2 node: wires UDP transport, protocol, telemetry, commands and
control lease into a single ``rclpy`` node with timer-driven periodic work.

Architecture
------------
- **Main thread**     : ``rclpy.spin(node)`` — runs the executor.
- **UDP recv thread** : daemon thread that pushes raw datagrams into a
  ``queue.Queue``.
- **Timer callbacks** : drain the incoming queue (50 Hz), send hello (1 Hz),
  report telemetry / state / battery, and watch for heartbeat / velocity
  timeouts (50 Hz).

All ROS interactions happen on the executor thread, keeping them thread-safe
without additional locking around publishers and service clients.
"""

from __future__ import annotations

import logging
import os
import queue
import socket
import threading
import time
import uuid

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

from .command_executor import CommandExecutor
from .control_lease import ControlLease
from .protocol import (
    clamp_velocity,
    encode_battery,
    encode_command_ack,
    encode_command_result,
    encode_error,
    encode_heartbeat_response,
    encode_hello,
    encode_telemetry,
    encode_vehicle_state,
    parse_message,
    validate_message,
    validate_velocity,
    velocity_to_ros,
)
from .telemetry_reporter import TelemetryReporter
from .udp_transport import UdpTransport

_logger = logging.getLogger("drone_client.bridge")


class DroneBridge(Node):
    def __init__(self, config: dict) -> None:
        cfg = config.get("drone_client", config)

        super().__init__("drone_phone_bridge")

        # --- configuration ----------------------------------------------------
        self._drone_id: str = cfg.get("drone_id", "px4-drone-01")
        self._phone_host: str = cfg.get("phone_host", "192.168.43.1")
        self._phone_port: int = int(cfg.get("phone_port", 8081))
        self._local_port: int = int(cfg.get("local_port", 0))
        self._hello_interval_s: float = float(cfg.get("hello_interval_s", 1.0))
        self._heartbeat_timeout_s: float = float(cfg.get("phone_heartbeat_timeout_s", 3.0))
        self._velocity_timeout_s: float = float(cfg.get("velocity_timeout_s", 0.3))

        self._state_rate_hz: float = float(cfg.get("state_rate_hz", 5.0))
        self._telemetry_rate_hz: float = float(cfg.get("telemetry_rate_hz", 10.0))
        self._battery_rate_hz: float = float(cfg.get("battery_rate_hz", 1.0))

        self._max_forward: float = float(cfg.get("max_forward_m_s", 3.0))
        self._max_right: float = float(cfg.get("max_right_m_s", 3.0))
        self._max_up: float = float(cfg.get("max_up_m_s", 1.0))
        self._max_yaw: float = float(cfg.get("max_yaw_rate_rad_s", 1.5))
        self._ssh_port: int = int(cfg.get("ssh_port", 22))
        self._capabilities: list[str] = list(cfg.get("capabilities", []))
        hostname = cfg.get("hostname", socket.gethostname())

        # --- session identity ------------------------------------------------
        self._session_id: str = str(uuid.uuid4())
        self._seq: int = 0

        # --- components -------------------------------------------------------
        self._lease = ControlLease()
        self._telemetry = TelemetryReporter(self)
        self._telemetry.start()
        self._commands = CommandExecutor(self, self._lease, self._telemetry)

        self._transport = UdpTransport(self._phone_host, self._phone_port, self._local_port)
        self._transport.start()

        # --- ROS publisher ----------------------------------------------------
        self._cmd_pub = self.create_publisher(TwistStamped, "/drone/cmd_vel", 10)

        # --- incoming queue ---------------------------------------------------
        self._incoming: queue.Queue[bytes] = queue.Queue(maxsize=256)
        self._recv_thread = threading.Thread(
            target=self._recv_loop, name="drone-client-udp", daemon=True
        )
        self._recv_thread.start()

        # --- velocity tracking ------------------------------------------------
        self._last_velocity_seq: int = -1
        self._last_velocity_session: str | None = None
        self._last_velocity_time: float = 0.0

        # --- hello tracking ---------------------------------------------------
        self._phone_heard: bool = False
        self._last_hello_time: float = 0.0

        # --- timers -----------------------------------------------------------
        self._hello_timer = self.create_timer(self._hello_interval_s, self._send_hello)
        self._state_timer = self.create_timer(1.0 / self._state_rate_hz, self._report_vehicle_state)
        self._telemetry_timer = self.create_timer(1.0 / self._telemetry_rate_hz, self._report_telemetry)
        self._battery_timer = self.create_timer(1.0 / self._battery_rate_hz, self._report_battery)
        self._watchdog_timer = self.create_timer(0.02, self._check_watchdog)  # 50 Hz
        self._incoming_timer = self.create_timer(0.02, self._process_incoming)  # 50 Hz

        self.get_logger().info(
            f"drone_phone_bridge started — "
            f"drone_id={self._drone_id} "
            f"session={self._session_id[:8]}... "
            f"phone={self._phone_host}:{self._phone_port} "
            f"limits=({self._max_forward},{self._max_right},{self._max_up},{self._max_yaw}) "
            f"capabilities={self._capabilities}"
        )

    # ------------------------------------------------------------------
    # Sequence helpers
    # ------------------------------------------------------------------

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    # ------------------------------------------------------------------
    # Sending
    # ------------------------------------------------------------------

    def _send(self, data: bytes) -> None:
        self._transport.send(data)

    # ------------------------------------------------------------------
    # UDP receive thread
    # ------------------------------------------------------------------

    def _recv_loop(self) -> None:
        """Daemon thread: pull datagrams from the socket into the queue."""
        while rclpy.ok():
            try:
                data = self._transport.recv(timeout=0.1)
                if data:
                    try:
                        self._incoming.put_nowait(data)
                    except queue.Full:
                        _logger.warning("incoming queue full, dropping datagram")
            except Exception as exc:  # noqa: BLE001
                _logger.debug("recv loop error: %s", exc)

    # ------------------------------------------------------------------
    # Timer: hello
    # ------------------------------------------------------------------

    def _send_hello(self) -> None:
        """Periodic hello — 1 Hz until phone responds, then rate-limited."""
        now = time.monotonic()
        if now - self._last_hello_time < self._hello_interval_s:
            return
        self._last_hello_time = now
        data = encode_hello(
            self._drone_id,
            self._session_id,
            self._next_seq(),
            vehicle="PX4",
            hostname=socket.gethostname(),
            ssh_port=self._ssh_port,
            capabilities=self._capabilities,
        )
        self._send(data)

    # ------------------------------------------------------------------
    # Timer: state / telemetry / battery reporting
    # ------------------------------------------------------------------

    def _report_vehicle_state(self) -> None:
        state = self._telemetry.get_vehicle_state()
        data = encode_vehicle_state(
            self._drone_id,
            self._session_id,
            self._next_seq(),
            **state,
        )
        self._send(data)

    def _report_telemetry(self) -> None:
        tel = self._telemetry.get_telemetry()
        data = encode_telemetry(
            self._drone_id,
            self._session_id,
            self._next_seq(),
            **tel,
        )
        self._send(data)

    def _report_battery(self) -> None:
        bat = self._telemetry.get_battery()
        data = encode_battery(
            self._drone_id,
            self._session_id,
            self._next_seq(),
            **bat,
        )
        self._send(data)

    # ------------------------------------------------------------------
    # Timer: watchdog
    # ------------------------------------------------------------------

    def _check_watchdog(self) -> None:
        """50 Hz: heartbeat timeout → zero velocity + release lease."""
        # Heartbeat timeout.
        if self._lease.check_timeout(self._heartbeat_timeout_s):
            _logger.warning("phone heartbeat timeout — releasing control")
            self._publish_zero_velocity()

        # Velocity timeout: if we hold a lease and haven't received a velocity
        # command recently, zero the setpoint.
        if self._lease.is_active():
            if time.monotonic() - self._last_velocity_time > self._velocity_timeout_s:
                self._publish_zero_velocity()

    # ------------------------------------------------------------------
    # Timer: incoming message dispatcher
    # ------------------------------------------------------------------

    def _process_incoming(self) -> None:
        """50 Hz: drain the incoming queue and dispatch each message."""
        while True:
            try:
                raw = self._incoming.get_nowait()
            except queue.Empty:
                return
            try:
                self._dispatch(raw)
            except Exception as exc:  # noqa: BLE001
                _logger.warning("dispatch error: %s", exc)

    def _dispatch(self, raw: bytes) -> None:
        msg = parse_message(raw)
        if msg is None:
            _logger.debug("unparseable datagram (%d bytes)", len(raw))
            return

        ok, reason = validate_message(msg)
        if not ok:
            _logger.debug("invalid message: %s", reason)
            self._send(
                encode_error(
                    self._drone_id,
                    self._session_id,
                    self._next_seq(),
                    code="BAD_MESSAGE",
                    message=reason,
                )
            )
            return

        # Verify drone_id matches.
        if msg.get("drone_id") != self._drone_id:
            _logger.debug("drone_id mismatch: %s", msg.get("drone_id"))
            return

        msg_type = msg["type"]
        sender_session = msg.get("session_id", "")
        sender_seq = msg.get("sequence", 0)
        data = msg.get("data", {})

        if msg_type == "heartbeat":
            self._handle_heartbeat(sender_session)
        elif msg_type == "control_acquire":
            self._handle_control_acquire(sender_session, sender_seq)
        elif msg_type == "control_release":
            self._handle_control_release(sender_session, sender_seq)
        elif msg_type == "action":
            self._handle_action(sender_session, sender_seq, data)
        elif msg_type == "velocity_body":
            self._handle_velocity_body(sender_session, sender_seq, data)
        else:
            _logger.debug("unknown message type: %s", msg_type)
            self._send(
                encode_error(
                    self._drone_id,
                    self._session_id,
                    self._next_seq(),
                    code="UNSUPPORTED_MESSAGE",
                    message=f"unsupported message type: {msg_type}",
                )
            )

    # ------------------------------------------------------------------
    # Message handlers
    # ------------------------------------------------------------------

    def _handle_heartbeat(self, session_id: str) -> None:
        """Respond to phone heartbeat."""
        self._phone_heard = True
        self._lease.update_heartbeat(session_id)
        self._send(
            encode_heartbeat_response(
                self._drone_id,
                self._session_id,
                self._next_seq(),
            )
        )

    def _handle_control_acquire(self, session_id: str, sequence: int) -> None:
        """Process a control_acquire request."""
        self._send_command_ack(session_id, sequence)
        if self._lease.acquire(session_id):
            _logger.info("control acquired by %s", session_id[:8])
            self._send(
                encode_command_result(
                    self._drone_id,
                    self._session_id,
                    self._next_seq(),
                    request_session_id=session_id,
                    request_sequence=sequence,
                    success=True,
                    message="control acquired",
                )
            )
        else:
            holder = self._lease.holder or "unknown"
            _logger.info("control_acquire denied for %s (held by %s)", session_id[:8], holder[:8])
            self._send(
                encode_command_result(
                    self._drone_id,
                    self._session_id,
                    self._next_seq(),
                    request_session_id=session_id,
                    request_sequence=sequence,
                    success=False,
                    message=f"control held by another session",
                )
            )

    def _handle_control_release(self, session_id: str, sequence: int) -> None:
        """Release control for *session_id*."""
        holder = self._lease.holder
        release_allowed = holder is None or holder == session_id
        self._send_command_ack(session_id, sequence)
        if release_allowed:
            self._lease.release(session_id)
            self._publish_zero_velocity()
            _logger.info("control released by %s", session_id[:8])
        self._send_action_result(
            session_id,
            sequence,
            release_allowed,
            "control released" if release_allowed else "control lease held by another session",
        )

    def _handle_action(self, session_id: str, sequence: int, data: dict) -> None:
        """Handle a discrete action (arm, takeoff, land, etc.)."""
        action = data.get("action", "")
        params = {k: v for k, v in data.items() if k != "action"}

        ack_ok, immediate_result = self._commands.execute_async(
            session_id,
            sequence,
            action,
            params,
            lambda success, message: self._send_action_result(
                session_id, sequence, success, message
            ),
        )

        if ack_ok:
            self._send_command_ack(session_id, sequence)

        # Validation failures and cached results can complete immediately.
        # Service-backed commands return through the async completion callback.
        if immediate_result is not None:
            result_ok, message = immediate_result
            self._send_action_result(session_id, sequence, result_ok, message)

        _logger.info(
            "action %s seq=%d → ack=%s pending=%s",
            action, sequence, ack_ok, immediate_result is None,
        )

    def _handle_velocity_body(self, session_id: str, sequence: int, data: dict) -> None:
        """Validate and publish a velocity_body command to /drone/cmd_vel."""
        # Must hold the control lease.
        if not self._lease.is_held_by(session_id):
            return

        # Android creates a new session and restarts its sequence counter when
        # its UDP service restarts.  Sequence ordering is therefore per session.
        if session_id != self._last_velocity_session:
            self._last_velocity_session = session_id
            self._last_velocity_seq = -1

        # Monotonically increasing sequence (ignore stale / out-of-order).
        if sequence <= self._last_velocity_seq:
            return

        # Extract and validate values.
        forward = float(data.get("forward_m_s", 0.0))
        right = float(data.get("right_m_s", 0.0))
        up = float(data.get("up_m_s", 0.0))
        yaw_cw = float(data.get("yaw_clockwise_rad_s", 0.0))

        if not validate_velocity((forward, right, up, yaw_cw)):
            _logger.warning("invalid velocity values: %s", (forward, right, up, yaw_cw))
            return

        # Clamp.
        forward, right, up, yaw_cw = clamp_velocity(
            forward, right, up, yaw_cw,
            max_forward=self._max_forward,
            max_right=self._max_right,
            max_up=self._max_up,
            max_yaw=self._max_yaw,
        )

        # Convert to ROS FLU.
        x, y, z, yaw_ros = velocity_to_ros(forward, right, up, yaw_cw)

        # Publish.
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = x
        msg.twist.linear.y = y
        msg.twist.linear.z = z
        msg.twist.angular.z = yaw_ros
        self._cmd_pub.publish(msg)

        self._last_velocity_seq = sequence
        self._last_velocity_time = time.monotonic()

    def _send_command_ack(self, session_id: str, sequence: int) -> None:
        self._send(
            encode_command_ack(
                self._drone_id,
                self._session_id,
                self._next_seq(),
                request_session_id=session_id,
                request_sequence=sequence,
            )
        )

    def _send_action_result(
        self, session_id: str, sequence: int, success: bool, message: str
    ) -> None:
        self._send(
            encode_command_result(
                self._drone_id,
                self._session_id,
                self._next_seq(),
                request_session_id=session_id,
                request_sequence=sequence,
                success=success,
                message=message,
            )
        )

    # ------------------------------------------------------------------
    # Velocity helpers
    # ------------------------------------------------------------------

    def _publish_zero_velocity(self) -> None:
        """Publish a zero TwistStamped on /drone/cmd_vel."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self._cmd_pub.publish(msg)

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._publish_zero_velocity()
        if self._lease.is_active():
            self._lease.release(self._lease.holder or "")
        self._transport.close()
        super().destroy_node()
