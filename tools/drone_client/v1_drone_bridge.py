"""ROS 2 vehicle agent for UDP Control Protocol V1.

Only this node maps V1 datagrams to the existing `/drone/*` ROS services and
velocity topic.  UDP reception is isolated from ROS callbacks; all state and
ROS work remains on the rclpy executor thread.
"""

from __future__ import annotations

from collections import OrderedDict
import json
import logging
import queue
import socket
import threading
import time
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node

from .telemetry_reporter import TelemetryReporter
from .udp_transport import UdpTransport
from .v1_agent_state import V1AgentState
from .v1_command_executor import Result, V1CommandExecutor
from .v1_readiness import stable_airborne_ready
from .v1_contract import (
    WINDOW_VALID_FOR_MS,
    clamp_velocity,
    encode_battery,
    encode_command_ack,
    encode_command_result,
    encode_control_window,
    encode_error,
    encode_heartbeat_response,
    encode_hello,
    encode_telemetry,
    encode_vehicle_state,
    parse_message,
    validate_message,
    velocity_to_ros,
)

_LOG = logging.getLogger("drone_client.v1_bridge")
_IMMEDIATE_CACHE_TTL_S = 60.0
_IMMEDIATE_CACHE_MAX = 256


class V1DroneBridge(Node):
    def __init__(self, config: dict[str, Any]) -> None:
        cfg = config.get("drone_client", config)
        super().__init__("drone_control_v1_agent")

        self._drone_id = str(cfg.get("drone_id", "px4-drone-01"))
        self._hub_host = str(cfg.get("hub_host", "127.0.0.1"))
        self._hub_port = int(cfg.get("hub_port", 8081))
        self._hub_ip = socket.gethostbyname(self._hub_host)
        self._local_port = int(cfg.get("local_port", 0))
        self._hello_interval_s = float(cfg.get("hello_interval_s", 1.0))
        self._state_rate_hz = float(cfg.get("state_rate_hz", 5.0))
        self._telemetry_rate_hz = float(cfg.get("telemetry_rate_hz", 10.0))
        self._battery_rate_hz = float(cfg.get("battery_rate_hz", 1.0))
        self._ssh_port = int(cfg.get("ssh_port", 22))
        self._vehicle = str(cfg.get("vehicle", "PX4"))
        self._hostname = str(cfg.get("hostname", socket.gethostname()))
        self._max_forward = float(cfg.get("max_forward_m_s", 3.0))
        self._max_right = float(cfg.get("max_right_m_s", 3.0))
        self._max_up = float(cfg.get("max_up_m_s", 1.0))
        self._max_yaw = float(cfg.get("max_yaw_rate_rad_s", 1.5))
        self._takeoff_min = float(cfg.get("takeoff_min_relative_altitude_m", 0.5))
        self._takeoff_max = float(cfg.get("takeoff_max_relative_altitude_m", 20.0))
        self._capabilities = list(cfg.get("capabilities", [
            "arm", "disarm", "takeoff", "land", "velocity_control_start",
            "velocity_control_stop", "velocity_body", "goto",
        ]))
        self._validate_config()

        self._agent = V1AgentState()
        self._sequence = 0
        self._last_hello_at = 0.0
        self._airborne_stable_since: float | None = None
        self._immediate_results: OrderedDict[str, tuple[str, Result, float, str | None]] = OrderedDict()

        self._telemetry = TelemetryReporter(self)
        self._telemetry.start()
        self._cmd_pub = self.create_publisher(TwistStamped, "/drone/cmd_vel", 10)
        # YOPO goal topic; a V1 "goto" action is published here.
        self._goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        self._commands = V1CommandExecutor(
            self, self._telemetry, velocity_ready=self._velocity_ready,
            velocity_active=lambda: self._agent.velocity_control_active,
            set_velocity_active=self._agent.set_velocity_control_active,
            publish_zero_velocity=self._publish_zero_velocity,
            publish_goal=self._publish_goal,
        )

        self._transport = UdpTransport(self._hub_ip, self._hub_port, self._local_port)
        self._transport.start()
        self._incoming: queue.Queue[tuple[bytes, tuple[str, int]]] = queue.Queue(maxsize=256)
        self._recv_thread = threading.Thread(target=self._receive_loop, name="v1-agent-udp", daemon=True)
        self._recv_thread.start()

        self._hello_timer = self.create_timer(self._hello_interval_s, self._send_hello)
        self._window_timer = self.create_timer(0.1, self._issue_window)
        self._state_timer = self.create_timer(1.0 / self._state_rate_hz, self._send_vehicle_state)
        self._telemetry_timer = self.create_timer(1.0 / self._telemetry_rate_hz, self._send_telemetry)
        self._battery_timer = self.create_timer(1.0 / self._battery_rate_hz, self._send_battery)
        self._watchdog_timer = self.create_timer(0.02, self._watchdog)
        self._incoming_timer = self.create_timer(0.02, self._drain_incoming)
        self._send_hello()
        self._issue_window()
        self.get_logger().info(
            f"UDP Control Protocol V1 agent started: drone_id={self._drone_id} "
            f"session={self._agent.session_id[:8]} hub={self._hub_ip}:{self._hub_port}"
        )

    def _validate_config(self) -> None:
        if not (0.5 <= self._takeoff_min <= self._takeoff_max <= 20.0):
            raise ValueError("takeoff altitude limits must satisfy 0.5 <= min <= max <= 20")
        if not all(0.0 < value < 1000.0 for value in (self._max_forward, self._max_right, self._max_up, self._max_yaw)):
            raise ValueError("velocity limits must be finite and within (0, 1000)")

    def _next_sequence(self) -> int:
        self._sequence += 1
        return self._sequence

    def _send(self, wire: bytes) -> None:
        self._transport.send(wire)

    def _limits(self) -> dict[str, Any]:
        return {
            "takeoff_relative_altitude_m": {"min": self._takeoff_min, "max": self._takeoff_max}
            if "takeoff" in self._capabilities else None,
            "velocity_body": {
                "max_forward_m_s": self._max_forward, "max_right_m_s": self._max_right,
                "max_up_m_s": self._max_up, "max_yaw_rate_rad_s": self._max_yaw,
                "timeout_ms": WINDOW_VALID_FOR_MS,
            } if "velocity_body" in self._capabilities else None,
        }

    def _send_hello(self) -> None:
        now = time.monotonic()
        if now - self._last_hello_at < self._hello_interval_s:
            return
        self._last_hello_at = now
        self._send(encode_hello(
            self._drone_id, self._agent.session_id, self._next_sequence(), vehicle=self._vehicle,
            hostname=self._hostname, capabilities=self._capabilities, limits=self._limits(), ssh_port=self._ssh_port,
        ))

    def _issue_window(self) -> None:
        window_id = self._agent.issue_window()
        self._send(encode_control_window(self._drone_id, self._agent.session_id, self._next_sequence(), window_id))

    def _send_vehicle_state(self) -> None:
        data = self._telemetry.get_v1_vehicle_state(
            velocity_control_active=self._agent.velocity_control_active,
            velocity_control_ready=self._velocity_ready(),
        )
        self._send(encode_vehicle_state(self._drone_id, self._agent.session_id, self._next_sequence(), data))

    def _send_telemetry(self) -> None:
        data = self._telemetry.get_v1_telemetry()
        if data is not None:
            self._send(encode_telemetry(self._drone_id, self._agent.session_id, self._next_sequence(), data))

    def _send_battery(self) -> None:
        data = self._telemetry.get_v1_battery()
        if data is not None:
            try:
                self._send(encode_battery(self._drone_id, self._agent.session_id, self._next_sequence(), data))
            except ValueError as exc:
                # Telemetry is observational.  A bad driver sample must not
                # terminate the V1 control/lease/watchdog node.
                _LOG.warning("dropped invalid battery telemetry: %s", exc)

    def _receive_loop(self) -> None:
        while rclpy.ok():
            received = self._transport.recv_with_addr(timeout=0.1)
            if received is None:
                continue
            raw, peer = received
            if peer[0] != self._hub_ip or peer[1] != self._hub_port:
                _LOG.warning("ignored datagram from unconfigured peer %s:%d", *peer)
                continue
            try:
                self._incoming.put_nowait((raw, peer))
            except queue.Full:
                _LOG.warning("incoming V1 queue full; dropping datagram")

    def _drain_incoming(self) -> None:
        # Bound one executor turn so continuous UDP traffic cannot starve the watchdog.
        for _ in range(32):
            try:
                raw, peer = self._incoming.get_nowait()
            except queue.Empty:
                return
            self._dispatch(raw, peer)

    def _dispatch(self, raw: bytes, _peer: tuple[str, int]) -> None:
        message, parse_error = parse_message(raw)
        if message is None:
            _LOG.debug("dropped unparsable UDP packet: %s", parse_error)
            return
        valid, reason = validate_message(message)
        if not valid:
            self._send_correlated_error(message, "BAD_MESSAGE", reason)
            return
        if message["drone_id"] != self._drone_id:
            self._send_correlated_error(message, "TARGET_MISMATCH", "drone_id does not match this agent")
            return
        kind = message["type"]
        if kind not in {"heartbeat", "control_acquire", "control_release", "action", "velocity_body"}:
            self._send_correlated_error(message, "UNSUPPORTED_MESSAGE", f"{kind} is not valid hub-to-agent traffic")
            return
        if kind == "heartbeat":
            self._handle_heartbeat(message)
        elif kind == "control_acquire":
            self._handle_acquire(message)
        elif kind == "control_release":
            self._handle_release(message)
        elif kind == "action":
            self._handle_action(message)
        else:
            self._handle_velocity(message)

    def _handle_heartbeat(self, message: dict[str, Any]) -> None:
        data, sender, sequence = message["data"], message["session_id"], message["sequence"]
        target_error = self._agent.validate_target_and_window(data["target_session_id"], data["window_id"])
        renewed = False if target_error else self._agent.heartbeat(
            sender, sequence, data["target_session_id"], data["window_id"], data["lease_id"],
        )
        self._send(encode_heartbeat_response(
            self._drone_id, self._agent.session_id, self._next_sequence(), request_session_id=sender,
            request_sequence=sequence, lease_active=renewed,
        ))

    def _handle_acquire(self, message: dict[str, Any]) -> None:
        cached = self._cached_immediate(message)
        if cached is not None:
            self._send_discrete_response(message, *cached)
            return
        data = message["data"]
        status, code, lease_id = self._agent.acquire(message["session_id"], data["target_session_id"], data["window_id"])
        result: Result = (status, code, "control lease acquired" if status == "accepted" else "control lease request rejected")
        self._store_immediate(message, result, lease_id)
        self._send_discrete_response(message, result, lease_id)

    def _handle_release(self, message: dict[str, Any]) -> None:
        cached = self._cached_immediate(message)
        if cached is not None:
            self._send_discrete_response(message, *cached)
            return
        data = message["data"]
        status, code = self._agent.release(
            message["session_id"], data["target_session_id"], data["window_id"], data["lease_id"],
        )
        if status == "accepted":
            self._publish_zero_velocity()
        result: Result = (status, code, "control lease released" if status == "accepted" else "control release rejected")
        self._store_immediate(message, result, None)
        self._send_discrete_response(message, result, None)

    def _handle_action(self, message: dict[str, Any]) -> None:
        cached = self._cached_immediate(message)
        if cached is not None:
            self._send_discrete_response(message, *cached)
            return
        data = message["data"]
        auth = self._agent.authorize_lease(
            message["session_id"], data["target_session_id"], data["window_id"], data["lease_id"],
        )
        if auth is not None:
            result: Result = ("rejected", auth, "control authorization rejected")
            self._store_immediate(message, result, None)
            self._send_discrete_response(message, result, None)
            return
        if data["action"] not in self._capabilities:
            result = ("rejected", "UNSUPPORTED_ACTION", "action is not declared by this agent")
            self._store_immediate(message, result, None)
            self._send_discrete_response(message, result, None)
            return
        if data["action"] == "takeoff" and not self._takeoff_min <= data["relative_altitude_m"] <= self._takeoff_max:
            result = ("rejected", "OUT_OF_RANGE", "takeoff altitude exceeds agent limits")
            self._store_immediate(message, result, None)
            self._send_discrete_response(message, result, None)
            return
        ack, immediate = self._commands.execute_async(
            message["session_id"], message["sequence"], data,
            lambda result: self._finish_action(message, data["action"], result),
        )
        if ack:
            self._send_ack(message)
        if immediate is not None:
            self._finish_action(message, data["action"], immediate)

    def _finish_action(self, message: dict[str, Any], action: str, result: Result) -> None:
        if action == "takeoff" and result[0] == "accepted":
            self._airborne_stable_since = None
        if action == "land" and result[0] in {"accepted", "already_satisfied"}:
            self._airborne_stable_since = None
        if action == "reboot" and result[0] == "accepted":
            # FC reboot invalidates the operational context. Keep the agent
            # alive to report reconnect state, but require a fresh lease.
            self._publish_zero_velocity()
            self._agent.invalidate_control()
        self._send_result(message, result)

    def _handle_velocity(self, message: dict[str, Any]) -> None:
        data = message["data"]
        error = self._agent.accept_velocity(
            message["session_id"], message["sequence"], data["target_session_id"], data["window_id"], data["lease_id"],
        )
        if error is not None:
            return  # velocity is intentionally unacknowledged and rate-limited by silence
        forward, right, up, yaw = clamp_velocity(
            float(data["forward_m_s"]), float(data["right_m_s"]), float(data["up_m_s"]),
            float(data["yaw_clockwise_rad_s"]), max_forward=self._max_forward, max_right=self._max_right,
            max_up=self._max_up, max_yaw=self._max_yaw,
        )
        x, y, z, yaw_ros = velocity_to_ros(forward, right, up, yaw)
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.twist.linear.x, command.twist.linear.y = x, y
        command.twist.linear.z, command.twist.angular.z = z, yaw_ros
        self._cmd_pub.publish(command)

    def _watchdog(self) -> None:
        lease_expired, velocity_expired = self._agent.watchdog_expired()
        if lease_expired or velocity_expired:
            self._publish_zero_velocity()

    def _velocity_ready(self) -> bool:
        """Require a fresh, stable airborne state before manual velocity control.

        Requested takeoff altitude remains a trajectory goal and acceptance
        criterion.  It is deliberately not a control authorization boundary:
        real vehicles can settle a little above or below it because of sensor
        and controller tolerances.
        """
        ready, self._airborne_stable_since = stable_airborne_ready(
            state_is_fresh=self._telemetry.state_is_fresh,
            armed=self._telemetry.armed,
            in_air=self._telemetry.in_air,
            failsafe=self._telemetry.failsafe,
            vertical_speed_enu_m_s=self._telemetry.vertical_speed_enu_m_s,
            stable_since=self._airborne_stable_since,
            now=time.monotonic(),
        )
        return ready

    def _send_ack(self, request: dict[str, Any]) -> None:
        self._send(encode_command_ack(
            self._drone_id, self._agent.session_id, self._next_sequence(),
            request_session_id=request["session_id"], request_sequence=request["sequence"],
        ))

    def _send_result(self, request: dict[str, Any], result: Result, lease_id: str | None = None) -> None:
        status, code, text = result
        self._send(encode_command_result(
            self._drone_id, self._agent.session_id, self._next_sequence(),
            request_session_id=request["session_id"], request_sequence=request["sequence"],
            status=status, code=code, message=text, lease_id=lease_id,
        ))

    def _send_discrete_response(self, request: dict[str, Any], result: Result, lease_id: str | None) -> None:
        self._send_ack(request)
        self._send_result(request, result, lease_id)

    def _send_correlated_error(self, message: dict[str, Any], code: str, text: str) -> None:
        session, sequence = message.get("session_id"), message.get("sequence")
        if not isinstance(session, str) or not isinstance(sequence, int):
            return
        try:
            self._send(encode_error(
                self._drone_id, self._agent.session_id, self._next_sequence(), code=code, message=text,
                request_session_id=session, request_sequence=sequence,
            ))
        except ValueError:
            return

    @staticmethod
    def _request_key(message: dict[str, Any]) -> str:
        return f"{message['session_id']}:{message['sequence']}"

    @staticmethod
    def _fingerprint(message: dict[str, Any]) -> str:
        return json.dumps(message, sort_keys=True, separators=(",", ":"), allow_nan=False)

    def _cached_immediate(self, message: dict[str, Any]) -> tuple[Result, str | None] | None:
        item = self._immediate_results.get(self._request_key(message))
        if item is None:
            return None
        fingerprint, result, stored_at, lease_id = item
        if fingerprint != self._fingerprint(message):
            return ("rejected", "REQUEST_CONFLICT", "request sequence has different content"), None
        if time.monotonic() - stored_at > _IMMEDIATE_CACHE_TTL_S:
            del self._immediate_results[self._request_key(message)]
            return None
        return result, lease_id

    def _store_immediate(self, message: dict[str, Any], result: Result, lease_id: str | None) -> None:
        self._immediate_results[self._request_key(message)] = (
            self._fingerprint(message), result, time.monotonic(), lease_id
        )
        while len(self._immediate_results) > _IMMEDIATE_CACHE_MAX:
            self._immediate_results.popitem(last=False)

    def _publish_zero_velocity(self) -> None:
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        self._cmd_pub.publish(command)

    def _publish_goal(self, x_m: float, y_m: float, z_m: float) -> None:
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = "world"
        goal.pose.position.x = float(x_m)
        goal.pose.position.y = float(y_m)
        goal.pose.position.z = float(z_m)
        goal.pose.orientation.w = 1.0
        self._goal_pub.publish(goal)

    def destroy_node(self) -> bool:
        # Ctrl-C can make the ROS context invalid before ``rclpy.spin``
        # returns.  Closing the UDP transport must still be clean in that
        # case; publishing to an invalid context only masks the shutdown.
        if rclpy.ok():
            try:
                self._publish_zero_velocity()
            except Exception as exc:  # ROS may invalidate this publisher during SIGINT.
                _LOG.debug("unable to publish final zero velocity during shutdown: %s", exc)
        self._agent.set_velocity_control_active(False)
        self._transport.close()
        return super().destroy_node()
