"""ROS 1 vehicle agent for UDP Control Protocol v2.1.

``V2AgentCore`` holds the transport-free, ROS-timer-free protocol state machine
so unit tests can drive it deterministically with a fake clock and mock
executor, while ``DroneV2Bridge`` wires it to ``UdpTransport``, ``rospy`` timers
and ``RosCommandExecutor``.
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
import socket
import threading
import time
from typing import Any, Callable

import rospy

from . import contract
from .authority import DedupCache, LeaseBook, WindowBook
from .telemetry_reporter import TelemetryReporter
from .udp_transport import UdpTransport
from .v1_readiness import stable_airborne_ready
from .v2_executor import RosCommandExecutor
from .v2_tasks import DEFAULT_TASK_TIMEOUT_S, GotoTask

_LOG = logging.getLogger("drone_client.v2_bridge")

HEARTBEAT_SILENCE_BEFORE_REHELLO_S = 3.0
ERROR_REPEAT_INTERVAL_S = 5.0
VELOCITY_ERROR_REPEAT_S = 1.0
EVENT_REPEAT_INTERVAL_S = 1.0
RESERVED_ACTIONS = ("abort", "land")


@dataclass
class PendingDiscrete:
    key: tuple[str, str]
    request_id: str
    action: str
    deadline: float
    started_at: float
    target_altitude_m: float = 0.0
    timeout_s: float = 8.0
    service_confirmed: bool = False
    superseded: bool = False
    saw_takeoff_mode: bool = False


class V2AgentCore:
    """Protocol v2.1 state machine decoupled from sockets and ROS timers."""

    def __init__(
        self,
        config: dict[str, Any],
        telemetry: Any,
        executor: Any,
        *,
        now_fn: Callable[[], float] = time.monotonic,
        wall_ms_fn: Callable[[], int] | None = None,
    ) -> None:
        cfg = config.get("drone_client", config)
        self._now_fn = now_fn
        self._wall_ms_fn = wall_ms_fn or (lambda: int(time.time() * 1000))
        self.telemetry = telemetry
        self.executor = executor

        self.drone_id = str(cfg.get("drone_id", "px4-drone-01"))
        self.hub_host = str(cfg.get("hub_host", "127.0.0.1"))
        self.hub_port = int(cfg.get("hub_port", 8081))
        self.hub_addr = self._resolve_host(self.hub_host)
        self.local_port = int(cfg.get("local_port", 8090))

        vehicle = cfg.get("vehicle") if isinstance(cfg.get("vehicle"), dict) else {}
        self.vehicle_model = str(vehicle.get("model", cfg.get("vehicle_model", "PX4")))[:32]
        self.vehicle_firmware = str(vehicle.get("firmware", cfg.get("vehicle_firmware", "px4-1.14")))[:32]
        self.vehicle_serial = vehicle.get("serial", cfg.get("vehicle_serial"))
        self.hostname = str(cfg.get("hostname", socket.gethostname()))[:64]

        rates = cfg.get("rates") if isinstance(cfg.get("rates"), dict) else {}
        self.hello_hz = float(rates.get("hello_hz", 1.0 / float(cfg.get("hello_interval_s", 1.0))))
        self.state_hz = min(10.0, float(rates.get("state_hz", cfg.get("state_rate_hz", 10.0))))

        timing = cfg.get("timing") if isinstance(cfg.get("timing"), dict) else {}
        self.window_ms = int(timing.get("window_ms", 300))
        self.window_period_ms = int(timing.get("window_period_ms", 100))
        self.lease_ttl_ms = int(timing.get("lease_ttl_ms", 3000))
        if not (100 <= self.window_ms <= 1000 and 20 <= self.window_period_ms < self.window_ms):
            raise ValueError("invalid timing bounds for window_period_ms / window_ms")
        if not (500 <= self.lease_ttl_ms <= 10000):
            raise ValueError("lease_ttl_ms must be within [500, 10000]")

        caps_cfg = cfg.get("capabilities") if isinstance(cfg.get("capabilities"), dict) else {}
        takeoff_cfg = (caps_cfg.get("takeoff") or {}).get("relative_altitude_m") or {}
        vel_cfg = caps_cfg.get("velocity") or {}
        goto_cfg = caps_cfg.get("goto") or {}

        self.takeoff_min_m = float(takeoff_cfg.get("min", cfg.get("takeoff_min_relative_altitude_m", 0.5)))
        self.takeoff_max_m = float(takeoff_cfg.get("max", cfg.get("takeoff_max_relative_altitude_m", 20.0)))
        self.max_forward_m_s = float(vel_cfg.get("max_forward_m_s", cfg.get("max_forward_m_s", 3.0)))
        self.max_right_m_s = float(vel_cfg.get("max_right_m_s", cfg.get("max_right_m_s", 3.0)))
        self.max_up_m_s = float(vel_cfg.get("max_up_m_s", cfg.get("max_up_m_s", 1.0)))
        default_yaw_deg_s = math.degrees(float(cfg.get("max_yaw_rate_rad_s", 1.5)))
        self.max_yaw_rate_deg_s = float(vel_cfg.get("max_yaw_rate_deg_s", round(default_yaw_deg_s, 1)))

        self.action_timeouts_ms: dict[str, int] = {}
        for cap_name in ("arm", "disarm", "takeoff", "land", "velocity", "abort"):
            cap_entry = caps_cfg.get(cap_name)
            if isinstance(cap_entry, dict) and cap_entry.get("timeout_ms") is not None:
                self.action_timeouts_ms[cap_name] = int(cap_entry["timeout_ms"])

        self.goto_enabled = "goto" in caps_cfg or bool(cfg.get("enable_goto", True))
        self.goto_frames = list(goto_cfg.get("frames", ["wgs84", "enu"]))
        self.goto_max_distance_m = float(goto_cfg.get("max_distance_m", 500.0))
        self.goto_max_speed_m_s = float(goto_cfg.get("max_speed_m_s", 5.0))
        self.goto_acceptance_radius_m = float(goto_cfg.get("acceptance_radius_m", 1.0))
        goto_alt_cfg = goto_cfg.get("relative_altitude_m")
        self.goto_alt_min_m: float | None = (
            float(goto_alt_cfg["min"])
            if isinstance(goto_alt_cfg, dict) and "min" in goto_alt_cfg
            else None
        )
        self.goto_alt_max_m: float | None = (
            float(goto_alt_cfg["max"])
            if isinstance(goto_alt_cfg, dict) and "max" in goto_alt_cfg
            else None
        )
        if (self.goto_alt_min_m is None) != (self.goto_alt_max_m is None):
            raise ValueError("capabilities.goto.relative_altitude_m requires both min and max")

        reports_cfg = cfg.get("reports", ["facts", "pose", "battery", "gps", "home", "task"])
        self.reports = tuple(str(r) for r in reports_cfg)
        self.events_enabled = bool(cfg.get("events", True))
        self.discrete_timeout_s = float(cfg.get("discrete_timeout_s", 8.0))
        self.task_timeout_s = float(cfg.get("task_timeout_s", DEFAULT_TASK_TIMEOUT_S))

        self.session_id = contract.new_session_id()
        self.sequence = 0
        self.windows = WindowBook(self.window_period_ms / 1000.0, self.window_ms / 1000.0)
        self.lease = LeaseBook(self.lease_ttl_ms / 1000.0)
        self.dedup = DedupCache()

        self._outbox: list[bytes] = []
        self._hello_confirmed = False
        self._last_heartbeat = -1e9
        self._next_hello = 0.0
        self._next_state = 0.0
        self._started = False
        self._lease_lost_reported = False
        self._control_active = False
        self._last_velocity_sample: float | None = None
        self._airborne_stable_since: float | None = None
        self._pending_discrete: PendingDiscrete | None = None
        self.task: GotoTask | None = None
        self._task_key: tuple[str, str] | None = None
        self._next_task_tick = 0.0

        self._error_marks: dict[str, float] = {}
        self._event_marks: dict[str, float] = {}
        self._event_counter = 0

        self._prev_armed: bool | None = None
        self._prev_gps_ok: bool | None = None
        self._prev_failsafe: bool | None = None

        # Validate generated hello once at startup so invalid config fails fast.
        contract.check_schema(
            contract.build("hello", self.drone_id, self.session_id, 1, 0, self.hello_data())
        )
        contract.check_semantics(
            contract.build("hello", self.drone_id, self.session_id, 1, 0, self.hello_data())
        )

    @staticmethod
    def _resolve_host(host: str) -> str:
        try:
            return socket.gethostbyname(host)
        except OSError:
            return host

    def _discrete_timeout_s(self, action: str) -> float:
        if action in self.action_timeouts_ms:
            return self.action_timeouts_ms[action] / 1000.0
        return self.discrete_timeout_s

    def capabilities(self) -> dict[str, Any]:
        caps: dict[str, Any] = {
            "arm": {},
            "disarm": {},
            "takeoff": {
                "relative_altitude_m": {"min": self.takeoff_min_m, "max": self.takeoff_max_m},
            },
            "land": {},
            "velocity": {
                "max_forward_m_s": self.max_forward_m_s,
                "max_right_m_s": self.max_right_m_s,
                "max_up_m_s": self.max_up_m_s,
                "max_yaw_rate_deg_s": self.max_yaw_rate_deg_s,
            },
            "abort": {},
        }
        for name, timeout_ms in self.action_timeouts_ms.items():
            if name in caps:
                caps[name]["timeout_ms"] = timeout_ms
        if self.goto_enabled:
            goto_cap: dict[str, Any] = {
                "frames": list(self.goto_frames),
                "max_distance_m": self.goto_max_distance_m,
                "max_speed_m_s": self.goto_max_speed_m_s,
                "acceptance_radius_m": self.goto_acceptance_radius_m,
            }
            if self.goto_alt_min_m is not None and self.goto_alt_max_m is not None:
                goto_cap["relative_altitude_m"] = {
                    "min": self.goto_alt_min_m,
                    "max": self.goto_alt_max_m,
                }
            caps["goto"] = goto_cap
        return caps

    def hello_data(self) -> dict[str, Any]:
        vehicle: dict[str, Any] = {
            "model": self.vehicle_model,
            "firmware": self.vehicle_firmware,
        }
        if self.vehicle_serial:
            vehicle["serial"] = str(self.vehicle_serial)[:32]
        return {
            "role": "vehicle_agent",
            "vehicle": vehicle,
            "hostname": self.hostname,
            "capabilities": self.capabilities(),
            "reports": list(self.reports),
            "events": self.events_enabled,
            "timing": {
                "window_ms": self.window_ms,
                "window_period_ms": self.window_period_ms,
                "lease_ttl_ms": self.lease_ttl_ms,
            },
        }

    # ------------------------------------------------------------------ lifecycle

    def start(self, now: float | None = None) -> list[bytes]:
        now = self._now_fn() if now is None else now
        self._started = True
        self._next_hello = now + 1.0 / max(self.hello_hz, 0.1)
        self._emit("hello", self.hello_data(), now)
        self._emit("window", self.windows.issue(now), now)
        return self.take_outbox()

    def shutdown(self, reason: str = "shutdown", now: float | None = None) -> list[bytes]:
        now = self._now_fn() if now is None else now
        if self._control_active or self.task is not None:
            self._stop_motion(now, cancel_task=True, reason="agent shutting down")
        self._emit("bye", {"reason": reason}, now)
        return self.take_outbox()

    def take_outbox(self) -> list[bytes]:
        outbox, self._outbox = self._outbox, []
        return outbox

    def tick(self, now: float | None = None) -> list[bytes]:
        now = self._now_fn() if now is None else now
        if hasattr(self.executor, "drain_completions"):
            self.executor.drain_completions()
        snap = self.telemetry.snapshot(now)
        self._observe_edges(snap, now)
        self._watch_lease(now)
        self._watch_velocity(now)
        self._update_pending_discrete(snap, now)
        self._update_task(snap, now)
        self._emit_due(snap, now)
        return self.take_outbox()

    # ------------------------------------------------------------------ inbound

    def handle_datagram(
        self, raw: bytes, peer: tuple[str, int], now: float | None = None
    ) -> list[bytes]:
        now = self._now_fn() if now is None else now
        ok, layer, reason, message = contract.classify(raw)
        if not ok:
            self._on_invalid(raw, layer, reason, now)
            return self.take_outbox()
        assert message is not None
        if message["type"] == "error":
            # B701: never reply to an error with an error.
            _LOG.info("hub error %s: %s", message["data"]["code"], message["data"]["message"])
            return self.take_outbox()
        if not self._peer_allowed(peer):
            _LOG.warning("ignoring datagram from unexpected peer %s:%s", peer[0], peer[1])
            return self.take_outbox()

        kind = message["type"]
        if kind == "heartbeat":
            self._on_heartbeat(message, now)
        elif kind == "authority":
            self._handle_request(message, now, authority=True)
        elif kind == "command":
            self._handle_request(message, now, authority=False)
        elif kind == "velocity":
            self._on_velocity(message, now)
        else:
            self._send_error("UNSUPPORTED_MESSAGE", f"hub must not send {kind}", None, now)
        return self.take_outbox()

    def _peer_allowed(self, peer: tuple[str, int]) -> bool:
        if self.hub_addr in ("", "0.0.0.0", "::"):
            return True
        return peer[0] == self.hub_addr and peer[1] == self.hub_port

    def _on_invalid(self, raw: bytes, layer: str | None, reason: str, now: float) -> None:
        if layer == "wire":
            _LOG.debug("dropped undecodable datagram: %s", reason)
            return
        loose = _loose_json(raw)
        if isinstance(loose, dict) and loose.get("type") == "error":
            return
        if isinstance(loose, dict) and loose.get("version") not in (None, contract.WIRE_VERSION):
            self._send_error(
                "UNSUPPORTED_VERSION",
                f"wire version {loose.get('version')!r} is not accepted",
                None,
                now,
            )
            return
        self._send_error("BAD_MESSAGE", reason, None, now)

    def _on_heartbeat(self, message: dict[str, Any], now: float) -> None:
        data = message["data"]
        if data["target_session_id"] != self.session_id:
            self._send_error("SESSION_MISMATCH", "heartbeat is addressed to another session", None, now)
            return
        was_confirmed = self._hello_confirmed
        self._hello_confirmed = True
        self._last_heartbeat = now
        if not was_confirmed:
            self._emit_event("HELLO_ACCEPTED", now)
        lease_id = data["lease_id"]
        if lease_id is None:
            return
        if self.lease.lease_id == lease_id:
            self.lease.renew(lease_id, now)

    def _on_velocity(self, message: dict[str, Any], now: float) -> None:
        data = message["data"]
        if data["target_session_id"] != self.session_id:
            return
        if not self.windows.is_valid(data["window_id"], now):
            return  # B203
        if not self.lease.valid(now) or data["lease_id"] != self.lease.lease_id:
            return  # B509
        if not self._control_active:
            return  # B509

        checks = (
            ("forward_m_s", self.max_forward_m_s),
            ("right_m_s", self.max_right_m_s),
            ("up_m_s", self.max_up_m_s),
            ("yaw_rate_deg_s", self.max_yaw_rate_deg_s),
        )
        for field_name, limit in checks:
            if abs(float(data[field_name])) > limit + 1e-9:
                self._send_error(
                    "OUT_OF_RANGE",
                    f"{field_name} exceeds {limit:.2f}",
                    None,
                    now,
                    min_interval=VELOCITY_ERROR_REPEAT_S,
                )
                return  # B417: reject whole sample, never clamp

        self._last_velocity_sample = now
        self.executor.publish_velocity(
            float(data["forward_m_s"]),
            -float(data["right_m_s"]),
            float(data["up_m_s"]),
            -math.radians(float(data["yaw_rate_deg_s"])),
            frame_id="base_link",
        )

    # ------------------------------------------------------------------ requests

    def _handle_request(self, message: dict[str, Any], now: float, *, authority: bool) -> None:
        data = message["data"]
        request_id = data["id"]
        if data["target_session_id"] != self.session_id:
            self._send_error(
                "SESSION_MISMATCH",
                "request is addressed to another session",
                request_id,
                now,
            )
            return

        key = (message["session_id"], request_id)
        fingerprint = self.dedup.fingerprint(data)
        entry = self.dedup.lookup(key, now)
        if entry is not None:
            if entry.fingerprint != fingerprint:
                self._emit("result", contract.result_data(
                    request_id, "rejected", "REQUEST_CONFLICT", "same id, different payload"
                ), now)
                return
            if entry.acked:
                self._emit("ack", {"id": request_id}, now)
            if entry.result is not None:
                self._emit("result", entry.result, now)
            return

        action = None if authority else data["action"]
        reserved = authority or action in RESERVED_ACTIONS or (
            action == "velocity" and data["params"].get("op") == "stop"
        )
        self.dedup.remember(key, fingerprint, now, reserved=reserved)

        if not self.windows.is_valid(data["window_id"], now):
            self._reject(key, request_id, "WINDOW_EXPIRED", "receive window expired", now)
            return

        if not authority:
            if not self.lease.valid(now):
                self._reject(key, request_id, "LEASE_NOT_HELD", "no lease is held", now)
                return
            if data["lease_id"] != self.lease.lease_id:
                self._reject(key, request_id, "LEASE_INVALID", "stale lease id", now)
                return

        if authority:
            self._do_authority(data, key, now)
        else:
            self._do_command(data, key, now)

    def _do_authority(self, data: dict[str, Any], key: tuple[str, str], now: float) -> None:
        op = data["op"]
        request_id = data["id"]
        if op == "grant":
            self.lease.grant(
                data["lease_id"],
                data["operator_id"],
                float(data["lease_ttl_ms"]) / 1000.0,
                now,
            )
            self._lease_lost_reported = False
            self._emit_event("AUTHORITY_GRANTED", now, detail={"operator_id": data["operator_id"]})
            self._accept(key, request_id, now)
            self._finish(key, request_id, "success", "ACCEPTED", f"control granted to {data['operator_id']}", now)
            return

        if self.lease.lease_id is not None and data["lease_id"] != self.lease.lease_id:
            self._reject(key, request_id, "LEASE_INVALID", "revoke must name the lease that is actually held", now)
            return

        self._stop_motion(now, cancel_task=True, reason="control revoked")
        self.lease.revoked()
        self._emit_event("AUTHORITY_LOST", now, severity="warning")
        self._accept(key, request_id, now)
        self._finish(key, request_id, "success", "ACCEPTED", "control revoked; hovering", now)

    def _do_command(self, data: dict[str, Any], key: tuple[str, str], now: float) -> None:
        action = data["action"]
        params = data["params"]
        request_id = data["id"]

        if action not in self.capabilities():
            self._reject(key, request_id, "UNSUPPORTED_ACTION", f"{action} is not declared", now)
            return

        snap = self.telemetry.snapshot(now)
        short = self._precheck(action, params, snap, now)
        if short is not None:
            status, code, message = short
            if status == "already_satisfied":
                self._accept(key, request_id, now)
                self._finish(key, request_id, status, code, message, now)
            else:
                self._reject(key, request_id, code, message, now)
            return

        if action == "abort":
            self._stop_motion(now, cancel_task=True, reason="aborted by operator")
            self._accept(key, request_id, now)
            self._finish(key, request_id, "success", "ACCEPTED", "aborted; hovering", now)
            return

        if action in ("arm", "disarm"):
            if action == "disarm" and self._pending_discrete is not None and not snap["in_air"]:
                self._cancel_pending_discrete(now, "TASK_PREEMPTED", "cancelled by disarm")
            arm_timeout_s = self._discrete_timeout_s(action)
            pending = PendingDiscrete(
                key=key,
                request_id=request_id,
                action=action,
                deadline=now + arm_timeout_s,
                started_at=now,
                timeout_s=arm_timeout_s,
            )
            self._pending_discrete = pending
            self._accept(key, request_id, now)

            def _on_arm_done(ok: bool, code: str, message: str) -> None:
                if pending.superseded or self._pending_discrete is not pending:
                    return
                done_now = self._now_fn()
                if not ok:
                    self._pending_discrete = None
                    self._finish(key, request_id, "failed", code, message, done_now)
                    return
                pending.service_confirmed = True
                # Complete immediately if telemetry already reflects the requested armed state.
                cur_snap = self.telemetry.snapshot(done_now)
                want_armed = action == "arm"
                if cur_snap["armed"] is want_armed:
                    self._pending_discrete = None
                    self._finish(key, request_id, "success", "ACCEPTED", message, done_now)

            self.executor.call_async(action, {}, _on_arm_done)
            return

        if action == "takeoff":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by takeoff")
            self._cancel_pending_discrete(now, "TASK_PREEMPTED", "superseded by takeoff")
            self._close_velocity_channel()
            alt = float(params["relative_altitude_m"])
            takeoff_timeout_s = self._discrete_timeout_s("takeoff")
            pending = PendingDiscrete(
                key=key,
                request_id=request_id,
                action="takeoff",
                deadline=now + takeoff_timeout_s,
                started_at=now,
                target_altitude_m=alt,
                timeout_s=takeoff_timeout_s,
            )
            self._pending_discrete = pending
            self._accept(key, request_id, now)

            def _on_takeoff_srv(ok: bool, code: str, message: str) -> None:
                if pending.superseded or self._pending_discrete is not pending:
                    return
                done_now = self._now_fn()
                if ok:
                    pending.service_confirmed = True
                    self._emit_event("TAKEOFF_STARTED", done_now, detail={"relative_altitude_m": alt})
                else:
                    self._pending_discrete = None
                    self._finish(key, request_id, "failed", code, message, done_now)

            self.executor.call_async("takeoff", {"relative_altitude_m": alt}, _on_takeoff_srv)
            return

        if action == "land":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by land")
            self._cancel_pending_discrete(now, "TASK_PREEMPTED", "superseded by land")
            self._close_velocity_channel()
            land_timeout_s = self._discrete_timeout_s("land")
            pending = PendingDiscrete(
                key=key,
                request_id=request_id,
                action="land",
                deadline=now + land_timeout_s,
                started_at=now,
                timeout_s=land_timeout_s,
            )
            self._pending_discrete = pending
            self._accept(key, request_id, now)

            def _on_land_srv(ok: bool, code: str, message: str) -> None:
                if pending.superseded or self._pending_discrete is not pending:
                    return
                done_now = self._now_fn()
                if ok:
                    pending.service_confirmed = True
                    self._emit_event("LANDING_STARTED", done_now)
                else:
                    self._pending_discrete = None
                    self._finish(key, request_id, "failed", code, message, done_now)

            self.executor.call_async("land", {}, _on_land_srv)
            return

        if action == "velocity":
            if params["op"] == "start":
                self._cancel_task(now, "TASK_PREEMPTED", "preempted by velocity control")
                self._cancel_pending_discrete(now, "TASK_PREEMPTED", "preempted by velocity control")
                self._accept(key, request_id, now)

                def _on_offboard_on(ok: bool, code: str, message: str) -> None:
                    done_now = self._now_fn()
                    if ok:
                        self._control_active = True
                        self._last_velocity_sample = done_now
                        self._finish(key, request_id, "success", "ACCEPTED", "velocity channel open", done_now)
                    else:
                        self._control_active = False
                        self._finish(key, request_id, "failed", code, message, done_now)

                self.executor.call_async("offboard_start", {}, _on_offboard_on)
            else:
                self._close_velocity_channel()
                self._accept(key, request_id, now)

                def _on_offboard_off(ok: bool, code: str, message: str) -> None:
                    done_now = self._now_fn()
                    if ok:
                        self._finish(key, request_id, "success", "ACCEPTED", "velocity channel closed", done_now)
                    else:
                        self._finish(key, request_id, "failed", code, message, done_now)

                self.executor.call_async("offboard_stop", {}, _on_offboard_off)
            return

        if action == "goto":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by goto")
            self._cancel_pending_discrete(now, "TASK_PREEMPTED", "preempted by goto")
            self._close_velocity_channel()
            task = GotoTask(
                request_id,
                params,
                home=snap["home"],
                current_pos=snap["position_enu"],
                max_speed_m_s=self.goto_max_speed_m_s,
                max_up_m_s=self.max_up_m_s,
                max_yaw_rate_deg_s=self.max_yaw_rate_deg_s,
                acceptance_radius_m=self.goto_acceptance_radius_m,
                now=now,
                started_at_ms=self._wall_ms_fn(),
                timeout_s=self.task_timeout_s,
            )
            self.task = task
            self._task_key = key
            self._next_task_tick = now
            self._emit_event("TASK_STARTED", now, task_id=request_id, detail={"frame": task.frame})
            self._accept(key, request_id, now)

            def _on_goto_offboard(ok: bool, code: str, message: str) -> None:
                if self.task is not task:
                    return
                if not ok:
                    fail_now = self._now_fn()
                    self.task = None
                    self._task_key = None
                    self._emit_event("TASK_FAILED", fail_now, severity="warning", task_id=request_id)
                    self._finish(key, request_id, "failed", code, message, fail_now)

            self.executor.call_async("offboard_start", {}, _on_goto_offboard)
            return

        self._reject(key, request_id, "UNSUPPORTED_ACTION", "unhandled action", now)

    def _precheck(
        self, action: str, params: dict[str, Any], snap: dict[str, Any], now: float
    ) -> tuple[str, str, str] | None:
        if action == "abort":
            if self.task is None and not self._control_active and self._pending_discrete is None:
                return ("already_satisfied", "ALREADY_SATISFIED", "nothing to abort")
            return None

        if not snap["state_fresh"]:
            return ("rejected", "STATE_UNAVAILABLE", "vehicle state is unavailable or stale")
        if not snap["connected"]:
            return ("rejected", "NOT_CONNECTED", "PX4 is not connected")

        if action == "arm":
            if self.task is not None:
                return ("rejected", "BUSY", "task is in progress")
            if snap["armed"] and not snap["in_air"]:
                return ("already_satisfied", "ALREADY_SATISFIED", "already armed")
            if snap["in_air"]:
                return ("rejected", "ALREADY_AIRBORNE", "cannot arm while airborne")
            if snap["armable"] is None:
                return ("rejected", "STATE_UNAVAILABLE", "armability is unknown")
            if not snap["armable"]:
                return ("rejected", "NOT_ARMABLE", "PX4 preflight checks failed")
            return None

        if action == "disarm":
            if self.task is not None:
                return ("rejected", "BUSY", "task is in progress")
            if not snap["armed"]:
                return ("already_satisfied", "ALREADY_SATISFIED", "already disarmed")
            if snap["in_air"]:
                return ("rejected", "NOT_LANDED", "cannot disarm while airborne")
            return None

        if action == "takeoff":
            if snap.get("flight_phase") == "landing" or snap.get("flight_mode") == "LAND":
                return ("rejected", "LANDING_IN_PROGRESS", "landing in progress")
            if not snap["armed"]:
                return ("rejected", "NOT_ARMED", "arm before takeoff")
            if snap["in_air"]:
                return ("rejected", "ALREADY_AIRBORNE", "already airborne")
            alt = float(params["relative_altitude_m"])
            if alt < self.takeoff_min_m - 1e-9 or alt > self.takeoff_max_m + 1e-9:
                return (
                    "rejected",
                    "OUT_OF_RANGE",
                    f"altitude {alt:.2f} outside [{self.takeoff_min_m:.2f}, {self.takeoff_max_m:.2f}]",
                )
            return None

        if action == "land":
            if not snap["in_air"] or snap["landed"]:
                return ("rejected", "NOT_AIRBORNE", "already on the ground")
            return None

        if action == "velocity":
            if params["op"] == "stop":
                if not self._control_active:
                    return ("already_satisfied", "ALREADY_SATISFIED", "velocity channel already closed")
                return None
            if self._control_active:
                return ("already_satisfied", "ALREADY_SATISFIED", "velocity channel already open")
            if not snap["armed"]:
                return ("rejected", "NOT_ARMED", "arm before velocity control")
            if not snap["in_air"]:
                return ("rejected", "NOT_AIRBORNE", "takeoff before velocity control")
            if snap["failsafe"] is True:
                return ("rejected", "CONTROL_NOT_READY", "failsafe is engaged")
            if not self._velocity_ready(snap, now):
                return ("rejected", "CONTROL_NOT_READY", "vehicle is not stable yet")
            return None

        if action == "goto":
            if not snap["armed"]:
                return ("rejected", "NOT_ARMED", "arm before goto")
            if not snap["in_air"]:
                return ("rejected", "NOT_AIRBORNE", "takeoff before goto")
            position = params["position"]
            frame = position["frame"]
            if frame not in self.goto_frames:
                return ("rejected", "OUT_OF_RANGE", f"frame {frame!r} is not supported")
            if self.goto_alt_min_m is not None and self.goto_alt_max_m is not None:
                target_alt = (
                    float(position["up_m"])
                    if frame == "enu"
                    else (
                        None
                        if position.get("relative_altitude_m") is None
                        else float(position["relative_altitude_m"])
                    )
                )
                if target_alt is not None and (
                    target_alt < self.goto_alt_min_m - 1e-9 or target_alt > self.goto_alt_max_m + 1e-9
                ):
                    return (
                        "rejected",
                        "OUT_OF_RANGE",
                        f"target altitude {target_alt:.2f} outside [{self.goto_alt_min_m:.2f}, {self.goto_alt_max_m:.2f}]",
                    )
            speed = params.get("speed_m_s")
            if speed is not None and float(speed) > self.goto_max_speed_m_s + 1e-9:
                return (
                    "rejected",
                    "OUT_OF_RANGE",
                    f"speed {float(speed):.2f} exceeds {self.goto_max_speed_m_s:.2f}",
                )
            if snap["position_enu"] is None or snap["heading_deg"] is None:
                return ("rejected", "STATE_UNAVAILABLE", "local pose is unavailable")
            if frame == "wgs84" and snap["home"] is None:
                return ("rejected", "STATE_UNAVAILABLE", "home position is unavailable")
            probe = GotoTask(
                "probe",
                params,
                home=snap["home"],
                current_pos=snap["position_enu"],
                max_speed_m_s=self.goto_max_speed_m_s,
                max_up_m_s=self.max_up_m_s,
                max_yaw_rate_deg_s=self.max_yaw_rate_deg_s,
                acceptance_radius_m=self.goto_acceptance_radius_m,
                now=now,
                started_at_ms=self._wall_ms_fn(),
            )
            dist = probe.horizontal_distance_from(snap["position_enu"])
            if dist > self.goto_max_distance_m + 1e-9:
                return (
                    "rejected",
                    "OUT_OF_RANGE",
                    f"target is {dist:.1f} m away, limit is {self.goto_max_distance_m:.1f} m",
                )
            return None

        return None

    # ------------------------------------------------------------------ background updates

    def _velocity_ready(self, snap: dict[str, Any], now: float) -> bool:
        vz = None
        if snap["velocity_enu"] is not None:
            vz = snap["velocity_enu"].get("up")
        ready, self._airborne_stable_since = stable_airborne_ready(
            state_is_fresh=snap["state_fresh"] and snap["connected"],
            armed=snap["armed"],
            in_air=snap["in_air"],
            failsafe=snap["failsafe"],
            vertical_speed_enu_m_s=vz,
            stable_since=self._airborne_stable_since,
            now=now,
        )
        return ready

    def _close_velocity_channel(self) -> None:
        self._control_active = False
        self._last_velocity_sample = None
        self.executor.publish_zero_velocity()

    def _stop_motion(self, now: float, *, cancel_task: bool, reason: str) -> None:
        had_offboard = self._control_active or self.task is not None
        if cancel_task:
            self._cancel_task(now, "TASK_PREEMPTED", reason)
            self._cancel_pending_discrete(now, "TASK_PREEMPTED", reason)
        self._close_velocity_channel()
        if had_offboard:
            self.executor.call_async("offboard_stop", {}, lambda _ok, _c, _m: None)

    def _cancel_task(self, now: float, code: str, message: str) -> None:
        if self.task is None:
            return
        task, key = self.task, self._task_key
        task.cancelled = True
        self.task = None
        self._task_key = None
        self.executor.publish_zero_velocity()
        self.executor.call_async("offboard_stop", {}, lambda _ok, _c, _m: None)
        self._emit_event("TASK_CANCELLED", now, task_id=task.request_id)
        if key is not None:
            self._finish(key, task.request_id, "cancelled", code, message, now)

    def _cancel_pending_discrete(self, now: float, code: str, message: str) -> None:
        pending = self._pending_discrete
        if pending is None:
            return
        pending.superseded = True
        self._pending_discrete = None
        self._finish(pending.key, pending.request_id, "cancelled", code, message, now)

    def _update_pending_discrete(self, snap: dict[str, Any], now: float) -> None:
        pending = self._pending_discrete
        if pending is None or not pending.service_confirmed:
            return
        if pending.action == "arm":
            if snap["armed"] is True:
                self._pending_discrete = None
                self._emit_event("ARMED", now)
                self._finish(
                    pending.key,
                    pending.request_id,
                    "success",
                    "ACCEPTED",
                    "armed",
                    now,
                    elapsed_ms=int((now - pending.started_at) * 1000),
                )
                return
        elif pending.action == "disarm":
            if snap["armed"] is False:
                self._pending_discrete = None
                self._emit_event("DISARMED", now)
                self._finish(
                    pending.key,
                    pending.request_id,
                    "success",
                    "ACCEPTED",
                    "disarmed",
                    now,
                    elapsed_ms=int((now - pending.started_at) * 1000),
                )
                return
        elif pending.action == "takeoff":
            alt = float(snap["relative_altitude_m"] or 0.0)
            mode = str(snap["flight_mode"] or "")
            if mode == "TAKEOFF":
                pending.saw_takeoff_mode = True
            tolerance = min(0.28, pending.target_altitude_m * 0.15)
            reached = alt >= pending.target_altitude_m - tolerance or (
                pending.saw_takeoff_mode and mode == "HOLD" and alt >= 0.5
            )
            if snap["in_air"] and reached:
                self._pending_discrete = None
                self._emit_event("TAKEOFF_COMPLETED", now, detail={"relative_altitude_m": round(alt, 2)})
                self._finish(
                    pending.key,
                    pending.request_id,
                    "success",
                    "ACCEPTED",
                    f"reached {alt:.2f} m",
                    now,
                    elapsed_ms=int((now - pending.started_at) * 1000),
                )
                return
        elif pending.action == "land":
            alt = float(snap["relative_altitude_m"] or 0.0)
            mode = str(snap["flight_mode"] or "")
            if (
                snap["landed"]
                and not snap["in_air"]
                and snap.get("flight_phase") != "landing"
                and (mode != "LAND" or alt < 0.25)
            ):
                self._pending_discrete = None
                self._emit_event("LANDING_COMPLETED", now)
                self._finish(
                    pending.key,
                    pending.request_id,
                    "success",
                    "ACCEPTED",
                    "landed",
                    now,
                    elapsed_ms=int((now - pending.started_at) * 1000),
                )
                return
        if now >= pending.deadline:
            self._pending_discrete = None
            self._finish(
                pending.key,
                pending.request_id,
                "unknown",
                "RESULT_UNKNOWN",
                f"{pending.action} did not finish within {pending.timeout_s:.1f}s",
                now,
                elapsed_ms=int((now - pending.started_at) * 1000),
            )

    def _update_task(self, snap: dict[str, Any], now: float) -> None:
        task = self.task
        if task is None or now < self._next_task_tick:
            return
        self._next_task_tick = now + 0.05
        if not snap["connected"] or snap["position_enu"] is None or snap["heading_deg"] is None:
            key = self._task_key
            self.task = None
            self._task_key = None
            self.executor.publish_zero_velocity()
            self.executor.call_async("offboard_stop", {}, lambda _ok, _c, _m: None)
            self._emit_event("TASK_FAILED", now, severity="warning", task_id=task.request_id)
            if key is not None:
                self._finish(key, task.request_id, "failed", "STATE_UNAVAILABLE", "lost pose during goto", now)
            return

        outcome, body = task.update(snap["position_enu"], float(snap["heading_deg"]), now)
        if outcome == "running":
            self.executor.publish_velocity(*body, frame_id="base_link")
            return

        key = self._task_key
        self.task = None
        self._task_key = None
        self.executor.publish_zero_velocity()
        self.executor.call_async("offboard_stop", {}, lambda _ok, _c, _m: None)
        if outcome == "arrived":
            self._emit_event("TASK_ARRIVED", now, task_id=task.request_id)
            if key is not None:
                data = task.result_data("success", "ACCEPTED", "arrived inside acceptance radius", now)
                self.dedup.complete(key, data, now)
                self._emit("result", data, now)
        elif outcome == "timeout":
            self._emit_event("TASK_FAILED", now, severity="warning", task_id=task.request_id)
            if key is not None:
                data = task.result_data("failed", "TASK_TIMEOUT", "goto task timed out", now)
                self.dedup.complete(key, data, now)
                self._emit("result", data, now)

    def _watch_velocity(self, now: float) -> None:
        if not self._control_active or self._last_velocity_sample is None:
            return
        if now - self._last_velocity_sample <= self.windows.valid_s:
            return
        self._last_velocity_sample = None
        self.executor.publish_zero_velocity()

    def _watch_lease(self, now: float) -> None:
        if self.lease.lease is None or not self.lease.expired(now):
            return
        if self._lease_lost_reported:
            return
        self._lease_lost_reported = True
        _LOG.warning("control lease expired; zeroing velocity and hovering")
        self._stop_motion(now, cancel_task=True, reason="lease expired")
        self.lease.revoked()
        self._emit_event("AUTHORITY_LOST", now, severity="warning")

    def _observe_edges(self, snap: dict[str, Any], now: float) -> None:
        if snap["connected"]:
            if self._prev_armed is not None and snap["armed"] != self._prev_armed:
                self._emit_event("ARMED" if snap["armed"] else "DISARMED", now)
            self._prev_armed = snap["armed"]

            if self._prev_gps_ok is not None and snap["gps_fresh"] != self._prev_gps_ok:
                self._emit_event(
                    "GPS_RESTORED" if snap["gps_fresh"] else "GPS_DEGRADED",
                    now,
                    severity="info" if snap["gps_fresh"] else "warning",
                )
            self._prev_gps_ok = snap["gps_fresh"]

            if snap["failsafe"] is not None:
                if self._prev_failsafe is not None and snap["failsafe"] != self._prev_failsafe:
                    self._emit_event(
                        "FAILSAFE_ENGAGED" if snap["failsafe"] else "FAILSAFE_CLEARED",
                        now,
                        severity="critical" if snap["failsafe"] else "info",
                    )
                self._prev_failsafe = snap["failsafe"]

    def _emit_due(self, snap: dict[str, Any], now: float) -> None:
        if not self._started:
            return
        if not self._hello_confirmed or now - self._last_heartbeat > HEARTBEAT_SILENCE_BEFORE_REHELLO_S:
            self._hello_confirmed = False
            if now >= self._next_hello:
                self._next_hello = now + 1.0 / max(self.hello_hz, 0.1)
                self._emit("hello", self.hello_data(), now)
        if self.windows.due(now):
            self._emit("window", self.windows.issue(now), now)
        if now >= self._next_state:
            self._next_state = now + 1.0 / max(self.state_hz, 0.1)
            ready = self._velocity_ready(snap, now)
            task_block = self.task.state_block(now) if self.task is not None else None
            state_data = self.telemetry.get_v2_state(
                now,
                control_active=self._control_active,
                control_ready=ready,
                task_block=task_block,
                reports=self.reports,
            )
            self._emit("state", state_data, now)

    # ------------------------------------------------------------------ wire helpers

    def _accept(self, key: tuple[str, str], request_id: str, now: float) -> None:
        entry = self.dedup.lookup(key, now)
        if entry is not None and not entry.acked:
            entry.acked = True
        self._emit("ack", {"id": request_id}, now)

    def _finish(
        self,
        key: tuple[str, str],
        request_id: str,
        status: str,
        code: str,
        message: str,
        now: float,
        *,
        elapsed_ms: int | None = None,
    ) -> None:
        data = contract.result_data(request_id, status, code, message[:160], elapsed_ms=elapsed_ms)
        self.dedup.complete(key, data, now)
        self._emit("result", data, now)

    def _reject(
        self, key: tuple[str, str], request_id: str, code: str, message: str, now: float
    ) -> None:
        data = contract.result_data(request_id, "rejected", code, message[:160])
        self.dedup.complete(key, data, now)
        self._emit("result", data, now)

    def _send_error(
        self,
        code: str,
        message: str,
        request_id: str | None,
        now: float,
        *,
        min_interval: float = ERROR_REPEAT_INTERVAL_S,
    ) -> None:
        if now - self._error_marks.get(code, -1e9) < min_interval:
            return
        self._error_marks[code] = now
        self._emit("error", contract.error_data(code, message[:160], request_id), now)

    def _emit_event(
        self,
        code: str,
        now: float,
        severity: str = "info",
        *,
        task_id: str | None = None,
        detail: dict[str, Any] | None = None,
    ) -> None:
        if not self.events_enabled:
            return
        if now - self._event_marks.get(code, -1e9) < EVENT_REPEAT_INTERVAL_S:
            return
        self._event_marks[code] = now
        self._event_counter += 1
        data: dict[str, Any] = {
            "id": f"e-{self._event_counter:04d}",
            "code": code,
            "severity": severity,
            "at_ms": self._wall_ms_fn(),
        }
        if task_id is not None:
            data["task_id"] = task_id
        if detail is not None:
            data["detail"] = detail
        self._emit("event", data, now)

    def _emit(self, kind: str, data: dict[str, Any], now: float) -> None:
        self.sequence = self.sequence % contract.MAX_SEQUENCE + 1
        message = contract.build(kind, self.drone_id, self.session_id, self.sequence, self._wall_ms_fn(), data)
        contract.check_schema(message)
        contract.check_semantics(message)
        self._outbox.append(contract.encode(message))


class DroneV2Bridge:
    """ROS 1 runtime wiring for ``V2AgentCore`` and ``UdpTransport``."""

    def __init__(self, config: dict[str, Any]) -> None:
        self._lock = threading.RLock()
        self._destroyed = False
        self._telemetry = TelemetryReporter()
        self._telemetry.start()
        self._executor = RosCommandExecutor()
        self._core = V2AgentCore(config, self._telemetry, self._executor)

        self._transport = UdpTransport(self._core.hub_addr, self._core.hub_port, self._core.local_port)
        self._transport.start()
        self._recv_thread = threading.Thread(target=self._receive_loop, name="v2-agent-udp", daemon=True)
        self._recv_thread.start()

        with self._lock:
            self._flush(self._core.start())

        self._timer = rospy.Timer(rospy.Duration(0.02), lambda _e: self._tick())
        rospy.loginfo(
            "UDP Control Protocol v2.1 agent started: drone_id=%s session=%s local_port=%d hub=%s:%d",
            self._core.drone_id,
            self._core.session_id[:8],
            self._transport.sock.getsockname()[1] if self._transport.sock else self._core.local_port,
            self._core.hub_addr,
            self._core.hub_port,
        )

    def _flush(self, datagrams: list[bytes]) -> None:
        for payload in datagrams:
            self._transport.send(payload)

    def _receive_loop(self) -> None:
        while not self._destroyed:
            received = self._transport.recv_with_addr(timeout=0.05)
            if received is None:
                continue
            raw, peer = received
            with self._lock:
                if not self._destroyed:
                    self._flush(self._core.handle_datagram(raw, peer))

    def _tick(self) -> None:
        with self._lock:
            if not self._destroyed:
                self._flush(self._core.tick())

    def destroy_node(self) -> None:
        with self._lock:
            if self._destroyed:
                return
            self._destroyed = True
            try:
                self._timer.shutdown()
            except Exception:  # noqa: BLE001
                pass
            self._flush(self._core.shutdown("shutdown"))
            self._transport.close()


def _loose_json(raw: bytes):
    import json

    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except ValueError:
        return None
