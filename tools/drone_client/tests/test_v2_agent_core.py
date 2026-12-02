"""Unit tests for the Protocol v2.1 ROS 1 agent state machine and telemetry."""

from __future__ import annotations

import math
import time
import types
import unittest

from drone_client import contract
from drone_client.telemetry_reporter import TelemetryReporter, _quat_to_euler_enu_flu
from drone_client.v2_drone_bridge import V2AgentCore
from drone_client.v2_tasks import enu_velocity_to_ros_body


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> float:
        self.now += seconds
        return self.now


class FakeTelemetry:
    def __init__(self, clock: FakeClock) -> None:
        self.clock = clock
        self.data = {
            "state_fresh": True,
            "state_age_ms": 0,
            "connected": True,
            "armed": False,
            "in_air": False,
            "landed": True,
            "flight_phase": "ground",
            "offboard": False,
            "failsafe": False,
            "armable": True,
            "flight_mode": "HOLD",
            "relative_altitude_m": 0.0,
            "pose_fresh": True,
            "odom_age_ms": 0,
            "position_enu": {"east": 0.0, "north": 0.0, "up": 0.0},
            "velocity_enu": {"east": 0.0, "north": 0.0, "up": 0.0},
            "heading_deg": 0.0,
            "roll_deg": 0.0,
            "pitch_deg": 0.0,
            "gps_fresh": True,
            "gps_age_ms": 0,
            "battery_age_ms": 0,
            "home": {"latitude_deg": 32.0, "longitude_deg": 118.0, "altitude_m": 12.0},
        }

    def snapshot(self, now: float | None = None) -> dict:
        return dict(self.data)

    def get_v2_state(self, now=None, *, control_active, control_ready, task_block=None, reports=()):
        if not self.data["connected"] or not self.data["state_fresh"]:
            facts = {
                "age_ms": 0, "connected": False, "armed": None, "in_air": None,
                "landed": None, "armable": None, "failsafe": None, "mode": None,
                "relative_altitude_m": None, "control": {"active": False, "ready": False},
            }
        else:
            facts = {
                "age_ms": 0,
                "connected": True,
                "armed": self.data["armed"],
                "in_air": self.data["in_air"],
                "landed": self.data["landed"],
                "armable": self.data["armable"],
                "failsafe": self.data["failsafe"],
                "mode": self.data["flight_mode"],
                "relative_altitude_m": self.data["relative_altitude_m"],
                "control": {"active": control_active, "ready": bool(control_active or control_ready)},
            }
        pose = {
            "age_ms": 0,
            "heading_deg": self.data["heading_deg"],
            "position_enu_m": self.data["position_enu"],
            "velocity_enu_m_s": self.data["velocity_enu"],
        }
        out = {"facts": facts, "pose": pose}
        if task_block is not None and "task" in reports:
            out["task"] = task_block
        return out


class FakeExecutor:
    def __init__(self, tel: FakeTelemetry | None = None) -> None:
        self.tel = tel
        self.calls: list[tuple[str, dict]] = []
        self.velocities: list[tuple[float, float, float, float, str]] = []
        self.zero_count = 0

    def drain_completions(self) -> None:
        return None

    def call_async(self, op: str, params: dict, on_done) -> None:
        self.calls.append((op, dict(params)))
        if self.tel is not None:
            if op == "arm":
                self.tel.data["armed"] = True
            elif op == "disarm":
                self.tel.data["armed"] = False
        on_done(True, "ACCEPTED", "accepted")

    def publish_velocity(self, vx: float, vy: float, vz: float, yaw_rad_s: float, frame_id: str = "base_link") -> None:
        self.velocities.append((vx, vy, vz, yaw_rad_s, frame_id))

    def publish_zero_velocity(self) -> None:
        self.zero_count += 1
        self.velocities.append((0.0, 0.0, 0.0, 0.0, "base_link"))


def _hub_envelope(msg_type: str, core: V2AgentCore, data: dict, hub_session: str, seq: int = 1) -> bytes:
    payload = dict(data)
    if msg_type in ("heartbeat", "authority", "command", "velocity"):
        payload.setdefault("target_session_id", core.session_id)
    msg = contract.build(msg_type, core.drone_id, hub_session, seq, 1796129000000, payload)
    return contract.encode(msg)


def _decode_all(raw_list: list[bytes]) -> list[dict]:
    return [contract.validate(raw) for raw in raw_list]


class V2AgentCoreTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock(100.0)
        self.tel = FakeTelemetry(self.clock)
        self.exe = FakeExecutor(self.tel)
        self.hub_session = contract.new_session_id()
        self.peer = ("127.0.0.1", 8081)
        self.core = V2AgentCore(
            {"drone_id": "px4-drone-01", "hub_host": "127.0.0.1", "hub_port": 8081},
            self.tel,
            self.exe,
            now_fn=self.clock,
            wall_ms_fn=lambda: int(self.clock.now * 1000),
        )
        self.initial = _decode_all(self.core.start())
        self.window_id = next(m["data"]["window_id"] for m in self.initial if m["type"] == "window")

    def _grant(self, lease_id: str | None = None, req_id: str = "a-1") -> str:
        lease_id = lease_id or contract.new_uuid()
        raw = _hub_envelope("authority", self.core, {
            "id": req_id, "op": "grant", "operator_id": "op-1",
            "lease_id": lease_id, "lease_ttl_ms": 3000, "window_id": self.window_id,
        }, self.hub_session)
        replies = _decode_all(self.core.handle_datagram(raw, self.peer))
        res = [m for m in replies if m["type"] == "result"]
        self.assertEqual(res[0]["data"]["status"], "success")
        return lease_id

    def test_hello_restarts_after_heartbeat_silence_and_b207_stale_window_heartbeat(self) -> None:
        lease_id = self._grant()
        hb = _hub_envelope("heartbeat", self.core, {
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        _decode_all(self.core.handle_datagram(hb, self.peer))

        # Advance 0.5s so original window_id expires (> 0.3s), then send heartbeat referencing it (B207).
        self.clock.advance(0.5)
        msgs = _decode_all(self.core.tick())
        self.window_id = next(m["data"]["window_id"] for m in msgs if m["type"] == "window")
        stale_hb = _hub_envelope("heartbeat", self.core, {
            "window_id": contract.new_uuid(), "lease_id": lease_id,
        }, self.hub_session)
        self.core.handle_datagram(stale_hb, self.peer)
        self.assertTrue(self.core.lease.valid(self.clock.now))

        # Silence > 3.0s triggers lease expiry + re-hello.
        self.clock.advance(3.2)
        msgs = _decode_all(self.core.tick())
        types_seen = [m["type"] for m in msgs]
        self.assertIn("hello", types_seen)
        self.assertEqual([m["data"]["code"] for m in msgs if m["type"] == "event"], ["AUTHORITY_LOST"])

    def test_expired_window_rejected_without_ack_or_side_effects(self) -> None:
        lease_id = self._grant()
        raw = _hub_envelope("command", self.core, {
            "id": "c-exp", "kind": "discrete", "action": "arm", "params": {},
            "window_id": contract.new_uuid(), "lease_id": lease_id,
        }, self.hub_session)
        replies = _decode_all(self.core.handle_datagram(raw, self.peer))
        self.assertEqual([m["type"] for m in replies], ["result"])
        self.assertEqual(replies[0]["data"]["code"], "WINDOW_EXPIRED")
        self.assertEqual(self.exe.calls, [])

    def test_dedup_replays_identical_and_rejects_conflict(self) -> None:
        lease_id = self._grant()
        cmd = _hub_envelope("command", self.core, {
            "id": "c-arm", "kind": "discrete", "action": "arm", "params": {},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        r1 = _decode_all(self.core.handle_datagram(cmd, self.peer))
        self.assertEqual([m["type"] for m in r1 if m["type"] in ("ack", "result")], ["ack", "result"])
        self.assertEqual(len(self.exe.calls), 1)

        # Identical replay must not re-invoke ROS service.
        r2 = _decode_all(self.core.handle_datagram(cmd, self.peer))
        self.assertEqual([m["type"] for m in r2 if m["type"] in ("ack", "result")], ["ack", "result"])
        self.assertEqual(len(self.exe.calls), 1)

        # Same id with different action -> REQUEST_CONFLICT.
        conflict = _hub_envelope("command", self.core, {
            "id": "c-arm", "kind": "discrete", "action": "disarm", "params": {},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        r3 = _decode_all(self.core.handle_datagram(conflict, self.peer))
        self.assertEqual(r3[0]["data"]["code"], "REQUEST_CONFLICT")

    def test_velocity_limits_reject_without_clamping_and_stale_zeros(self) -> None:
        self.tel.data.update({"armed": True, "in_air": True, "landed": False, "relative_altitude_m": 2.0})
        lease_id = self._grant()
        # Advance > 0.5s to satisfy stability readiness gate.
        for _ in range(7):
            self.clock.advance(0.1)
            for m in _decode_all(self.core.tick()):
                if m["type"] == "window":
                    self.window_id = m["data"]["window_id"]

        start_cmd = _hub_envelope("command", self.core, {
            "id": "c-vstart", "kind": "discrete", "action": "velocity", "params": {"op": "start"},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        start_replies = _decode_all(self.core.handle_datagram(start_cmd, self.peer))
        self.assertEqual([m["data"]["status"] for m in start_replies if m["type"] == "result"], ["success"])

        # Over-limit sample: must emit error{OUT_OF_RANGE} and never publish velocity.
        before_count = len(self.exe.velocities)
        bad_vel = _hub_envelope("velocity", self.core, {
            "window_id": self.window_id, "lease_id": lease_id,
            "forward_m_s": 9.9, "right_m_s": 0.0, "up_m_s": 0.0, "yaw_rate_deg_s": 0.0,
        }, self.hub_session)
        errs = _decode_all(self.core.handle_datagram(bad_vel, self.peer))
        self.assertEqual(errs[0]["type"], "error")
        self.assertEqual(errs[0]["data"]["code"], "OUT_OF_RANGE")
        self.assertEqual(len(self.exe.velocities), before_count)

        # Valid sample: FRD right=+0.5, yaw_cw=+45 deg/s -> ROS FLU y=-0.5, yaw=-pi/4.
        good_vel = _hub_envelope("velocity", self.core, {
            "window_id": self.window_id, "lease_id": lease_id,
            "forward_m_s": 1.0, "right_m_s": 0.5, "up_m_s": 0.2, "yaw_rate_deg_s": 45.0,
        }, self.hub_session)
        self.assertEqual(self.core.handle_datagram(good_vel, self.peer), [])
        vx, vy, vz, yr, frame = self.exe.velocities[-1]
        self.assertEqual(frame, "base_link")
        self.assertAlmostEqual(vx, 1.0)
        self.assertAlmostEqual(vy, -0.5)
        self.assertAlmostEqual(vz, 0.2)
        self.assertAlmostEqual(yr, -math.pi / 4.0, places=5)

        # Watchdog zeros velocity after window_ms silence (B802).
        zeros_before = self.exe.zero_count
        self.clock.advance(0.35)
        self.core.tick()
        self.assertGreater(self.exe.zero_count, zeros_before)

    def test_goto_preempted_by_abort_and_blocks_arm(self) -> None:
        self.tel.data.update({"armed": True, "in_air": True, "landed": False, "relative_altitude_m": 2.5})
        lease_id = self._grant()

        goto_cmd = _hub_envelope("command", self.core, {
            "id": "c-goto", "kind": "task", "action": "goto",
            "params": {"position": {"frame": "enu", "east_m": 20.0, "north_m": 0.0, "up_m": 2.5}},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        r = _decode_all(self.core.handle_datagram(goto_cmd, self.peer))
        self.assertTrue(any(m["type"] == "ack" for m in r))
        self.assertIsNotNone(self.core.task)

        # B410: arm must be rejected with BUSY while task runs.
        arm_cmd = _hub_envelope("command", self.core, {
            "id": "c-arm-busy", "kind": "discrete", "action": "arm", "params": {},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        busy = _decode_all(self.core.handle_datagram(arm_cmd, self.peer))
        self.assertEqual(busy[0]["data"]["code"], "BUSY")

        # B409/B411: abort cancels task and hovers.
        abort_cmd = _hub_envelope("command", self.core, {
            "id": "c-abort", "kind": "discrete", "action": "abort", "params": {},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        aborted = _decode_all(self.core.handle_datagram(abort_cmd, self.peer))
        results = {m["data"]["id"]: m["data"] for m in aborted if m["type"] == "result"}
        self.assertEqual(results["c-goto"]["status"], "cancelled")
        self.assertEqual(results["c-goto"]["code"], "TASK_PREEMPTED")
        self.assertEqual(results["c-abort"]["status"], "success")
        self.assertIsNone(self.core.task)

    def test_quaternion_heading_and_enu_projection_and_b504_b507(self) -> None:
        # Facing North in ROS ENU = +90 deg around Z -> quaternion (w=cos(45), x=0, y=0, z=sin(45)).
        h_n, _, _ = _quat_to_euler_enu_flu(math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
        self.assertAlmostEqual(h_n, 0.0, places=1)
        # Facing East in ROS ENU = 0 deg -> heading 90.0 deg CW from North.
        h_e, _, _ = _quat_to_euler_enu_flu(1.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(h_e, 90.0, places=1)

        # Flying East (+1, 0, 0) while facing North (heading=0): body right = +1 -> ROS FLU y = -1.
        vx, vy, vz, yr = enu_velocity_to_ros_body(1.0, 0.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, -1.0, places=6)

        # TelemetryReporter v2 state checks B504 (disconnected) & B507 (no odom keeps heading_deg key).
        node = types.SimpleNamespace(create_subscription=lambda *a, **kw: None)
        rep = TelemetryReporter(node)
        state = rep.get_v2_state(time.monotonic(), control_active=False, control_ready=False)
        contract.check_semantics(contract.build("state", "px4-01", contract.new_session_id(), 1, 1, state))
        self.assertFalse(state["facts"]["connected"])
        self.assertIn("heading_deg", state["pose"])
        self.assertIsNone(state["pose"]["position_enu_m"])


    def test_v21_per_action_timeout_ms_and_hello_capabilities(self) -> None:
        cfg = {
            "drone_id": "px4-drone-01",
            "hub_host": "127.0.0.1",
            "hub_port": 8081,
            "capabilities": {
                "takeoff": {"relative_altitude_m": {"min": 0.5, "max": 20.0}, "timeout_ms": 30000},
                "land": {"timeout_ms": 30000},
            },
        }
        core = V2AgentCore(
            cfg,
            self.tel,
            self.exe,
            now_fn=self.clock,
            wall_ms_fn=lambda: int(self.clock.now * 1000),
        )
        initial = _decode_all(core.start())
        hello = next(m["data"] for m in initial if m["type"] == "hello")
        window_id = next(m["data"]["window_id"] for m in initial if m["type"] == "window")
        self.assertEqual(hello["capabilities"]["takeoff"]["timeout_ms"], 30000)
        self.assertEqual(hello["capabilities"]["land"]["timeout_ms"], 30000)
        self.assertNotIn("timeout_ms", hello["capabilities"]["arm"])

        lease_id = contract.new_uuid()
        _decode_all(core.handle_datagram(_hub_envelope("authority", core, {
            "id": "a-to", "op": "grant", "operator_id": "op-1",
            "lease_id": lease_id, "lease_ttl_ms": 10000, "window_id": window_id,
        }, self.hub_session), self.peer))

        self.tel.data.update({"armed": True, "in_air": False, "landed": True, "flight_phase": "ground"})
        _decode_all(core.handle_datagram(_hub_envelope("command", core, {
            "id": "c-tk", "kind": "discrete", "action": "takeoff",
            "params": {"relative_altitude_m": 2.5},
            "window_id": window_id, "lease_id": lease_id,
        }, self.hub_session), self.peer))

        # Step forward to +12s with heartbeats; takeoff (timeout_ms=30000) must NOT time out.
        for _ in range(6):
            self.clock.advance(2.0)
            tick_msgs = _decode_all(core.tick())
            self.assertFalse(any(m["type"] == "result" and m["data"]["id"] == "c-tk" for m in tick_msgs))
            window_id = next(m["data"]["window_id"] for m in tick_msgs if m["type"] == "window")
            core.handle_datagram(_hub_envelope("heartbeat", core, {
                "window_id": window_id, "lease_id": lease_id,
            }, self.hub_session), self.peer)

        # Continue past 30.0s -> RESULT_UNKNOWN referencing 30.0s.
        msgs_30s = []
        for _ in range(10):
            self.clock.advance(2.0)
            tick_msgs = _decode_all(core.tick())
            msgs_30s.extend(tick_msgs)
            window_id = next(m["data"]["window_id"] for m in tick_msgs if m["type"] == "window")
            core.handle_datagram(_hub_envelope("heartbeat", core, {
                "window_id": window_id, "lease_id": lease_id,
            }, self.hub_session), self.peer)
        res = [m["data"] for m in msgs_30s if m["type"] == "result" and m["data"]["id"] == "c-tk"]
        self.assertEqual(len(res), 1)
        self.assertEqual(res[0]["status"], "unknown")
        self.assertEqual(res[0]["code"], "RESULT_UNKNOWN")
        self.assertIn("30.0s", res[0]["message"])

    def test_v21_goto_altitude_envelope_rejects_out_of_range(self) -> None:
        cfg = {
            "drone_id": "px4-drone-01",
            "hub_host": "127.0.0.1",
            "hub_port": 8081,
            "capabilities": {
                "goto": {
                    "frames": ["wgs84", "enu"],
                    "max_distance_m": 500.0,
                    "max_speed_m_s": 5.0,
                    "acceptance_radius_m": 1.0,
                    "relative_altitude_m": {"min": 1.0, "max": 30.0},
                },
            },
        }
        core = V2AgentCore(
            cfg,
            self.tel,
            self.exe,
            now_fn=self.clock,
            wall_ms_fn=lambda: int(self.clock.now * 1000),
        )
        initial = _decode_all(core.start())
        hello = next(m["data"] for m in initial if m["type"] == "hello")
        window_id = next(m["data"]["window_id"] for m in initial if m["type"] == "window")
        self.assertEqual(hello["capabilities"]["goto"]["relative_altitude_m"], {"min": 1.0, "max": 30.0})

        lease_id = contract.new_uuid()
        _decode_all(core.handle_datagram(_hub_envelope("authority", core, {
            "id": "a-g", "op": "grant", "operator_id": "op-1",
            "lease_id": lease_id, "lease_ttl_ms": 5000, "window_id": window_id,
        }, self.hub_session), self.peer))
        self.tel.data.update({"armed": True, "in_air": True, "landed": False, "flight_phase": "airborne", "relative_altitude_m": 2.5})

        bad_enu = _hub_envelope("command", core, {
            "id": "c-g1", "kind": "task", "action": "goto",
            "params": {"position": {"frame": "enu", "east_m": 5.0, "north_m": 0.0, "up_m": 35.0}},
            "window_id": window_id, "lease_id": lease_id,
        }, self.hub_session)
        r1 = _decode_all(core.handle_datagram(bad_enu, self.peer))
        self.assertEqual(r1[0]["data"]["status"], "rejected")
        self.assertEqual(r1[0]["data"]["code"], "OUT_OF_RANGE")

        bad_wgs = _hub_envelope("command", core, {
            "id": "c-g2", "kind": "task", "action": "goto",
            "params": {"position": {
                "frame": "wgs84", "latitude_deg": 32.0001, "longitude_deg": 118.0, "relative_altitude_m": 0.3,
            }},
            "window_id": window_id, "lease_id": lease_id,
        }, self.hub_session)
        r2 = _decode_all(core.handle_datagram(bad_wgs, self.peer))
        self.assertEqual(r2[0]["data"]["status"], "rejected")
        self.assertEqual(r2[0]["data"]["code"], "OUT_OF_RANGE")

    def test_v21_flight_phase_telemetry_and_landing_in_progress(self) -> None:
        node = types.SimpleNamespace(create_subscription=lambda *a, **kw: None)
        rep = TelemetryReporter(node)

        # Disconnected -> flight_phase must be None (B504 + v2.1).
        st_off = rep.get_v2_state(time.monotonic(), control_active=False, control_ready=False)
        contract.check_semantics(contract.build("state", "px4-01", contract.new_session_id(), 1, 1, st_off))
        self.assertIsNone(st_off["facts"]["flight_phase"])

        # Simulate VehicleState with flight_phase="landing" while landed=False, in_air=False.
        msg = types.SimpleNamespace(
            connected=True, armed=True, in_air=False, landed=False, offboard=False,
            failsafe=False, failsafe_known=True, armable=True, health_known=True,
            flight_mode="LAND", status="connected", relative_altitude_m=0.8, flight_phase="landing",
        )
        rep._on_state(msg)
        st_land = rep.get_v2_state(time.monotonic(), control_active=False, control_ready=False)
        contract.check_schema(contract.build("state", "px4-01", contract.new_session_id(), 2, 2, st_land))
        contract.check_semantics(contract.build("state", "px4-01", contract.new_session_id(), 2, 2, st_land))
        self.assertEqual(st_land["facts"]["flight_phase"], "landing")

        # Takeoff while flight_phase == "landing" must reject with LANDING_IN_PROGRESS.
        lease_id = self._grant()
        self.tel.data.update({"armed": True, "in_air": False, "landed": False, "flight_phase": "landing"})
        tk_cmd = _hub_envelope("command", self.core, {
            "id": "c-tk-land", "kind": "discrete", "action": "takeoff",
            "params": {"relative_altitude_m": 2.5},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        replies = _decode_all(self.core.handle_datagram(tk_cmd, self.peer))
        self.assertEqual(replies[0]["data"]["status"], "rejected")
        self.assertEqual(replies[0]["data"]["code"], "LANDING_IN_PROGRESS")
        for action, code in (("disarm", "NOT_LANDED"), ("land", "LANDING_IN_PROGRESS")):
            command = _hub_envelope("command", self.core, {
                "id": f"c-{action}-during-landing", "kind": "discrete", "action": action,
                "params": {}, "window_id": self.window_id, "lease_id": lease_id,
            }, self.hub_session)
            response = _decode_all(self.core.handle_datagram(command, self.peer))
            self.assertEqual([message["type"] for message in response], ["result"])
            self.assertEqual(response[0]["data"]["status"], "rejected")
            self.assertEqual(response[0]["data"]["code"], code)

    def test_v21_undeclared_x_action_returns_unsupported_action(self) -> None:
        lease_id = self._grant()
        raw = _hub_envelope("command", self.core, {
            "id": "c-xprobe", "kind": "discrete", "action": "x-probe-noop", "params": {"foo": 1},
            "window_id": self.window_id, "lease_id": lease_id,
        }, self.hub_session)
        replies = _decode_all(self.core.handle_datagram(raw, self.peer))
        self.assertEqual([m["type"] for m in replies], ["result"])
        self.assertEqual(replies[0]["data"]["status"], "rejected")
        self.assertEqual(replies[0]["data"]["code"], "UNSUPPORTED_ACTION")

if __name__ == "__main__":
    unittest.main()
