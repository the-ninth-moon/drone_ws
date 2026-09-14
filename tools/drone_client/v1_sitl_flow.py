"""End-to-end UDP Control Protocol V1 regression against local PX4 SITL.

This is deliberately a Hub-side test: every arm, takeoff, velocity and land
request travels over V1 UDP through ``v1_drone_bridge``.  It has no ROS API
calls, so it cannot accidentally bypass the protocol under test.
"""

from __future__ import annotations

import argparse
import socket
import time
import uuid
from typing import Any, Callable

from .v1_contract import build_message, parse_message, validate_message


class SitlV1Flow:
    def __init__(self, host: str, port: int, drone_id: str) -> None:
        self.host, self.port, self.drone_id = host, port, drone_id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.session_id, self.sequence = str(uuid.uuid4()), 0
        self.agent_address: tuple[str, int] | None = None
        self.agent_session: str | None = None
        self.window_id: str | None = None
        self.lease_id: str | None = None
        self.state: dict[str, Any] | None = None
        self.telemetry: dict[str, Any] | None = None
        self.results: dict[int, dict[str, Any]] = {}
        self._last_heartbeat = 0.0

    def _next_sequence(self) -> int:
        self.sequence += 1
        return self.sequence

    def _send(self, kind: str, data: dict[str, Any]) -> int:
        if self.agent_address is None:
            raise RuntimeError("agent has not registered")
        sequence = self._next_sequence()
        self.sock.sendto(build_message(kind, self.drone_id, self.session_id, sequence, data), self.agent_address)
        return sequence

    def _target(self, lease: bool = False) -> dict[str, Any]:
        if self.agent_session is None or self.window_id is None:
            raise RuntimeError("agent has not issued a usable control window")
        data: dict[str, Any] = {"target_session_id": self.agent_session, "window_id": self.window_id}
        if lease:
            if self.lease_id is None:
                raise RuntimeError("agent lease is not held")
            data["lease_id"] = self.lease_id
        return data

    def _pump(self) -> None:
        while True:
            try:
                raw, address = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            message, error = parse_message(raw)
            if message is None:
                raise RuntimeError(f"agent sent invalid JSON: {error}")
            valid, reason = validate_message(message)
            if not valid:
                raise RuntimeError(f"agent sent invalid V1 packet: {reason}")
            if message["drone_id"] != self.drone_id:
                continue
            kind, data = message["type"], message["data"]
            if kind == "hello":
                if self.agent_session and self.agent_session != message["session_id"]:
                    raise RuntimeError("agent session changed during flow")
                self.agent_address, self.agent_session = address, message["session_id"]
            elif kind == "control_window" and message["session_id"] == self.agent_session:
                self.window_id = data["window_id"]
            elif kind == "command_result" and data["request_session_id"] == self.session_id:
                self.results[data["request_sequence"]] = data
                if "lease_id" in data:
                    self.lease_id = data["lease_id"]
            elif kind == "vehicle_state":
                self.state = data
            elif kind == "telemetry":
                self.telemetry = data

    def _heartbeat(self) -> None:
        if not self.agent_address or not self.agent_session or not self.window_id:
            return
        now = time.monotonic()
        if now - self._last_heartbeat < 0.5:
            return
        self._last_heartbeat = now
        data = self._target()
        data["lease_id"] = self.lease_id
        self._send("heartbeat", data)

    def _wait(self, predicate: Callable[[], bool], label: str, timeout_s: float = 30.0) -> None:
        print(f"WAIT {label}", flush=True)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._pump()
            self._heartbeat()
            if predicate():
                print(f"PASS {label}", flush=True)
                return
            time.sleep(0.02)
        raise RuntimeError(f"timeout waiting for {label}")

    def _request(self, kind: str, data: dict[str, Any], label: str, timeout_s: float = 12.0) -> dict[str, Any]:
        print(f"SEND {label}", flush=True)
        sequence = self._send(kind, data)
        self._wait(lambda: sequence in self.results, f"{label} result", timeout_s)
        result = self.results[sequence]
        if result["status"] not in {"accepted", "already_satisfied"}:
            raise RuntimeError(f"{label} rejected: {result['status']}/{result['code']} {result['message']}")
        return result

    def _action(self, name: str, **params: Any) -> dict[str, Any]:
        data = self._target(lease=True)
        data.update(action=name, **params)
        return self._request("action", data, name)

    def run(self, altitude_m: float) -> None:
        try:
            self._wait(lambda: self.agent_session is not None and self.window_id is not None, "hello and control_window", 15.0)
            self._request("control_acquire", self._target(), "control_acquire")
            self._wait(lambda: self.lease_id is not None, "lease_id")
            self._action("arm")
            self._wait(lambda: bool(self.state and self.state["armed"]), "armed")
            self._action("takeoff", relative_altitude_m=altitude_m)
            self._wait(lambda: bool(self.state and self.state["in_air"]), "in_air", 40.0)
            threshold = altitude_m - max(0.2, altitude_m * 0.1)
            self._wait(
                lambda: bool(self.state and (self.state["relative_altitude_m"] or 0) >= threshold),
                f"takeoff altitude >= {threshold:.1f}m", 40.0,
            )
            self._wait(lambda: bool(self.state and self.state["velocity_control_ready"]), "velocity control ready", 10.0)
            self._action("velocity_control_start")
            self._wait(lambda: bool(self.state and self.state["velocity_control_active"]), "velocity control active")

            # Exercise all four body axes.  A fresh window is used for every
            # send; no queued input is replayed after a window refresh.
            for forward, right, up, yaw in ((0.3, 0.0, 0.0, 0.0), (0.0, 0.3, 0.0, 0.0), (0.0, 0.0, 0.2, 0.0), (0.0, 0.0, 0.0, 0.3)):
                end = time.monotonic() + 0.35
                while time.monotonic() < end:
                    self._pump()
                    data = self._target(lease=True)
                    data.update(forward_m_s=forward, right_m_s=right, up_m_s=up, yaw_clockwise_rad_s=yaw)
                    self._send("velocity_body", data)
                    time.sleep(0.05)
            # Stop transmitting and allow the agent's 300 ms watchdog to zero
            # its ROS velocity output before explicitly leaving velocity mode.
            watchdog_deadline = time.monotonic() + 0.45
            self._wait(lambda: time.monotonic() >= watchdog_deadline, "velocity watchdog", 1.0)
            self._action("velocity_control_stop")
            self._wait(lambda: bool(self.state and not self.state["velocity_control_active"]), "velocity control inactive")
            self._action("land")
            self._wait(lambda: bool(self.state and self.state["landed"]), "landed", 45.0)
            self._action("disarm")
            self._request("control_release", self._target(lease=True), "control_release")
            print("V1_SITL_FLOW_PASS")
        finally:
            # If a failure occurs after acquisition, best effort land prevents
            # a simulated vehicle from remaining airborne between test runs.
            if self.lease_id and self.agent_address and self.agent_session and self.window_id:
                try:
                    if self.state and self.state.get("in_air"):
                        self._action("land")
                        self._wait(lambda: bool(self.state and self.state["landed"]), "cleanup landed", 45.0)
                except Exception as error:  # noqa: BLE001
                    print(f"cleanup warning: {error}")
            self.sock.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="V1 UDP end-to-end PX4 SITL flow")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--drone-id", default="px4-drone-01")
    parser.add_argument("--altitude", type=float, default=1.0)
    args = parser.parse_args()
    try:
        SitlV1Flow(args.host, args.port, args.drone_id).run(args.altitude)
    except Exception as error:  # noqa: BLE001
        print(f"V1_SITL_FLOW_FAIL: {error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
