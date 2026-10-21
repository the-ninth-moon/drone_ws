"""A manual UDP Control Protocol V1 Hub for LAN/SITL acceptance.

It is intentionally a test controller, not the future drone_server Hub.  It
waits for the agent's hello/control_window messages, maintains the V1 lease,
and accepts simple commands from stdin.  It has no ROS or MAVSDK dependency.
"""

from __future__ import annotations

import argparse
import json
import select
import socket
import sys
import time
import uuid
from dataclasses import dataclass
from typing import Any

from .v1_contract import build_message, parse_message, validate_message


@dataclass
class Agent:
    address: tuple[str, int]
    session_id: str
    window_id: str | None = None
    lease_id: str | None = None


class ManualHub:
    def __init__(self, bind_host: str, port: int, drone_id: str, *, verbose: bool = True) -> None:
        self.drone_id = drone_id
        self.session_id = str(uuid.uuid4())
        self.sequence = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_host, port))
        self.sock.setblocking(False)
        self.agent: Agent | None = None
        self._last_heartbeat = 0.0
        self.verbose = verbose
        print(f"V1 test Hub session={self.session_id} listening on {bind_host}:{port}")

    def _next_sequence(self) -> int:
        self.sequence += 1
        return self.sequence

    def send(self, kind: str, data: dict[str, Any]) -> None:
        if self.agent is None:
            print("waiting for agent hello and control_window")
            return
        wire = build_message(kind, self.drone_id, self.session_id, self._next_sequence(), data)
        self.sock.sendto(wire, self.agent.address)
        print(f"→ {kind} seq={self.sequence}")

    def _target(self, *, lease: bool = False) -> dict[str, Any] | None:
        if self.agent is None or self.agent.window_id is None:
            print("waiting for a current control_window")
            return None
        data = {"target_session_id": self.agent.session_id, "window_id": self.agent.window_id}
        if lease:
            if self.agent.lease_id is None:
                print("acquire control first")
                return None
            data["lease_id"] = self.agent.lease_id
        return data

    def receive(self) -> None:
        while True:
            try:
                raw, address = self.sock.recvfrom(65535)
            except BlockingIOError:
                return
            message, error = parse_message(raw)
            if message is None:
                print(f"← invalid packet from {address}: {error}")
                continue
            valid, reason = validate_message(message)
            if not valid:
                print(f"← invalid V1 packet from {address}: {reason}")
                continue
            if message["drone_id"] != self.drone_id:
                continue
            kind, data = message["type"], message["data"]
            if kind == "hello":
                previous = self.agent
                self.agent = Agent(
                    address, message["session_id"],
                    previous.window_id if previous and previous.session_id == message["session_id"] else None,
                    previous.lease_id if previous and previous.session_id == message["session_id"] else None,
                )
                print(f"← hello agent_session={message['session_id']} capabilities={data['capabilities']}")
            elif kind == "control_window" and self.agent and message["session_id"] == self.agent.session_id:
                self.agent.window_id = data["window_id"]
            elif kind == "command_result":
                if "lease_id" in data:
                    self.agent.lease_id = data["lease_id"]
                print(f"← result {data['status']}/{data['code']}: {data['message']}")
            elif kind == "error":
                print(f"← error {data['code']}: {data['message']}")
            elif kind == "heartbeat_response":
                print(f"← heartbeat lease_active={data['lease_active']}")
            elif kind in {"vehicle_state", "telemetry", "battery"} and self.verbose:
                print(f"← {kind} {json.dumps(data, ensure_ascii=False)}")

    def heartbeat(self) -> None:
        target = self._target()
        if target is None:
            return
        target["lease_id"] = self.agent.lease_id if self.agent else None
        self.send("heartbeat", target)

    def command(self, line: str) -> None:
        words = line.split()
        if not words:
            return
        name = words[0]
        if name in {"quit", "exit"}:
            raise EOFError
        if name == "acquire":
            target = self._target()
            if target:
                self.send("control_acquire", target)
            return
        if name == "release":
            target = self._target(lease=True)
            if target:
                self.send("control_release", target)
            return
        if name in {"arm", "disarm", "land", "reboot", "velocity_control_start", "velocity_control_stop"}:
            target = self._target(lease=True)
            if target:
                target["action"] = name
                self.send("action", target)
            return
        if name == "takeoff":
            target = self._target(lease=True)
            if target:
                target.update(action="takeoff", relative_altitude_m=float(words[1]))
                self.send("action", target)
            return
        if name == "goto":
            target = self._target(lease=True)
            if target:
                target.update(action="goto", x_m=float(words[1]), y_m=float(words[2]))
                if len(words) > 3:
                    target["z_m"] = float(words[3])
                self.send("action", target)
            return
        if name == "velocity":
            target = self._target(lease=True)
            if target:
                forward, right, up, yaw = map(float, words[1:5])
                target.update(forward_m_s=forward, right_m_s=right, up_m_s=up, yaw_clockwise_rad_s=yaw)
                self.send("velocity_body", target)
            return
        print("commands: acquire, release, arm, disarm, takeoff <m>, land, reboot, velocity_control_start, velocity_control_stop, velocity <f> <r> <u> <yaw>, goto <x> <y> [z], quit")

    def run(self) -> None:
        print("commands: acquire, arm, takeoff 2, velocity_control_start, velocity 0 0 0 0, goto 12 -3 2, land, release, quit")
        try:
            while True:
                self.receive()
                now = time.monotonic()
                if self.agent and now - self._last_heartbeat >= 1.0:
                    self._last_heartbeat = now
                    self.heartbeat()
                ready, _, _ = select.select([sys.stdin], [], [], 0.05)
                if ready:
                    self.command(sys.stdin.readline().strip())
        except (EOFError, KeyboardInterrupt):
            pass
        finally:
            self.sock.close()

    def acquire_once(self, timeout_s: float = 5.0) -> bool:
        """Smoke-test hello/window/acquire/result without sending flight actions."""
        deadline = time.monotonic() + timeout_s
        sent = False
        while time.monotonic() < deadline:
            self.receive()
            if self.agent and self.agent.window_id and not sent:
                self.command("acquire")
                sent = True
            if self.agent and self.agent.lease_id:
                print("PASS: V1 hello/window/control_acquire/lease_result")
                self.sock.close()
                return True
            time.sleep(0.02)
        self.sock.close()
        print("FAIL: timed out waiting for V1 control lease")
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description="manual UDP Control Protocol V1 Hub")
    parser.add_argument("--bind-host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--drone-id", default="px4-drone-01")
    parser.add_argument("--acquire-once", action="store_true", help="run only hello/window/acquire smoke test")
    args = parser.parse_args()
    hub = ManualHub(args.bind_host, args.port, args.drone_id, verbose=not args.acquire_once)
    if args.acquire_once:
        return 0 if hub.acquire_once() else 1
    hub.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
