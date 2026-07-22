"""v1 UDP/JSON protocol message encoding and decoding.

Pure functions with zero external dependencies — no ROS, no UDP, no asyncio.
Every encode function returns complete JSON bytes ready to put on the wire.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any


_MAX_DATAGRAM = 4096


# ---------------------------------------------------------------------------
# Parse & validate
# ---------------------------------------------------------------------------

def parse_message(raw: bytes) -> dict[str, Any] | None:
    """Parse raw UDP payload into a message dict.

    Returns ``None`` for any input that cannot be safely decoded.
    """
    if not raw:
        return None
    if len(raw) > _MAX_DATAGRAM:
        return None
    try:
        data = raw.decode("utf-8")
    except UnicodeDecodeError:
        return None
    try:
        msg = json.loads(data)
    except (json.JSONDecodeError, TypeError):
        return None
    if not isinstance(msg, dict):
        return None
    return msg


def validate_message(msg: dict[str, Any]) -> tuple[bool, str]:
    """Check that *msg* has the minimum required fields and types.

    Returns ``(valid, reason)``.
    """
    for field in ("version", "type", "drone_id", "session_id", "sequence"):
        if field not in msg:
            return False, f"missing field: {field}"
    if not isinstance(msg["version"], int):
        return False, "version must be an integer"
    if msg["version"] != 1:
        return False, f"unsupported version: {msg['version']}"
    if not isinstance(msg["type"], str):
        return False, "type must be a string"
    if not isinstance(msg["drone_id"], str):
        return False, "drone_id must be a string"
    if not isinstance(msg["session_id"], str):
        return False, "session_id must be a string"
    if not isinstance(msg["sequence"], int):
        return False, "sequence must be an integer"
    if not isinstance(msg.get("timestamp_ms"), (int, float)):
        return False, "timestamp_ms must be a number"
    if "data" in msg and not isinstance(msg["data"], dict):
        return False, "data must be an object"
    return True, "ok"


# ---------------------------------------------------------------------------
# Low-level helpers
# ---------------------------------------------------------------------------

def _build(
    msg_type: str,
    drone_id: str,
    session_id: str,
    sequence: int,
    data: dict[str, Any] | None = None,
    *,
    version: int = 1,
    timestamp_ms: int | None = None,
) -> bytes:
    """Assemble a complete v1 message as UTF-8 JSON bytes."""
    if timestamp_ms is None:
        timestamp_ms = int(time.time() * 1000)
    payload: dict[str, Any] = {
        "version": version,
        "type": msg_type,
        "drone_id": drone_id,
        "session_id": session_id,
        "sequence": sequence,
        "timestamp_ms": timestamp_ms,
    }
    if data is not None:
        payload["data"] = data
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


# ---------------------------------------------------------------------------
# Outbound message encoders (onboard → phone)
# ---------------------------------------------------------------------------

def encode_hello(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    vehicle: str = "PX4",
    hostname: str = "",
    ssh_port: int = 22,
    capabilities: list[str] | None = None,
) -> bytes:
    """Build the periodic ``hello`` registration message."""
    data: dict[str, Any] = {
        "vehicle": vehicle,
        "hostname": hostname,
        "ssh_port": ssh_port,
        "capabilities": capabilities or [],
    }
    return _build("hello", drone_id, session_id, sequence, data)


def encode_heartbeat_response(
    drone_id: str,
    session_id: str,
    sequence: int,
) -> bytes:
    """Reply to a phone heartbeat."""
    return _build("heartbeat_response", drone_id, session_id, sequence, {})


def encode_command_ack(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    request_session_id: str,
    request_sequence: int,
) -> bytes:
    """Acknowledge receipt of a discrete action."""
    return _build(
        "command_ack",
        drone_id,
        session_id,
        sequence,
        {
            "request_session_id": request_session_id,
            "request_sequence": request_sequence,
        },
    )


def encode_command_result(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    request_session_id: str,
    request_sequence: int,
    success: bool,
    message: str = "",
) -> bytes:
    """Report the outcome of a discrete action."""
    return _build(
        "command_result",
        drone_id,
        session_id,
        sequence,
        {
            "request_session_id": request_session_id,
            "request_sequence": request_sequence,
            "success": success,
            "message": message,
        },
    )


def encode_vehicle_state(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    connected: bool = False,
    armed: bool = False,
    in_air: bool = False,
    landed: bool = True,
    offboard: bool = False,
    failsafe: bool = False,
    flight_mode: str = "UNKNOWN",
    status: str = "starting",
    relative_altitude_m: float = 0.0,
) -> bytes:
    """Encode the 5 Hz vehicle state report."""
    return _build(
        "vehicle_state",
        drone_id,
        session_id,
        sequence,
        {
            "connected": connected,
            "armed": armed,
            "in_air": in_air,
            "landed": landed,
            "offboard": offboard,
            "failsafe": failsafe,
            "flight_mode": flight_mode,
            "status": status,
            "relative_altitude_m": relative_altitude_m,
        },
    )


def encode_telemetry(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    latitude_deg: float | None = None,
    longitude_deg: float | None = None,
    absolute_altitude_m: float | None = None,
    position_enu_m: dict[str, float] | None = None,
    velocity_enu_m_s: dict[str, float] | None = None,
) -> bytes:
    """Encode the 10 Hz telemetry report.

    Fields that are ``None`` are omitted from ``data`` entirely.
    """
    data: dict[str, Any] = {}
    if latitude_deg is not None:
        data["latitude_deg"] = latitude_deg
    if longitude_deg is not None:
        data["longitude_deg"] = longitude_deg
    if absolute_altitude_m is not None:
        data["absolute_altitude_m"] = absolute_altitude_m
    if position_enu_m is not None:
        data["position_enu_m"] = position_enu_m
    if velocity_enu_m_s is not None:
        data["velocity_enu_m_s"] = velocity_enu_m_s
    return _build("telemetry", drone_id, session_id, sequence, data)


def encode_battery(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    voltage_v: float = 0.0,
    current_a: float = 0.0,
    remaining_percent: float = 0.0,
) -> bytes:
    """Encode the 1 Hz battery report."""
    return _build(
        "battery",
        drone_id,
        session_id,
        sequence,
        {
            "voltage_v": voltage_v,
            "current_a": current_a,
            "remaining_percent": remaining_percent,
        },
    )


def encode_error(
    drone_id: str,
    session_id: str,
    sequence: int,
    *,
    code: str,
    message: str = "",
) -> bytes:
    """Encode a general protocol error."""
    return _build(
        "error",
        drone_id,
        session_id,
        sequence,
        {"code": code, "message": message},
    )


# ---------------------------------------------------------------------------
# Velocity helpers
# ---------------------------------------------------------------------------

def clamp_velocity(
    forward: float,
    right: float,
    up: float,
    yaw_clockwise: float,
    *,
    max_forward: float = 3.0,
    max_right: float = 3.0,
    max_up: float = 1.0,
    max_yaw: float = 1.5,
) -> tuple[float, float, float, float]:
    """Clamp each velocity axis to the configured limit."""
    return (
        max(-max_forward, min(max_forward, forward)),
        max(-max_right, min(max_right, right)),
        max(-max_up, min(max_up, up)),
        max(-max_yaw, min(max_yaw, yaw_clockwise)),
    )


def velocity_to_ros(
    forward_m_s: float,
    right_m_s: float,
    up_m_s: float,
    yaw_clockwise_rad_s: float,
) -> tuple[float, float, float, float]:
    """Convert phone body-frame velocity to ROS FLU Twist values.

    Phone protocol   →  ROS /drone/cmd_vel (frame_id="base_link")
    -------------------------------------------------------------
    forward          →  linear.x
    right            →  linear.y  = -right
    up               →  linear.z
    yaw clockwise    →  angular.z = -yaw_clockwise
    """
    return (
        forward_m_s,
        -right_m_s,
        up_m_s,
        -yaw_clockwise_rad_s,
    )


def validate_velocity(values: tuple[float, ...]) -> bool:
    """Return True if all values are finite and reasonable."""
    return all(math.isfinite(v) and abs(v) < 1000.0 for v in values)
