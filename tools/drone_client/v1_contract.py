"""Pure UDP Control Protocol v1 wire-contract helpers.

This module deliberately has no ROS, socket, or asyncio dependency.  It is
the single parser/validator used by the onboard bridge before a packet can
reach a control handler.  It rejects the legacy phone format rather than
trying to infer its intent from fields such as ``altitude_m`` or ``offboard``.
"""

from __future__ import annotations

import json
import math
import re
import time
import uuid
from typing import Any

VERSION = 1
# The V1 fixtures and transport contract cap a single UDP payload at 1200 B
# to avoid IP fragmentation on normal LAN paths.
MAX_DATAGRAM_BYTES = 1200
MAX_DEPTH = 16
MAX_SEQUENCE = 9_007_199_254_740_991
WINDOW_VALID_FOR_MS = 300

MESSAGE_TYPES = frozenset({
    "hello", "control_window", "heartbeat", "heartbeat_response",
    "control_acquire", "control_release", "action", "velocity_body",
    "command_ack", "command_result", "vehicle_state", "telemetry",
    "battery", "error",
})
ACTIONS = frozenset({
    "arm", "disarm", "takeoff", "land", "reboot",
    "velocity_control_start", "velocity_control_stop", "goto",
})
# Maximum |x| / |y| for a goto goal, and the accepted altitude band.  The
# onboard agent may enforce tighter limits from its own configuration.
MAX_GOTO_ABS_M = 1000.0
MIN_GOTO_ALTITUDE_M = 0.5
MAX_GOTO_ALTITUDE_M = 20.0
CAPABILITIES = ACTIONS | {"velocity_body"}
RESULT_STATUS_CODES = {
    "accepted": {"ACCEPTED"},
    "already_satisfied": {"ALREADY_SATISFIED"},
    "rejected": {
        "UNSUPPORTED_VERSION", "UNSUPPORTED_MESSAGE", "UNSUPPORTED_ACTION",
        "BAD_MESSAGE", "OUT_OF_RANGE", "TARGET_MISMATCH", "SESSION_MISMATCH",
        "LEASE_BUSY", "LEASE_NOT_HELD", "LEASE_INVALID", "WINDOW_EXPIRED",
        "REQUEST_CONFLICT", "NOT_CONNECTED", "STATE_UNAVAILABLE", "NOT_ARMABLE",
        "NOT_ARMED", "NOT_AIRBORNE", "ALREADY_AIRBORNE", "NOT_LANDED",
        "CONTROL_NOT_READY", "CONTROL_INACTIVE", "LANDING_IN_PROGRESS", "BUSY",
        "RESOURCE_EXHAUSTED", "SERVICE_UNAVAILABLE",
    },
    "failed": {"EXECUTION_FAILED"},
    "unknown": {"RESULT_UNKNOWN"},
}
ERROR_CODES = frozenset().union(*RESULT_STATUS_CODES.values()) - {
    "ACCEPTED", "ALREADY_SATISFIED"
}
_DRONE_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
_UUID4 = re.compile(
    r"^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$"
)


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _uuid4(value: Any) -> bool:
    return isinstance(value, str) and bool(_UUID4.fullmatch(value))


def _json_depth(value: Any, depth: int = 1) -> int:
    if not isinstance(value, (dict, list)):
        return depth
    if not value:
        return depth
    return max(_json_depth(item, depth + 1) for item in (value.values() if isinstance(value, dict) else value))


def _no_duplicate_object_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def parse_message(raw: bytes) -> tuple[dict[str, Any] | None, str | None]:
    """Decode one datagram while enforcing the wire-level safety limits."""
    if not raw:
        return None, "empty datagram"
    if len(raw) > MAX_DATAGRAM_BYTES:
        return None, "datagram exceeds 1200 bytes"
    try:
        text = raw.decode("utf-8")
        message = json.loads(text, object_pairs_hook=_no_duplicate_object_pairs)
    except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
        return None, f"invalid JSON: {exc}"
    if not isinstance(message, dict):
        return None, "top-level value must be an object"
    if _json_depth(message) > MAX_DEPTH:
        return None, "JSON nesting exceeds 16 levels"
    return message, None


def _require(data: dict[str, Any], fields: tuple[str, ...]) -> str | None:
    for field in fields:
        if field not in data:
            return f"missing data.{field}"
    return None


def _request_target(data: dict[str, Any], *, lease: bool = False) -> str | None:
    fields = ("target_session_id", "window_id") + (("lease_id",) if lease else ())
    missing = _require(data, fields)
    if missing:
        return missing
    for field in fields:
        if not _uuid4(data[field]):
            return f"data.{field} must be a lowercase UUID v4"
    return None


def _validate_data(message_type: str, data: dict[str, Any]) -> str | None:
    if message_type == "hello":
        missing = _require(data, ("role", "vehicle", "hostname", "capabilities", "limits"))
        if missing:
            return missing
        if data["role"] != "vehicle_agent":
            return "data.role must be vehicle_agent"
        if not all(isinstance(data[key], str) and 1 <= len(data[key]) <= limit for key, limit in (("vehicle", 32), ("hostname", 64))):
            return "data.vehicle or data.hostname is invalid"
        if not isinstance(data["capabilities"], list) or len(data["capabilities"]) > 16:
            return "data.capabilities is invalid"
        if len(set(data["capabilities"])) != len(data["capabilities"]) or not set(data["capabilities"]).issubset(CAPABILITIES):
            return "data.capabilities contains unsupported or duplicate values"
        if not isinstance(data["limits"], dict):
            return "data.limits must be an object"
        limits = data["limits"]
        if set(("takeoff_relative_altitude_m", "velocity_body")) - set(limits):
            return "data.limits is incomplete"
        takeoff = limits["takeoff_relative_altitude_m"]
        if takeoff is not None:
            if not isinstance(takeoff, dict) or not all(_finite_number(takeoff.get(key)) for key in ("min", "max")):
                return "invalid takeoff limit"
            if not 0.5 <= takeoff["min"] <= takeoff["max"] <= 20:
                return "invalid takeoff limit"
        velocity = limits["velocity_body"]
        if velocity is not None:
            fields = ("max_forward_m_s", "max_right_m_s", "max_up_m_s", "max_yaw_rate_rad_s")
            if not isinstance(velocity, dict) or velocity.get("timeout_ms") != WINDOW_VALID_FOR_MS:
                return "invalid velocity limit"
            if not all(_finite_number(velocity.get(key)) and 0 < velocity[key] < 1000 for key in fields):
                return "invalid velocity limit"
        capabilities = set(data["capabilities"])
        if "velocity_body" in capabilities:
            if not {"velocity_control_start", "velocity_control_stop", "land"}.issubset(capabilities):
                return "velocity_body capability requires start, stop, and land"
            if velocity is None:
                return "velocity_body capability requires velocity limits"
        if "takeoff" in capabilities and takeoff is None:
            return "takeoff capability requires takeoff limits"
        return None
    if message_type == "control_window":
        if _require(data, ("window_id", "valid_for_ms")):
            return "control_window requires window_id and valid_for_ms"
        return None if _uuid4(data["window_id"]) and data["valid_for_ms"] == WINDOW_VALID_FOR_MS else "invalid control_window"
    if message_type == "heartbeat":
        err = _request_target(data)
        return err if err or data.get("lease_id") is None or _uuid4(data.get("lease_id")) else "data.lease_id is invalid"
    if message_type in {"control_acquire"}:
        return _request_target(data)
    if message_type in {"control_release", "velocity_body"}:
        err = _request_target(data, lease=True)
        if err or message_type != "velocity_body":
            return err
        fields = ("forward_m_s", "right_m_s", "up_m_s", "yaw_clockwise_rad_s")
        missing = _require(data, fields)
        if missing:
            return missing
        if any(key in data for key in ("left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y")):
            return "legacy stick axes are not supported"
        return None if all(_finite_number(data[f]) and -1000 < data[f] < 1000 for f in fields) else "velocity values must be finite and within (-1000, 1000)"
    if message_type == "action":
        err = _request_target(data, lease=True)
        if err:
            return err
        if "altitude_m" in data:
            return "legacy data.altitude_m is not supported"
        action = data.get("action")
        if action not in ACTIONS:
            return "unsupported action"
        altitude = data.get("relative_altitude_m")
        if action == "takeoff":
            return None if _finite_number(altitude) and 0.5 <= altitude <= 20 else "takeoff requires relative_altitude_m in [0.5, 20]"
        if action == "goto":
            missing = _require(data, ("x_m", "y_m"))
            if missing:
                return missing
            if not _finite_number(data["x_m"]) or not _finite_number(data["y_m"]):
                return "goto requires finite x_m and y_m"
            if abs(data["x_m"]) > MAX_GOTO_ABS_M or abs(data["y_m"]) > MAX_GOTO_ABS_M:
                return f"goto x_m/y_m must be within +/-{MAX_GOTO_ABS_M:g} m"
            z = data.get("z_m")
            if z is not None and not (_finite_number(z) and MIN_GOTO_ALTITUDE_M <= z <= MAX_GOTO_ALTITUDE_M):
                return "goto z_m must be within [0.5, 20]"
            if "relative_altitude_m" in data:
                return "relative_altitude_m is not valid for goto"
            return None
        if "relative_altitude_m" in data:
            return "relative_altitude_m is only valid for takeoff"
        if any(field in data for field in ("x_m", "y_m", "z_m")):
            return "goto parameters are only valid for the goto action"
        return None
    if message_type in {"command_ack", "heartbeat_response"}:
        missing = _require(data, ("request_session_id", "request_sequence"))
        if missing:
            return missing
        if not _uuid4(data["request_session_id"]) or not _is_int(data["request_sequence"]) or not 1 <= data["request_sequence"] <= MAX_SEQUENCE:
            return "invalid request correlation"
        return None if message_type == "command_ack" or isinstance(data.get("lease_active"), bool) else "heartbeat_response requires lease_active"
    if message_type == "command_result":
        missing = _require(data, ("request_session_id", "request_sequence", "status", "code", "message"))
        if missing:
            return missing
        if not _uuid4(data["request_session_id"]) or not _is_int(data["request_sequence"]):
            return "invalid request correlation"
        if data["status"] not in RESULT_STATUS_CODES or data["code"] not in RESULT_STATUS_CODES[data["status"]]:
            return "invalid command_result status/code"
        if "success" in data:
            return "legacy command_result.success is not supported"
        return None if isinstance(data["message"], str) and len(data["message"]) <= 160 else "invalid command_result message"
    if message_type == "error":
        if _require(data, ("code", "message")):
            return "error requires code and message"
        if data["code"] not in ERROR_CODES or not isinstance(data["message"], str) or len(data["message"]) > 160:
            return "invalid error"
        has_session, has_sequence = "request_session_id" in data, "request_sequence" in data
        if has_session != has_sequence:
            return "error request correlation must be complete"
        return None
    if message_type == "vehicle_state":
        fields = (
            "sample_timestamp_ms", "sample_age_ms", "connected", "armed", "in_air", "landed",
            "velocity_control_active", "velocity_control_ready", "failsafe", "armable", "flight_mode",
            "status", "relative_altitude_m",
        )
        missing = _require(data, fields)
        if missing:
            return missing
        if not isinstance(data["connected"], bool) or data["status"] not in {"starting", "connected", "disconnected", "degraded"}:
            return "invalid vehicle state"
        nullable_bools = ("armed", "in_air", "landed", "velocity_control_active", "velocity_control_ready", "failsafe", "armable")
        if not all(value is None or isinstance(value, bool) for value in (data[field] for field in nullable_bools)):
            return "invalid nullable vehicle state boolean"
        if data["in_air"] is True and data["landed"] is True:
            return "in_air and landed cannot both be true"
        if "offboard" in data:
            return "legacy vehicle_state.offboard is not supported"
        if data["flight_mode"] is not None and (not isinstance(data["flight_mode"], str) or not 1 <= len(data["flight_mode"]) <= 64):
            return "invalid flight_mode"
        error = _validate_sample_fields(data, nullable_age=True)
        if error:
            return error
        return None if data["sample_age_ms"] is None or data["sample_age_ms"] <= 1000 else "vehicle_state is stale"
    if message_type == "telemetry":
        error = _validate_sample_fields(data, nullable_age=False)
        if error:
            return error
        groups = ("position_enu_m", "velocity_enu_m_s", "gps")
        if not any(group in data for group in groups):
            return "telemetry requires a position, velocity, or gps group"
        for group in ("position_enu_m", "velocity_enu_m_s"):
            if group in data and not _validate_vector(data[group]):
                return f"invalid {group}"
        if "gps" in data:
            gps = data["gps"]
            if not isinstance(gps, dict) or not all(_finite_number(gps.get(key)) for key in ("latitude_deg", "longitude_deg", "absolute_altitude_m")):
                return "invalid gps"
            if not -90 <= gps["latitude_deg"] <= 90 or not -180 <= gps["longitude_deg"] <= 180:
                return "invalid gps"
        return None if data["sample_age_ms"] <= 1000 else "telemetry is stale"
    if message_type == "battery":
        fields = ("sample_timestamp_ms", "sample_age_ms", "voltage_v", "current_a", "remaining_percent")
        missing = _require(data, fields)
        if missing:
            return missing
        error = _validate_sample_fields(data, nullable_age=False)
        if error:
            return error
        values = (data["voltage_v"], data["current_a"], data["remaining_percent"])
        if not any(value is not None for value in values):
            return "battery requires at least one value"
        if any(value is not None and not _finite_number(value) for value in values):
            return "invalid battery value"
        if data["voltage_v"] is not None and data["voltage_v"] < 0:
            return "invalid battery voltage"
        if data["remaining_percent"] is not None and not 0 <= data["remaining_percent"] <= 100:
            return "invalid battery remaining_percent"
        return None if data["sample_age_ms"] <= 5000 else "battery is stale"
    return "unsupported message type"


def _validate_sample_fields(data: dict[str, Any], *, nullable_age: bool) -> str | None:
    timestamp, age = data.get("sample_timestamp_ms"), data.get("sample_age_ms")
    if timestamp is not None and (not _is_int(timestamp) or not 0 <= timestamp <= MAX_SEQUENCE):
        return "invalid sample_timestamp_ms"
    if age is None:
        return None if nullable_age else "sample_age_ms cannot be null"
    return None if _is_int(age) and 0 <= age <= MAX_SEQUENCE else "invalid sample_age_ms"


def _validate_vector(value: Any) -> bool:
    return isinstance(value, dict) and all(_finite_number(value.get(axis)) for axis in ("east", "north", "up"))


def validate_message(message: dict[str, Any]) -> tuple[bool, str]:
    """Validate the complete V1 envelope and type-specific control payload."""
    try:
        if len(json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8")) > MAX_DATAGRAM_BYTES:
            return False, "datagram exceeds 1200 bytes"
    except (TypeError, ValueError):
        return False, "message is not JSON-serializable"
    if _json_depth(message) > MAX_DEPTH:
        return False, "JSON nesting exceeds 16 levels"
    if any(key in message for key in ("command_id", "command", "client_id", "payload")):
        return False, "legacy envelope field is not supported"
    required = ("version", "type", "drone_id", "session_id", "sequence", "timestamp_ms", "data")
    missing = _require(message, required)
    if missing:
        return False, missing.replace("data.", "")
    if not _is_int(message["version"]) or message["version"] != VERSION:
        return False, "unsupported version"
    if not isinstance(message["type"], str) or message["type"] not in MESSAGE_TYPES:
        return False, "unsupported message type"
    if not isinstance(message["drone_id"], str) or not _DRONE_ID.fullmatch(message["drone_id"]):
        return False, "invalid drone_id"
    if not _uuid4(message["session_id"]):
        return False, "invalid session_id"
    for field in ("sequence", "timestamp_ms"):
        if not _is_int(message[field]) or not (1 <= message[field] <= MAX_SEQUENCE if field == "sequence" else 0 <= message[field] <= MAX_SEQUENCE):
            return False, f"invalid {field}"
    if not isinstance(message["data"], dict):
        return False, "data must be an object"
    error = _validate_data(message["type"], message["data"])
    return (error is None, error or "ok")


def build_message(message_type: str, drone_id: str, session_id: str, sequence: int, data: dict[str, Any], *, timestamp_ms: int | None = None) -> bytes:
    """Build canonical UTF-8 JSON after validating the exact V1 message."""
    message = {
        "version": VERSION,
        "type": message_type,
        "drone_id": drone_id,
        "session_id": session_id,
        "sequence": sequence,
        "timestamp_ms": int(time.time() * 1000) if timestamp_ms is None else timestamp_ms,
        "data": data,
    }
    valid, reason = validate_message(message)
    if not valid:
        raise ValueError(reason)
    return json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8")


def new_uuid() -> str:
    return str(uuid.uuid4())


def clamp_velocity(
    forward: float, right: float, up: float, yaw_clockwise: float, *, max_forward: float,
    max_right: float, max_up: float, max_yaw: float,
) -> tuple[float, float, float, float]:
    return (
        max(-max_forward, min(max_forward, forward)),
        max(-max_right, min(max_right, right)),
        max(-max_up, min(max_up, up)),
        max(-max_yaw, min(max_yaw, yaw_clockwise)),
    )


def velocity_to_ros(
    forward_m_s: float, right_m_s: float, up_m_s: float, yaw_clockwise_rad_s: float,
) -> tuple[float, float, float, float]:
    """Map V1 body-right/clockwise axes to the ROS FLU convention."""
    return forward_m_s, -right_m_s, up_m_s, -yaw_clockwise_rad_s


def encode_hello(
    drone_id: str, session_id: str, sequence: int, *, vehicle: str, hostname: str,
    capabilities: list[str], limits: dict[str, Any], ssh_port: int | None = None,
) -> bytes:
    data: dict[str, Any] = {
        "role": "vehicle_agent", "vehicle": vehicle, "hostname": hostname,
        "capabilities": capabilities, "limits": limits,
    }
    if ssh_port is not None:
        data["ssh_port"] = ssh_port
    return build_message("hello", drone_id, session_id, sequence, data)


def encode_control_window(drone_id: str, session_id: str, sequence: int, window_id: str) -> bytes:
    return build_message("control_window", drone_id, session_id, sequence, {
        "window_id": window_id, "valid_for_ms": WINDOW_VALID_FOR_MS,
    })


def encode_heartbeat_response(
    drone_id: str, session_id: str, sequence: int, *, request_session_id: str,
    request_sequence: int, lease_active: bool,
) -> bytes:
    return build_message("heartbeat_response", drone_id, session_id, sequence, {
        "request_session_id": request_session_id,
        "request_sequence": request_sequence,
        "lease_active": lease_active,
    })


def encode_command_ack(
    drone_id: str, session_id: str, sequence: int, *, request_session_id: str,
    request_sequence: int,
) -> bytes:
    return build_message("command_ack", drone_id, session_id, sequence, {
        "request_session_id": request_session_id,
        "request_sequence": request_sequence,
    })


def encode_command_result(
    drone_id: str, session_id: str, sequence: int, *, request_session_id: str,
    request_sequence: int, status: str, code: str, message: str, lease_id: str | None = None,
) -> bytes:
    data: dict[str, Any] = {
        "request_session_id": request_session_id,
        "request_sequence": request_sequence,
        "status": status,
        "code": code,
        "message": message[:160],
    }
    if lease_id is not None:
        data["lease_id"] = lease_id
    return build_message("command_result", drone_id, session_id, sequence, data)


def encode_error(
    drone_id: str, session_id: str, sequence: int, *, code: str, message: str,
    request_session_id: str | None = None, request_sequence: int | None = None,
) -> bytes:
    data: dict[str, Any] = {"code": code, "message": message[:160]}
    if request_session_id is not None and request_sequence is not None:
        data.update(request_session_id=request_session_id, request_sequence=request_sequence)
    return build_message("error", drone_id, session_id, sequence, data)


def encode_vehicle_state(
    drone_id: str, session_id: str, sequence: int, data: dict[str, Any],
) -> bytes:
    return build_message("vehicle_state", drone_id, session_id, sequence, data)


def encode_telemetry(drone_id: str, session_id: str, sequence: int, data: dict[str, Any]) -> bytes:
    return build_message("telemetry", drone_id, session_id, sequence, data)


def encode_battery(drone_id: str, session_id: str, sequence: int, data: dict[str, Any]) -> bytes:
    return build_message("battery", drone_id, session_id, sequence, data)
