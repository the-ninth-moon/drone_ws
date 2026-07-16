"""Output formatting: human-readable and JSON."""

import json
import sys


def print_result(data: dict, json_mode: bool = False):
    """Print a command result as either JSON or human-readable."""
    if json_mode:
        print(json.dumps(data, indent=2, default=str))
    else:
        if "error" in data:
            print(f"[ERROR] {data['error']}", file=sys.stderr)
        for key, value in data.items():
            if key == "error":
                continue
            print(f"  {key}: {value}")


def print_status(data: dict, json_mode: bool = False):
    """Print drone status in a readable format."""
    if json_mode:
        print(json.dumps(data, indent=2, default=str))
        return
    print("=== Drone Status ===")
    print(f"  Connected:   {data.get('connected', 'N/A')}")
    print(f"  Flight Mode: {data.get('flight_mode', 'N/A')}")
    print(f"  Armed:       {data.get('armed', 'N/A')}")
    print(f"  Landed:      {data.get('landed_state', 'N/A')}")
    print(f"  Failsafe:    {data.get('failsafe', 'N/A')}")
    print(f"  GPS Valid:   {data.get('gps_valid', 'N/A')}")
    print(f"  Pos Valid:   {data.get('position_valid', 'N/A')}")
    print(f"  Sys Status:  {data.get('system_status', 'N/A')}")
    print(f"  Control:     {data.get('control_state', 'N/A')}")
    if data.get('has_active_lease'):
        print(f"  Lease:       {data.get('active_requester', 'N/A')} (pri={data.get('active_priority', 'N/A')})")


def print_telemetry(data: dict, json_mode: bool = False):
    """Print telemetry data."""
    if json_mode:
        print(json.dumps(data, indent=2, default=str))
        return
    for key, value in data.items():
        print(f"  {key}: {value}")


def print_action_feedback(feedback, json_mode: bool = False):
    """Print action feedback (takeoff/land)."""
    if json_mode:
        print(json.dumps(feedback, indent=2, default=str))
        return
    parts = []
    if hasattr(feedback, 'current_altitude'):
        parts.append(f"alt={feedback.current_altitude:.2f}m")
    if hasattr(feedback, 'phase'):
        parts.append(f"phase={feedback.phase}")
    if hasattr(feedback, 'landed_state'):
        parts.append(f"landed_state={feedback.landed_state}")
    print(f"  [{', '.join(parts)}]")
