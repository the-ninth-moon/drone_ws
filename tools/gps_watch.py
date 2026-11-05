#!/usr/bin/env python3
"""Watch PX4 GPS quality against the EKF2 checks that gate GPS aiding.

PX4 will happily report a 3D fix (and blink the GPS LED) while still refusing
to *use* the GPS, because ``EKF2_GPS_CHECK`` only lets aiding start when every
enabled check passes for 10 s.  The failure is silent on the LED: no global
position, no Position mode, and MAVSDK answers ``COMMAND_DENIED`` to takeoff.

This prints those checks once a second so the environment can be compared:

    # attach to the running drone_px4_node (it owns the serial port)
    tools/gps_watch.py

    # node stopped: talk to the flight controller directly
    tools/gps_watch.py --uri serial:///dev/ttyACM0:921600

    # log to CSV while walking around / turning other equipment on
    tools/gps_watch.py --uri serial:///dev/ttyACM0:921600 --csv /tmp/gps.csv

Read the columns against the limits below; a value in parentheses means the
check is currently failing (`EKF2_GPS_CHECK` bit numbers in the header).
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import sys
import time

from mavsdk import System

# PX4 defaults (EKF2_REQ_*).  The checks are only enforced when the matching
# EKF2_GPS_CHECK bit is set; both are shown because a relaxed parameter set
# hides a bad antenna.
LIMITS = {
    "nsats": (6, "b0 sat count >= this"),
    "hdop": (2.5, "b1 PDOP/HDOP <= this"),
    "eph": (3.0, "b2 EPH <= this"),
    "epv": (5.0, "b3 EPV <= this"),
    "sacc": (0.5, "b4 speed accuracy <= this"),
}


def _fmt(value: float | None, limit: float | None = None, *, lower_is_bad: bool = False) -> str:
    if value is None:
        return "   --  "
    ok = True
    if limit is not None:
        ok = value >= limit if lower_is_bad else value <= limit
    mark = "" if ok or limit is None else "!"
    return f"{value:6.2f}{mark}"


async def _connect(args) -> System:
    if args.uri:
        drone = System(port=args.port)
        await drone.connect(system_address=args.uri)
    else:
        drone = System(mavsdk_server_address=args.server, port=args.port)
        await drone.connect()

    async def wait() -> None:
        async for state in drone.core.connection_state():
            if state.is_connected:
                return

    await asyncio.wait_for(wait(), timeout=args.timeout)
    return drone


async def _latest(stream, default=None):
    try:
        return await asyncio.wait_for(stream().__anext__(), timeout=5)
    except (asyncio.TimeoutError, StopAsyncIteration):
        return default


async def main(args) -> int:
    drone = await _connect(args)
    print(
        "  time      fix     sats(b0)  hdop(b1)  eph(b2)  epv(b3)  sacc(b4)  "
        "global local armable  mode",
        flush=True,
    )
    writer = None
    handle = None
    if args.csv:
        handle = open(args.csv, "w", newline="")
        writer = csv.writer(handle)
        writer.writerow(
            ["t_wall", "fix", "sats", "hdop", "vdop", "eph", "epv", "sacc",
             "global_ok", "local_ok", "armable", "mode"]
        )

    start = time.monotonic()
    try:
        while args.duration <= 0 or time.monotonic() - start < args.duration:
            raw = await _latest(drone.telemetry.raw_gps)
            info = await _latest(drone.telemetry.gps_info)
            health = await _latest(drone.telemetry.health)
            mode = await _latest(drone.telemetry.flight_mode)
            if raw is None or info is None:
                print("  waiting for GPS telemetry...", flush=True)
                await asyncio.sleep(args.interval)
                continue
            row = [
                time.strftime("%H:%M:%S"),
                str(info.fix_type).split(".")[-1][:8],
                _fmt(float(info.num_satellites), LIMITS["nsats"][0], lower_is_bad=True),
                _fmt(raw.hdop, LIMITS["hdop"][0]),
                _fmt(raw.horizontal_uncertainty_m, LIMITS["eph"][0]),
                _fmt(raw.vertical_uncertainty_m, LIMITS["epv"][0]),
                _fmt(raw.velocity_uncertainty_m_s, LIMITS["sacc"][0]),
                str(getattr(health, "is_global_position_ok", "?")),
                str(getattr(health, "is_local_position_ok", "?")),
                str(getattr(health, "is_armable", "?")),
                str(mode).split(".")[-1],
            ]
            print("  " + "  ".join(row), flush=True)
            if writer:
                writer.writerow([
                    time.time(), row[1], info.num_satellites, raw.hdop, raw.vdop,
                    raw.horizontal_uncertainty_m, raw.vertical_uncertainty_m,
                    raw.velocity_uncertainty_m_s,
                    getattr(health, "is_global_position_ok", None),
                    getattr(health, "is_local_position_ok", None),
                    getattr(health, "is_armable", None), row[10],
                ])
                handle.flush()
            await asyncio.sleep(args.interval)
    finally:
        if handle:
            handle.close()
    return 0


def _parse_args():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--uri", default="", help="connect directly, e.g. serial:///dev/ttyACM0:921600")
    parser.add_argument("--server", default="localhost", help="running mavsdk_server host")
    parser.add_argument("--port", type=int, default=50051)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--duration", type=float, default=0.0, help="seconds to run (0 = forever)")
    parser.add_argument("--csv", default="", help="also write a CSV log here")
    parser.add_argument("--timeout", type=float, default=15.0)
    return parser.parse_args()


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main(_parse_args())))
    except KeyboardInterrupt:
        sys.exit(0)
