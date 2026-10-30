#!/usr/bin/env python3
"""Read or apply the PX4 EKF2 parameters needed for VINS external vision.

By default it only *reads* the parameters from the running `drone_px4_node`
MAVSDK server (``localhost:50051``), which is safe while the vehicle is armed.

Examples
--------
    # show the current values
    tools/vins_px4_params.py

    # preview the indoor preset (no writes)
    tools/vins_px4_params.py --preset indoor

    # apply it (EKF2_HGT_REF needs a PX4 reboot afterwards)
    tools/vins_px4_params.py --preset indoor --apply

    # outdoor: VIO aids position/velocity, GPS keeps the height/heading reference
    tools/vins_px4_params.py --preset outdoor --apply

    # back to GPS-only flight (no onboard computer / VINS / external vision)
    tools/vins_px4_params.py --preset gps --apply --reboot

    # single config for both: GPS when present, VINS when present, fused when both
    tools/vins_px4_params.py --preset hybrid --apply --reboot

    # VINS horizontal only (barometric height, GPS off)
    tools/vins_px4_params.py --preset vins --apply --reboot

    # camera/IMU lever arm relative to the vehicle CoG, body FRD (m)
    tools/vins_px4_params.py --ev-pos 0.10 0.0 -0.05 --apply
"""

from __future__ import annotations

import argparse
import asyncio
import sys

from mavsdk import System

INT_PARAMS = {
    "EKF2_EV_CTRL": 15,
    "EKF2_HGT_REF": 3,
    "EKF2_GPS_CTRL": 0,
    "EKF2_EV_QMIN": 0,
    "EKF2_EV_NOISE_MD": 0,
    "EKF2_BARO_CTRL": 1,
    "SYS_HAS_MAG": 1,
    "COM_ARM_WO_GPS": 1,
    "COM_OBL_RC_ACT": 0,
}
FLOAT_PARAMS = {
    "EKF2_EV_DELAY": 0.02,
    "EKF2_EVP_NOISE": 0.05,
    "EKF2_EVV_NOISE": 0.10,
    "EKF2_EVA_NOISE": 0.05,
    "EKF2_EV_POS_X": 0.0,
    "EKF2_EV_POS_Y": 0.0,
    "EKF2_EV_POS_Z": 0.0,
}

# EKF2_EV_CTRL bits: 1 horizontal position, 2 vertical position, 4 velocity, 8 yaw.
PRESETS = {
    "indoor": {
        "EKF2_EV_CTRL": 15,   # position + velocity + yaw from VINS
        "EKF2_HGT_REF": 3,    # height reference = vision (no GPS indoors)
        "EKF2_GPS_CTRL": 0,
        "EKF2_EV_DELAY": 0.02,
        "EKF2_EVP_NOISE": 0.05,
        "EKF2_EVV_NOISE": 0.10,
        "EKF2_EVA_NOISE": 0.05,
        # Indoor EV-only: lose offboard -> land instead of drifting.
        # PX4 1.17 has COM_OBL_RC_ACT (4 = Land); COM_POSCTL_NAVL no longer
        # exists in this firmware.
        "COM_OBL_RC_ACT": 4,
    },
    "outdoor": {
        "EKF2_EV_CTRL": 7,    # position + velocity only; keep GPS/mag heading
        "EKF2_HGT_REF": 1,    # height reference = GPS (baro fallback)
        "EKF2_GPS_CTRL": 7,
        "EKF2_EV_DELAY": 0.02,
        "EKF2_EVP_NOISE": 0.05,
        "EKF2_EVV_NOISE": 0.10,
        "EKF2_EVA_NOISE": 0.05,
    },
    "gps": {
        # Pure GPS flight: no onboard computer, no VINS, no external vision.
        # The indoor preset turns GPS off entirely, which leaves EKF2 with no
        # position or height source and blocks Position (loiter) mode.
        "EKF2_EV_CTRL": 0,    # external vision off
        "EKF2_HGT_REF": 1,    # height reference = GPS (@reboot_required)
        "EKF2_GPS_CTRL": 7,   # GPS for horizontal position, height, 3D velocity
    },
    "vins": {
        # VINS for *horizontal* positioning only.  Vertical position stays
        # barometric so a drifting VIO z cannot pull the EKF altitude, and GPS
        # is switched off entirely (indoor use).
        # EKF2_EV_CTRL bits: 1 horizontal position, 2 vertical position,
        # 4 3D velocity, 8 yaw -> 13 = horizontal + velocity + yaw, no vz pos.
        "EKF2_EV_CTRL": 13,
        "EKF2_GPS_CTRL": 0,
        "EKF2_HGT_REF": 0,    # baro (@reboot_required)
        "EKF2_BARO_CTRL": 1,
    },
    "hybrid": {
        # One configuration for both flight modes.  EKF2 is a fusion filter:
        # every enabled source that actually delivers data is used, so GPS-only,
        # VINS-only and GPS+VINS all work without re-tuning.  The single
        # non-automatic part is the height datum below.
        "EKF2_GPS_CTRL": 7,    # GPS position + altitude + 3D velocity
        # 13 = horizontal position + 3D velocity + yaw.  Vertical position from
        # VINS is deliberately *not* enabled (that would be 15): VINS z has
        # never been trusted here and is a proven divergence path.
        "EKF2_EV_CTRL": 13,
        # Baro is the only height datum guaranteed to exist with or without
        # GPS/VINS; EKF2 still fuses GPS altitude and EV horizontal position on
        # top of it.  Use "indoor" (vision datum) when indoor height quality
        # matters more than a single configuration.
        "EKF2_HGT_REF": 0,     # height reference = baro (@reboot_required)
        "EKF2_BARO_CTRL": 1,
    },
    "read": {},
}


async def _connect(args) -> System:
    if args.uri:
        drone = System()
        await drone.connect(system_address=args.uri)
    else:
        drone = System(mavsdk_server_address=args.server, port=args.port)
        await drone.connect()

    async def wait_connected() -> None:
        async for state in drone.core.connection_state():
            if state.is_connected:
                return

    try:
        await asyncio.wait_for(wait_connected(), timeout=args.timeout)
    except asyncio.TimeoutError:
        print(f"ERROR: PX4 not connected within {args.timeout:.0f}s", file=sys.stderr)
        raise SystemExit(2)
    return drone


async def _read(drone: System) -> dict[str, float]:
    values: dict[str, float] = {}
    for name in INT_PARAMS:
        try:
            values[name] = await drone.param.get_param_int(name)
        except Exception:  # noqa: BLE001
            pass
    for name in FLOAT_PARAMS:
        try:
            values[name] = await drone.param.get_param_float(name)
        except Exception:  # noqa: BLE001
            pass
    return values


async def _set(drone: System, name: str, value: float, apply: bool) -> None:
    if name in INT_PARAMS:
        value = int(round(value))
        if apply:
            await drone.param.set_param_int(name, value)
    else:
        value = float(value)
        if apply:
            await drone.param.set_param_float(name, value)


async def main(args) -> int:
    drone = await _connect(args)
    current = await _read(drone)

    target = dict(PRESETS[args.preset])
    if args.ev_pos is not None:
        target["EKF2_EV_POS_X"], target["EKF2_EV_POS_Y"], target["EKF2_EV_POS_Z"] = args.ev_pos
    if args.delay is not None:
        target["EKF2_EV_DELAY"] = args.delay
    if args.ev_ctrl is not None:
        target["EKF2_EV_CTRL"] = args.ev_ctrl
    if args.hgt_ref is not None:
        target["EKF2_HGT_REF"] = args.hgt_ref

    names = sorted(set(current) | set(target))
    print(f"{'parameter':<20} {'current':>12} {'target':>12}")
    print("-" * 48)
    for name in names:
        cur = current.get(name)
        tgt = target.get(name)
        mark = ""
        if tgt is not None and cur is not None and abs(float(cur) - float(tgt)) > 1e-6:
            mark = "  <-"
        print(
            f"{name:<20} {('%.4g' % cur) if cur is not None else '-':>12} "
            f"{('%.4g' % tgt) if tgt is not None else '-':>12}{mark}"
        )

    if not target:
        return 0
    if not args.apply:
        print("\nread-only preview; add --apply to write")
        return 0

    armed = False
    in_air = False
    try:
        armed = await asyncio.wait_for(drone.telemetry.armed().__anext__(), timeout=3)
        in_air = await asyncio.wait_for(drone.telemetry.in_air().__anext__(), timeout=3)
    except Exception:  # noqa: BLE001
        pass
    if args.reboot and (armed or in_air):
        print("\nrefusing --reboot while armed or airborne", file=sys.stderr)
        return 3

    for name in target:
        await _set(drone, name, target[name], True)
        print(f"set {name} = {target[name]}")
    print("\napplied. EKF2_HGT_REF is @reboot_required: reboot PX4 before flying.")
    if args.reboot:
        print("rebooting flight controller...")
        await drone.action.reboot()
    return 0


def _parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--preset", choices=sorted(PRESETS), default="read")
    parser.add_argument("--apply", action="store_true", help="write the target values")
    parser.add_argument("--reboot", action="store_true", help="reboot PX4 after applying (must be disarmed)")
    parser.add_argument("--server", default="localhost", help="running mavsdk_server host")
    parser.add_argument("--port", type=int, default=50051)
    parser.add_argument("--uri", default="", help="connect directly instead, e.g. serial:///dev/ttyACM0:921600")
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--ev-pos", nargs=3, type=float, metavar=("X", "Y", "Z"), help="EKF2_EV_POS_* in body FRD (m)")
    parser.add_argument("--delay", type=float, help="EKF2_EV_DELAY in seconds")
    parser.add_argument("--ev-ctrl", type=int, help="override EKF2_EV_CTRL bitmask")
    parser.add_argument("--hgt-ref", type=int, help="override EKF2_HGT_REF (0 baro, 1 GPS, 2 range, 3 vision)")
    return parser.parse_args()


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main(_parse_args())))
