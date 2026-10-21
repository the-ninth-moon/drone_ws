"""Flask web control panel for the PX4 drone.

Start with::

    python3 tools/drone_web/app.py --port 8000

The server exposes a browser-based UI at ``/`` and a handful of REST + SSE
endpoints so that JavaScript buttons can trigger the same ROS 2 services and
topics used by the terminal ``drone_control.py`` tool.

Endpoint summary
----------------
``GET  /``                  – serve the control panel HTML
``GET  /api/state/stream``  – SSE stream of ``FlightSnapshot`` JSON
``POST /api/takeoff``       – one-shot auto-takeoff
``POST /api/land``          – land + disarm
``POST /api/reboot``        – reboot the flight controller (ground only)
``POST /api/vins/restart``  – restart the VINS-Fusion estimator (ground only)
``POST /api/velocity``      – publish ``{x, y, z, yaw}`` to ``/drone/cmd_vel``
"""

from __future__ import annotations

import argparse
import json
import logging
import queue
import sys
import threading
import time
from pathlib import Path

from flask import Flask, Response, jsonify, render_template, request

# When run as ``python3 tools/drone_web/app.py`` the ``tools/`` directory
# is not on sys.path, so relative (``.``) imports would fail.  Insert the
# parent of this file so that ``drone_web`` is importable as a package.
_TOOLS = str(Path(__file__).resolve().parent.parent)
if _TOOLS not in sys.path:
    sys.path.insert(0, _TOOLS)

from drone_web.flight_commands import FlightCommands  # noqa: E402
from drone_web.ros_bridge import RosBridge  # noqa: E402
from drone_web.state_monitor import StateMonitor  # noqa: E402
from drone_web.velocity_control import VelocityControl  # noqa: E402
from drone_web.vins_service import VinsService, restart_blocked_reason  # noqa: E402

ROOT = Path(__file__).resolve().parent
TEMPLATES = ROOT / "templates"
STATIC = ROOT / "static"


def create_app(
    speed: float = 0.5,
    yaw_rate: float = 0.5,
    vins_service: VinsService | None = None,
) -> Flask:
    """Build the Flask application and its ROS 2 dependencies.

    The ROS node is started once and kept alive for the lifetime of the
    server process.  *vins_service* is injectable so the maintenance route can
    be exercised without touching the real user systemd manager.
    """
    app = Flask("drone_web", template_folder=str(TEMPLATES), static_folder=str(STATIC))

    # ------------------------------------------------------------------
    # ROS 2 bridge — single background thread, shared by all modules
    # ------------------------------------------------------------------
    bridge = RosBridge()
    bridge.start()
    monitor = StateMonitor(bridge)
    monitor.attach(bridge.node)
    flight = FlightCommands(bridge)
    vel = VelocityControl(bridge)
    vins = vins_service if vins_service is not None else VinsService()

    # SSE fan-out — each connected client gets a queue; a single timer
    # thread pushes snapshots into every queue at ~5 Hz.
    _sse_queues: list[queue.Queue] = []
    _sse_lock = threading.Lock()

    def _broadcast_state() -> None:
        """Push the latest flight snapshot to every active SSE client."""
        snapshot = bridge.get_state()
        data = json.dumps(
            {
                "connected": snapshot.connected,
                "armed": snapshot.armed,
                "in_air": snapshot.in_air,
                "landed": snapshot.landed,
                "offboard": snapshot.offboard,
                "flight_mode": snapshot.flight_mode,
                "status": snapshot.status,
                "relative_altitude_m": snapshot.relative_altitude_m,
                "position_x": snapshot.position_x,
                "position_y": snapshot.position_y,
                "position_z": snapshot.position_z,
                "yaw_deg": snapshot.yaw_deg,
                "armable": snapshot.armable,
                "local_position_ok": snapshot.local_position_ok,
                "global_position_ok": snapshot.global_position_ok,
                "home_position_ok": snapshot.home_position_ok,
                "battery_voltage_v": snapshot.battery_voltage_v,
                "battery_remaining_percent": snapshot.battery_remaining_percent,
                "goal_subscribers": bridge.goal_subscribers(),
            }
        )
        with _sse_lock:
            # Snapshot the list so we don't mutate while iterating.
            queues = list(_sse_queues)
        for q in queues:
            try:
                q.put_nowait(data)
            except queue.Full:
                pass  # slow client — drop this frame

    # SSE pump thread.
    def _sse_pump() -> None:
        while bridge.node is not None:
            _broadcast_state()
            time.sleep(0.2)  # 5 Hz

    _pump_thread = threading.Thread(target=_sse_pump, name="sse-pump", daemon=True)
    _pump_thread.start()

    # ------------------------------------------------------------------
    # Routes
    # ------------------------------------------------------------------

    @app.route("/")
    def index():
        """Serve the main control panel."""
        return render_template("index.html")

    @app.route("/api/state/stream")
    def state_stream() -> Response:
        """Server-Sent Events endpoint that pushes flight state at 5 Hz."""
        client_queue: queue.Queue = queue.Queue(maxsize=32)
        with _sse_lock:
            _sse_queues.append(client_queue)

        def generate():
            try:
                while True:
                    try:
                        data = client_queue.get(timeout=30)
                        yield f"data: {data}\n\n"
                    except queue.Empty:
                        yield ": heartbeat\n\n"
            except GeneratorExit:
                pass
            finally:
                with _sse_lock:
                    _sse_queues.remove(client_queue)

        return Response(
            generate(),
            mimetype="text/event-stream",
            headers={
                "Cache-Control": "no-cache",
                "X-Accel-Buffering": "no",
                "Connection": "keep-alive",
            },
        )

    @app.route("/api/takeoff", methods=["POST"])
    def api_takeoff():
        """One-shot auto-takeoff: arm → takeoff → wait climb → offboard."""
        altitude = float(request.json.get("altitude", 2.0)) if request.is_json else 2.0
        ok, msg = flight.start_flight(altitude)
        return jsonify({"success": ok, "message": msg})

    @app.route("/api/land", methods=["POST"])
    def api_land():
        """Stop velocity, land, and disarm."""
        ok, msg = flight.shutdown_sequence()
        return jsonify({"success": ok, "message": msg})

    @app.route("/api/reboot", methods=["POST"])
    def api_reboot():
        """Reboot the flight controller (only allowed while disarmed on ground)."""
        ok, msg = flight.reboot()
        return jsonify({"success": ok, "message": msg})

    @app.route("/api/vins/restart", methods=["POST"])
    def api_vins_restart():
        """Restart the VINS-Fusion estimator service.

        The unit is fixed in ``vins_service``; the request carries no
        parameters.  Airborne restarts are refused because VINS is PX4's only
        external-vision source and only re-aligns on the ground.
        """
        blocked = restart_blocked_reason(in_air=bridge.get_state().in_air)
        if blocked:
            return jsonify({"success": False, "message": blocked})
        ok, msg = vins.restart()
        return jsonify({"success": ok, "message": msg})

    @app.route("/api/velocity", methods=["POST"])
    def api_velocity():
        """Publish a velocity setpoint.

        Expects JSON: ``{"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}``.
        """
        data = request.get_json(force=True)
        bridge.publish_velocity(
            x=float(data.get("x", 0.0)),
            y=float(data.get("y", 0.0)),
            z=float(data.get("z", 0.0)),
            yaw=float(data.get("yaw", 0.0)),
        )
        return jsonify({"success": True})

    @app.route("/api/goal", methods=["POST"])
    def api_goal():
        """Send a YOPO goal (map click).

        Expects JSON ``{"x": <east m>, "y": <north m>, "z": <alt m>}``.  The
        goal is published on ``/move_base_simple/goal`` for the YOPO policy
        node; the aircraft must be airborne and in offboard for it to take
        effect.
        """
        data = request.get_json(force=True)
        ok = bridge.publish_goal(
            x=float(data.get("x", 0.0)),
            y=float(data.get("y", 0.0)),
            z=float(data.get("z", 2.0)),
        )
        return jsonify({"success": ok, "subscribers": bridge.goal_subscribers()})

    # ------------------------------------------------------------------
    # Shutdown hook — send zero velocity before exiting
    # ------------------------------------------------------------------
    import atexit

    @atexit.register
    def _cleanup() -> None:
        bridge.stop_velocity()
        bridge.shutdown()

    return app


def main() -> int:
    parser = argparse.ArgumentParser(
        description="PX4 drone web control panel (Flask + ROS 2)"
    )
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--host", type=str, default="0.0.0.0")
    parser.add_argument("--altitude", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=0.5)
    parser.add_argument("--yaw-rate", type=float, default=0.5)
    parser.add_argument("--debug", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(name)s] %(levelname)s: %(message)s",
    )

    app = create_app(speed=args.speed, yaw_rate=args.yaw_rate)
    # Inject speed settings into the app config so templates can read them.
    app.config["SPEED"] = args.speed
    app.config["YAW_RATE"] = args.yaw_rate

    print(f"Drone web control panel → http://{args.host}:{args.port}")
    try:
        app.run(host=args.host, port=args.port, debug=args.debug, threaded=True)
    except KeyboardInterrupt:
        print("\nshutting down")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
