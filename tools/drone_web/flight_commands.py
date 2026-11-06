"""Discrete flight commands — arm, takeoff, land, offboard.

Every public method delegates to the project's ``/drone/control/*`` ROS 2
services through the shared ``RosBridge``.  The logic mirrors the terminal
``drone_control.py`` tool so that behaviour is identical regardless of
whether the operator uses a keyboard or a web browser.
"""

from __future__ import annotations

import logging

from .ros_bridge import RosBridge

_logger = logging.getLogger("drone_web.flight_commands")


class FlightCommands:
    """Encapsulates all discrete (non-streaming) drone actions."""

    def __init__(self, bridge: RosBridge) -> None:
        self._bridge = bridge

    # ------------------------------------------------------------------
    # Primitive actions
    # ------------------------------------------------------------------

    def arm(self, enabled: bool = True) -> tuple[bool, str]:
        """Arm (unlock) or disarm (lock) the motors."""
        from std_srvs.srv import SetBool

        request = SetBool.Request()
        request.data = enabled
        ok, msg = self._bridge.call_service(
            SetBool, "/drone/control/arm", request
        )
        _logger.info("arm(%s) -> %s / %s", enabled, ok, msg)
        return ok, msg

    def takeoff(self, altitude_m: float = 2.0) -> tuple[bool, str]:
        """Request a takeoff to a relative altitude (metres)."""
        from drone_interfaces.srv import Takeoff

        request = Takeoff.Request()
        request.altitude_m = float(max(0.5, min(20.0, altitude_m)))
        ok, msg = self._bridge.call_service(
            Takeoff, "/drone/control/takeoff", request, timeout=15.0
        )
        _logger.info("takeoff(%.1f m) -> %s / %s", altitude_m, ok, msg)
        return ok, msg

    def land(self) -> tuple[bool, str]:
        """Stop velocity streaming and command an immediate landing."""
        from std_srvs.srv import Trigger

        self._bridge.stop_velocity()
        ok, msg = self._bridge.call_service(
            Trigger, "/drone/control/land", Trigger.Request(), timeout=15.0
        )
        _logger.info("land() -> %s / %s", ok, msg)
        return ok, msg

    def set_offboard(self, enabled: bool = True) -> tuple[bool, str]:
        """Switch the vehicle into or out of Offboard mode."""
        from std_srvs.srv import SetBool

        request = SetBool.Request()
        request.data = enabled
        ok, msg = self._bridge.call_service(
            SetBool, "/drone/control/offboard", request, timeout=5.0
        )
        _logger.info("offboard(%s) -> %s / %s", enabled, ok, msg)
        return ok, msg

    def reboot(self) -> tuple[bool, str]:
        """Reboot the flight controller.

        Only permitted while disarmed on the ground; the node rejects the
        request otherwise.
        """
        from std_srvs.srv import Trigger

        state = self._bridge.get_state()
        if not state.connected:
            return False, "PX4 is not connected"
        if state.in_air or state.armed:
            return False, "disarm and land before rebooting the flight controller"
        self._bridge.stop_velocity()
        ok, msg = self._bridge.call_service(
            Trigger, "/drone/control/reboot", Trigger.Request(), timeout=5.0
        )
        _logger.info("reboot() -> %s / %s", ok, msg)
        return ok, msg

    # ------------------------------------------------------------------
    # Composite workflow — one-button takeoff
    # ------------------------------------------------------------------

    def start_flight(self, altitude_m: float = 2.0) -> tuple[bool, str]:
        """Run the full auto-takeoff sequence.

        1. Arm
        2. Takeoff to *altitude_m*
        3. Wait for the vehicle to be airborne
        4. Wait for a minimum climb height (50 % of target or 0.5 m)
        5. Switch to Offboard mode

        Returns ``(success, message)`` describing the outcome.
        """
        state = self._bridge.get_state()
        if not state.connected:
            return False, "PX4 is not connected"

        if not state.armed:
            # PX4 refuses to arm until preflight checks pass (EKF, GPS, home
            # position).  Wait for the vehicle to report armable instead of
            # firing arm() immediately and getting COMMAND_DENIED.
            if not self._bridge.wait_state(
                lambda s: s.armable, "armable", timeout=30.0
            ):
                return False, (
                    "PX4 not ready to arm ("
                    + self._readiness_blockers(self._bridge.get_state())
                    + "); wait for GPS/EKF/home lock"
                )
            ok, msg = self.arm(True)
            if not ok:
                return False, f"arm failed: {msg}"

        ok, msg = self.takeoff(altitude_m)
        if not ok:
            return False, f"takeoff rejected: {msg}"

        if not self._bridge.wait_state(
            lambda s: s.in_air, "in_air", timeout=40.0
        ):
            return False, "takeoff timed out waiting for in_air"

        # Wait for the *requested* altitude, not half of it: switching to
        # Offboard freezes the climb (the zero-velocity setpoint is an altitude
        # hold), so taking over at 50 % left the aircraft hovering at half the
        # height the operator asked for (2 m request -> 0.6-1.0 m in SITL).
        climb = max(0.5, altitude_m - 0.3)
        if not self._bridge.wait_state(
            lambda s: s.relative_altitude_m >= climb,
            f"altitude >= {climb:.1f} m",
            timeout=45.0,
        ):
            # Not fatal: it is airborne and climbing; taking over a bit low is
            # better than aborting a healthy takeoff.
            _logger.warning(
                "climb target %.1f m not reached (%.1f m); taking over anyway",
                climb,
                self._bridge.get_state().relative_altitude_m,
            )

        ok, msg = self.set_offboard(True)
        if not ok:
            return False, f"offboard failed: {msg}"

        _logger.info("start_flight complete – altitude %.1f m", altitude_m)
        return True, f"flying at {altitude_m:.1f} m"

    @staticmethod
    def _readiness_blockers(state) -> str:
        """Human-readable list of the PX4 preflight checks still failing."""
        checks = []
        if not state.local_position_ok:
            checks.append("local position")
        if not state.global_position_ok:
            checks.append("global position")
        if not state.home_position_ok:
            checks.append("home position")
        return ", ".join(checks) if checks else "preflight checks"

    def shutdown_sequence(self) -> tuple[bool, str]:
        """Land (if airborne) and disarm after flight.

        Safe to call even when already on the ground.
        """
        state = self._bridge.get_state()
        if not state.connected:
            return True, "already disconnected"
        if state.in_air:
            ok, msg = self.land()
            if not ok:
                return False, f"land failed: {msg}"
            if not self._bridge.wait_state(
                lambda s: s.landed, "landed", timeout=45.0
            ):
                return False, "landing timeout"
        if self._bridge.get_state().armed:
            ok, msg = self.arm(False)
            if not ok:
                return False, f"disarm failed: {msg}"
        return True, "on ground, disarmed"
