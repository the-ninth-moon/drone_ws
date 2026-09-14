"""Pure safety gate for entering V1 manual velocity control."""

from __future__ import annotations

STABLE_AIRBORNE_FOR_S = 0.5
MAX_STABLE_VERTICAL_SPEED_M_S = 0.35


def stable_airborne_ready(
    *,
    state_is_fresh: bool,
    armed: bool,
    in_air: bool,
    failsafe: bool | None,
    vertical_speed_enu_m_s: float | None,
    stable_since: float | None,
    now: float,
) -> tuple[bool, float | None]:
    """Return readiness and the updated start time for a stable-airborne period.

    A reported failsafe always blocks control.  Some MAVSDK integrations do
    not expose a failsafe stream and report ``None``; that unknown state is
    retained in V1 telemetry but does not turn a healthy, controllable PX4
    flight into a permanent lockout.
    """
    if not state_is_fresh or not armed or not in_air or failsafe is True:
        return False, None
    if vertical_speed_enu_m_s is not None and abs(vertical_speed_enu_m_s) > MAX_STABLE_VERTICAL_SPEED_M_S:
        return False, None
    if stable_since is None:
        stable_since = now
    return now - stable_since >= STABLE_AIRBORNE_FOR_S, stable_since
