"""Fixed, parameterless control of the VINS-Fusion user service.

The legacy control page may restart exactly one service — ``drone-vins.service``
— so that an operator can recover the external-vision estimator from the same
page used for flight control.  The unit name is a module constant: the browser
never supplies a unit, an argument, or a shell string.

VINS is the only external-vision source for PX4 in the EV-only setup and the
bridge only (re-)aligns while the vehicle is on the ground, so a restart while
airborne is refused here as well as disabled in the UI.
"""

from __future__ import annotations

import logging
import subprocess
from typing import Callable

_logger = logging.getLogger("drone_web.vins_service")

# The only unit this module is allowed to touch.  Kept in sync with the
# "vins_hardware" task in drone_manager/config/tasks.json.
VINS_UNIT = "drone-vins.service"
DEFAULT_TIMEOUT_S = 20.0

Run = Callable[..., subprocess.CompletedProcess]


def restart_blocked_reason(*, in_air: bool) -> str | None:
    """Return why a VINS restart must be refused, or ``None`` when it is safe.

    Restarting VINS in flight would drop external vision until it re-aligns,
    and the bridge deliberately refuses to re-align while airborne; PX4 would
    then fall back to its EV-timeout failsafe.  Restarting on the ground stays
    allowed even when PX4 is disconnected, because recovering the estimator
    must not require a healthy flight-controller link.
    """
    if in_air:
        return "refusing to restart VINS while airborne; land and re-align first"
    return None


class VinsService:
    """Restart ``drone-vins.service`` through the user systemd manager."""

    def __init__(
        self,
        unit: str = VINS_UNIT,
        timeout_s: float = DEFAULT_TIMEOUT_S,
        runner: Run = subprocess.run,
    ) -> None:
        self._unit = unit
        self._timeout = timeout_s
        self._run = runner

    def restart(self) -> tuple[bool, str]:
        """Queue a restart of the VINS unit. Returns ``(success, message)``.

        The job is queued with ``--no-block`` on purpose.  Stopping VINS
        currently needs the unit's whole ``TimeoutStopSec`` (30 s): the
        launcher leaves ROS/camera ``python3`` processes behind that only exit
        on the SIGKILL systemd sends when that timeout expires.  Waiting for
        the restart to finish would outlive any sensible HTTP timeout, so the
        page confirms the queued request and the operator watches the
        estimator come back instead.
        """
        argv = ["systemctl", "--user", "restart", "--no-block", self._unit]
        try:
            completed = self._run(
                argv, text=True, capture_output=True, timeout=self._timeout, check=False
            )
        except FileNotFoundError:
            return False, "systemctl is not available on this machine"
        except subprocess.TimeoutExpired:
            return False, "timed out waiting for systemctl"
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "").strip()
            return False, (detail or "systemctl restart failed")[:300]
        _logger.info("queued restart of %s", self._unit)
        return True, "restart queued: " + self._unit