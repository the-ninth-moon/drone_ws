"""Fixed control of the YOPO autonomy stack (``drone-yopo.service``).

The stack is a unit rather than a raw subprocess so the manager, systemd and
the web page all see the same lifecycle.  Only the unit is ever touched; the
browser cannot pass a command, a unit name, or an argument.
"""

from __future__ import annotations

import logging
import subprocess
from typing import Callable

_logger = logging.getLogger("drone_web.yopo_service")

YOPO_UNIT = "drone-yopo.service"
DEFAULT_TIMEOUT_S = 20.0
ACTIONS = ("start", "stop", "restart")

Run = Callable[..., subprocess.CompletedProcess]


class YopoService:
    """Start/stop/restart ``drone-yopo.service`` through the user manager."""

    def __init__(
        self,
        unit: str = YOPO_UNIT,
        timeout_s: float = DEFAULT_TIMEOUT_S,
        runner: Run = subprocess.run,
    ) -> None:
        self._unit = unit
        self._timeout = timeout_s
        self._run = runner

    def action(self, action: str) -> tuple[bool, str]:
        """Queue *action* for the YOPO unit. Returns ``(success, message)``."""
        if action not in ACTIONS:
            return False, "unknown yopo action: %s" % action
        # --no-block: the stack loads torch and a 44 MB policy, so even a clean
        # stop can take several seconds.  The page watches the topics instead
        # of waiting on systemd.
        argv = ["systemctl", "--user", action, "--no-block", self._unit]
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
            return False, (detail or "systemctl %s failed" % action)[:300]
        _logger.info("queued %s of %s", action, self._unit)
        return True, "%s queued: %s" % (action, self._unit)