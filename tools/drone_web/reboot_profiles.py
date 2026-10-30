"""Whitelisted PX4 positioning profiles applied before an FC reboot.

The browser selects a profile *name*; it can never pass parameter names or
values.  Each profile maps to one of the presets in
``tools/vins_px4_params.py``, which talks to PX4 through the running node's
``mavsdk_server`` (it does not open a second serial connection).

The reboot itself is deliberately *not* done here: ``app.py`` calls the node's
guarded ``/drone/control/reboot`` service afterwards, so the same
connected/landed/disarmed checks apply as the plain reboot button.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

PROFILES: dict[str, dict[str, str]] = {
    "gps": {
        "label": "GPS ONLY",
        "preset": "gps",
        "title": "只用 GPS 定位：GPS 位置/高度/速度，关闭外部视觉（VINS 数据被忽略）",
    },
    "hybrid": {
        "label": "GPS+VINS",
        "preset": "hybrid",
        "title": "GPS 与 VINS 融合（推荐）：两者都有就一起用，高度基准为气压计",
    },
    "vins": {
        "label": "VINS ONLY",
        "preset": "vins",
        "title": "只用 VINS 做水平定位：高度用气压计，GPS 在 EKF2 里被彻底关闭（到室外也进不了定点）",
    },
}

_ROOT = Path(__file__).resolve().parents[2]
PARAMS_TOOL = _ROOT / "tools" / "vins_px4_params.py"
DEFAULT_TIMEOUT_S = 90.0


def profile_names() -> tuple[str, ...]:
    return tuple(PROFILES)


class RebootProfiles:
    """Write the PX4 parameters for a whitelisted profile (no reboot)."""

    def __init__(
        self,
        tool: Path = PARAMS_TOOL,
        timeout_s: float = DEFAULT_TIMEOUT_S,
        runner=subprocess.run,
    ) -> None:
        self._tool = tool
        self._timeout = timeout_s
        self._run = runner

    def apply(self, name: str) -> tuple[bool, str]:
        """Apply *name*'s preset. Returns ``(success, message)``."""
        profile = PROFILES.get(name)
        if profile is None:
            return False, "unknown positioning profile: %s" % name
        argv = [sys.executable, str(self._tool), "--preset", profile["preset"], "--apply"]
        try:
            completed = self._run(
                argv, text=True, capture_output=True, timeout=self._timeout, check=False
            )
        except FileNotFoundError:
            return False, "parameter tool not found: %s" % self._tool
        except subprocess.TimeoutExpired:
            return False, "timed out writing PX4 parameters"
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "").strip()
            return False, (detail or "PX4 parameter write failed")[-300:]
        return True, "%s 参数已写入" % profile["label"]