"""Narrow systemd and process adapter. No shell command strings are used."""
from __future__ import annotations
import os
import re
import signal
import subprocess
import time
from dataclasses import asdict
from pathlib import Path
from typing import Callable
from .catalog import Catalog, Task

Run = Callable[..., subprocess.CompletedProcess[str]]

class Runtime:
    def __init__(self, catalog: Catalog, runner: Run = subprocess.run, proc_root: Path = Path("/proc")):
        self.catalog, self._run, self._proc_root = catalog, runner, proc_root
    def _systemctl(self, *args: str, check: bool = False) -> subprocess.CompletedProcess[str]:
        return self._run(["systemctl", "--user", *args], text=True, capture_output=True, check=check)
    def task_status(self, task: Task) -> dict[str, object]:
        # systemctl --value does not retain requested-property order on all
        # supported systemd releases. Parse explicit Name=Value lines instead.
        result = self._systemctl("show", task.unit, "--property=LoadState,ActiveState,SubState,MainPID,ActiveEnterTimestamp,Result")
        values = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
        enabled = self._systemctl("is-enabled", task.unit)
        return {**asdict(task), "load_state": values.get("LoadState", ""), "active_state": values.get("ActiveState", ""), "sub_state": values.get("SubState", ""), "main_pid": values.get("MainPID", ""), "active_since": values.get("ActiveEnterTimestamp", ""), "result": values.get("Result", ""), "autostart_enabled": enabled.returncode == 0, "unit_error": result.stderr.strip()}
    def overview(self) -> dict[str, object]:
        target = self._systemctl("is-enabled", self.catalog.autostart_target)
        return {"autostart_target": self.catalog.autostart_target, "autostart_target_enabled": target.returncode == 0, "tasks": [self.task_status(task) for task in self.catalog.tasks()], "catalog_only": self.catalog.catalog_only}
    def action(self, task_id: str, action: str) -> None:
        if action not in {"start", "stop", "restart"}: raise ValueError("unsupported task action")
        self._systemctl(action, self.catalog.get(task_id).unit, check=True)
    def set_task_autostart(self, task_id: str, enabled: bool) -> None:
        task = self.catalog.get(task_id)
        if not task.autostart_allowed: raise ValueError("this task is not allowed to start at boot")
        # A missing unit file makes systemctl fail with a bare exit status.
        # Report the real cause instead: enable/disable cannot work until the
        # unit is installed again.
        if self.task_status(task)["load_state"] == "not-found":
            raise ValueError(f"{task.unit} is not installed; run drone_manager/scripts/install")
        self._systemctl("enable" if enabled else "disable", task.unit, check=True)
    def set_global_autostart(self, enabled: bool) -> None:
        self._systemctl("enable" if enabled else "disable", self.catalog.autostart_target, check=True)
    def logs(self, task_id: str, lines: int = 120) -> str:
        safe_lines = max(1, min(int(lines), 500)); task = self.catalog.get(task_id)
        result = self._run(["journalctl", "--user-unit", task.unit, "--no-pager", "-o", "short-iso", "-n", str(safe_lines)], text=True, capture_output=True)
        return result.stdout or result.stderr
    DSH_URL_RE = re.compile(r"http://[^\s\"'<>]*\?token=[A-Za-z0-9_\-]+")
    def dsh_web_url(self) -> str:
        """The DSH web URL dsh last printed, or "" when it is not running.

        dsh generates the login token on every start and offers no way to pin
        it, so its own stdout is the only source of truth.  Surfacing it here
        means the phone only has to open this (IP-based) page to get a working
        link instead of reading a token off the machine's screen.
        """
        try:
            task = self.catalog.get("dsh_web")
        except ValueError:
            return ""
        result = self._run(["journalctl", "--user-unit", task.unit, "--no-pager", "-o", "cat", "-n", "200"], text=True, capture_output=True)
        matches = self.DSH_URL_RE.findall(result.stdout or "")
        return matches[-1] if matches else ""
    def force_stop(self, task_id: str, confirmation: str) -> None:
        task = self.catalog.get(task_id)
        if confirmation != f"FORCE STOP {task.id}": raise ValueError("force-stop confirmation did not match")
        self._systemctl("kill", "--kill-who=all", "--signal=SIGKILL", task.unit, check=True); self._systemctl("stop", task.unit)
    def legacy_processes(self) -> list[dict[str, object]]:
        current_uid, managed_pids, found = os.getuid(), {str(self.task_status(task)["main_pid"]) for task in self.catalog.tasks()}, []
        for entry in self._proc_root.iterdir():
            if not entry.name.isdigit(): continue
            try:
                status = (entry / "status").read_text(encoding="utf-8")
                uid_line = next(line for line in status.splitlines() if line.startswith("Uid:"))
                if int(uid_line.split()[1]) != current_uid: continue
                command = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
                if not command or entry.name in managed_pids or "/home/nvidia/drone_ws" not in command: continue
                if not any(marker in command for marker in self.catalog.legacy_process_markers): continue
                found.append({"pid": int(entry.name), "command": command[:1000], "age_s": int(time.time() - (entry / "cmdline").stat().st_ctime)})
            except (FileNotFoundError, PermissionError, ValueError, IndexError, StopIteration): continue
        return sorted(found, key=lambda item: int(item["pid"]))
    def stop_legacy(self, pid: int, confirmation: str, force: bool = False) -> None:
        matches = {item["pid"] for item in self.legacy_processes()}
        if pid not in matches or confirmation != f"STOP LEGACY {pid}": raise ValueError("legacy process is no longer an approved target")
        os.kill(pid, signal.SIGKILL if force else signal.SIGINT)
