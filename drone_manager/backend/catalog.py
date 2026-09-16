"""Read-only task catalogue used by the manager API and CLI."""
from __future__ import annotations
import json
from dataclasses import dataclass
from pathlib import Path

@dataclass(frozen=True)
class Task:
    id: str
    label: str
    unit: str
    launcher: str
    kind: str
    autostart_allowed: bool
    description: str
    logs: tuple[str, ...]

class Catalog:
    def __init__(self, source: Path):
        raw = json.loads(source.read_text(encoding="utf-8"))
        manager = raw.get("manager", {})
        self.host = str(manager.get("host", "127.0.0.1"))
        self.port = int(manager.get("port", 8090))
        self.autostart_target = str(manager.get("autostart_target", "drone-autostart.target"))
        self._tasks = {item["id"]: Task(id=item["id"], label=item["label"], unit=item["unit"], launcher=item["launcher"], kind=item["kind"], autostart_allowed=bool(item["autostart_allowed"]), description=item["description"], logs=tuple(item.get("logs", []))) for item in raw["tasks"]}
        self.catalog_only = tuple(raw.get("catalog_only", []))
        self.legacy_process_markers = tuple(raw.get("legacy_process_markers", []))
    def get(self, task_id: str) -> Task:
        try: return self._tasks[task_id]
        except KeyError as exc: raise ValueError(f"unknown managed task: {task_id}") from exc
    def tasks(self) -> tuple[Task, ...]: return tuple(self._tasks.values())
