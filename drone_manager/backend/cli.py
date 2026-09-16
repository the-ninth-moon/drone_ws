"""CLI fallback for every manager action; it shares the same allow-list."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from .catalog import Catalog
from .runtime import Runtime
ROOT = Path(__file__).resolve().parents[1]

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="drone-manager"); parser.add_argument("--config", type=Path, default=ROOT / "config" / "tasks.json")
    commands = parser.add_subparsers(dest="command", required=True); commands.add_parser("list")
    status = commands.add_parser("status"); status.add_argument("task", nargs="?")
    for name in ("start", "stop", "restart", "logs"):
        item = commands.add_parser(name); item.add_argument("task")
    auto = commands.add_parser("autostart"); auto.add_argument("state", choices=("on", "off")); auto.add_argument("task", nargs="?")
    force = commands.add_parser("force-stop"); force.add_argument("task"); force.add_argument("--confirm", required=True)
    legacy = commands.add_parser("legacy"); legacy.add_argument("action", choices=("list", "stop", "force-stop")); legacy.add_argument("pid", nargs="?", type=int); legacy.add_argument("--confirm")
    args = parser.parse_args(argv); runtime = Runtime(Catalog(args.config))
    if args.command in {"list", "status"}:
        data = runtime.overview() if args.command == "list" or not args.task else runtime.task_status(runtime.catalog.get(args.task)); print(json.dumps(data, ensure_ascii=False, indent=2))
    elif args.command in {"start", "stop", "restart"}: runtime.action(args.task, args.command)
    elif args.command == "logs": print(runtime.logs(args.task), end="")
    elif args.command == "autostart":
        if args.task: runtime.set_task_autostart(args.task, args.state == "on")
        else: runtime.set_global_autostart(args.state == "on")
    elif args.command == "force-stop": runtime.force_stop(args.task, args.confirm)
    elif args.command == "legacy":
        if args.action == "list": print(json.dumps(runtime.legacy_processes(), ensure_ascii=False, indent=2))
        elif args.pid is None or not args.confirm: parser.error("legacy stop needs PID and --confirm 'STOP LEGACY <pid>'")
        else: runtime.stop_legacy(args.pid, args.confirm, args.action == "force-stop")
    return 0
if __name__ == "__main__": raise SystemExit(main())
