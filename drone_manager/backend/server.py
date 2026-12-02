"""Local HTTP API and static manager page. It always binds loopback by default."""
from __future__ import annotations
import argparse
import json
import mimetypes
import subprocess
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from .catalog import Catalog
from .runtime import Runtime

ROOT = Path(__file__).resolve().parents[1]

class Handler(BaseHTTPRequestHandler):
    runtime: Runtime
    web_root: Path
    def _json(self, payload: object, status: HTTPStatus = HTTPStatus.OK) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status); self.send_header("Content-Type", "application/json; charset=utf-8"); self.send_header("Content-Length", str(len(data))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(data)
    def _error(self, message: str, status: HTTPStatus = HTTPStatus.BAD_REQUEST) -> None: self._json({"error": message}, status)
    def _body(self) -> dict[str, object]:
        length = int(self.headers.get("Content-Length", "0"))
        if length > 8192: raise ValueError("request body is too large")
        parsed = json.loads((self.rfile.read(length) if length else b"{}").decode("utf-8"))
        if not isinstance(parsed, dict): raise ValueError("JSON object required")
        return parsed
    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        if parsed.path == "/api/overview": self._json(self.runtime.overview()); return
        if parsed.path == "/api/legacy": self._json({"processes": self.runtime.legacy_processes()}); return
        if parsed.path == "/api/dsh-url": self._json({"url": self.runtime.dsh_web_url()}); return
        if parsed.path.startswith("/api/tasks/") and parsed.path.endswith("/logs"):
            try: self._json({"logs": self.runtime.logs(parsed.path.split("/")[3], int(parse_qs(parsed.query).get("lines", ["120"])[0]))})
            except (ValueError, OSError) as exc: self._error(str(exc))
            return
        self._static(parsed.path)
    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        try:
            body = self._body()
            if parsed.path == "/api/autostart": self.runtime.set_global_autostart(bool(body.get("enabled")))
            elif parsed.path.startswith("/api/tasks/"):
                parts = parsed.path.split("/")
                if len(parts) != 5: raise ValueError("invalid task endpoint")
                task_id, action = parts[3], parts[4]
                if action == "autostart": self.runtime.set_task_autostart(task_id, bool(body.get("enabled")))
                elif action == "force-stop": self.runtime.force_stop(task_id, str(body.get("confirmation", "")))
                else: self.runtime.action(task_id, action)
            elif parsed.path.startswith("/api/legacy/"):
                parts = parsed.path.split("/")
                if len(parts) != 5 or parts[4] not in {"stop", "force-stop"}: raise ValueError("invalid legacy endpoint")
                self.runtime.stop_legacy(int(parts[3]), str(body.get("confirmation", "")), parts[4] == "force-stop")
            else: self._error("unknown endpoint", HTTPStatus.NOT_FOUND); return
            self._json({"ok": True})
        except (ValueError, OSError, json.JSONDecodeError, subprocess.CalledProcessError) as exc: self._error(str(exc))
    def _static(self, requested: str) -> None:
        relative = "index.html" if requested in {"", "/"} else requested.lstrip("/")
        path = (self.web_root / relative).resolve()
        if self.web_root.resolve() not in path.parents or not path.is_file(): self._error("not found", HTTPStatus.NOT_FOUND); return
        data = path.read_bytes(); self.send_response(HTTPStatus.OK); self.send_header("Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream"); self.send_header("Content-Length", str(len(data))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(data)

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Drone workstation local manager")
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "tasks.json"); parser.add_argument("--host"); parser.add_argument("--port", type=int); parser.add_argument("--check", action="store_true")
    args = parser.parse_args(argv); catalog = Catalog(args.config)
    if args.check: print(f"valid: {args.config} ({len(catalog.tasks())} managed tasks)"); return 0
    Handler.runtime, Handler.web_root = Runtime(catalog), ROOT / "web"
    server = ThreadingHTTPServer((args.host or catalog.host, args.port or catalog.port), Handler)
    print(f"Drone Manager listening on http://{server.server_address[0]}:{server.server_address[1]}")
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()
    return 0

if __name__ == "__main__": raise SystemExit(main())
