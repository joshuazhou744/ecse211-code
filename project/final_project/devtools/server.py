"""Loopback-only HTTP server for the ECSE 211 robot control panel.

Binds strictly to ``127.0.0.1:<port>``, enforces a single-instance ``flock``,
validates ``Host`` headers and per-run ``X-Control-Token`` on POST requests,
caps request body size at 8192 bytes, sets defensive security headers on every
response, and optionally exits cleanly when stdin closes (SSH tunnel drop).
"""

from __future__ import annotations

import argparse
import fcntl
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import signal
import sys
import threading
from typing import Any
from urllib.parse import urlparse

from final_project.devtools.controller import RobotController

DEFAULT_LIVE_PORT = 8766
DEFAULT_DEMO_PORT = 8765
MAX_BODY_BYTES = 8192
ALLOWED_HOSTS = frozenset({"localhost", "127.0.0.1"})
PANEL_LOCK_PATH = f"/tmp/ecse211-final-panel-{os.getuid()}.lock"
STATIC_DIR = Path(__file__).resolve().parent / "static"

STATIC_ROUTES: dict[str, tuple[str, str]] = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "application/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}


def is_allowed_host(host_header: str | None) -> bool:
    """Return True if ``Host`` is ``localhost`` or ``127.0.0.1`` (optional port)."""
    if not host_header:
        return False
    host = host_header.strip().lower()
    if ":" in host:
        hostname, port_str = host.rsplit(":", 1)
        if not port_str.isdigit():
            return False
    else:
        hostname = host
    return hostname in ALLOWED_HOSTS


def acquire_instance_lock(lock_path: str = PANEL_LOCK_PATH) -> Any:
    """Acquire a non-blocking exclusive flock to enforce single-instance server."""
    lock_file = open(lock_path, "a+", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock_file.close()
        raise RuntimeError(
            f"Another control panel instance is already running ({lock_path})."
        )
    lock_file.seek(0)
    lock_file.truncate()
    lock_file.write(f"{os.getpid()}\n")
    lock_file.flush()
    return lock_file


class ControlHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer carrying the controller, token, and static directory."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        controller: RobotController,
        token: str,
        static_dir: Path = STATIC_DIR,
    ) -> None:
        self.controller = controller
        self.control_token = token
        self.static_dir = Path(static_dir)
        super().__init__(server_address, ControlRequestHandler)


class ControlRequestHandler(BaseHTTPRequestHandler):
    """HTTP handler implementing static serving, security checks, and JSON API."""

    server: ControlHTTPServer

    def log_message(self, format: str, *args: Any) -> None:
        # Suppress noisy per-second /api/state & /api/heartbeat access logs.
        return

    def _send_security_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")

    def _send_bytes(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self._send_security_headers()
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, status: int, payload: dict[str, Any]) -> None:
        body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self._send_bytes(status, "application/json; charset=utf-8", body)

    def _check_host(self) -> bool:
        if not is_allowed_host(self.headers.get("Host")):
            self._send_json(
                HTTPStatus.FORBIDDEN,
                {"error": "Forbidden Host header."},
            )
            return False
        return True

    def _check_token(self) -> bool:
        token = self.headers.get("X-Control-Token", "")
        if not token or not secrets.compare_digest(token, self.server.control_token):
            self._send_json(
                HTTPStatus.FORBIDDEN,
                {"error": "Missing or invalid X-Control-Token."},
            )
            return False
        return True

    def _read_json_body(self) -> dict[str, Any] | None:
        raw_len = self.headers.get("Content-Length")
        if raw_len is None:
            return {}
        try:
            length = int(raw_len)
        except ValueError:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid Content-Length."})
            return None
        if length < 0:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Negative Content-Length."})
            return None
        if length > MAX_BODY_BYTES:
            self._send_json(
                HTTPStatus.REQUEST_ENTITY_TOO_LARGE,
                {"error": f"Request body exceeds {MAX_BODY_BYTES} bytes."},
            )
            return None
        if length == 0:
            return {}

        raw = self.rfile.read(length)
        if len(raw) > MAX_BODY_BYTES:
            self._send_json(
                HTTPStatus.REQUEST_ENTITY_TOO_LARGE,
                {"error": f"Request body exceeds {MAX_BODY_BYTES} bytes."},
            )
            return None

        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": f"Invalid JSON: {exc}"})
            return None

        if not isinstance(data, dict):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "JSON body must be an object."})
            return None
        return data

    def do_GET(self) -> None:
        if not self._check_host():
            return

        path = urlparse(self.path).path

        if path == "/api/state":
            self._send_json(HTTPStatus.OK, self.server.controller.state())
            return

        if path in STATIC_ROUTES:
            filename, content_type = STATIC_ROUTES[path]
            file_path = self.server.static_dir / filename
            if not file_path.is_file():
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {"error": f"Static asset not found: {filename}"},
                )
                return
            try:
                content = file_path.read_text(encoding="utf-8")
            except OSError as exc:
                self._send_json(
                    HTTPStatus.INTERNAL_SERVER_ERROR,
                    {"error": f"Failed to read asset: {exc}"},
                )
                return
            injected = content.replace("__TOKEN__", self.server.control_token)
            self._send_bytes(HTTPStatus.OK, content_type, injected.encode("utf-8"))
            return

        self._send_json(HTTPStatus.NOT_FOUND, {"error": "Not found."})

    def do_POST(self) -> None:
        if not self._check_host():
            return
        if not self._check_token():
            return

        path = urlparse(self.path).path
        body = self._read_json_body()
        if body is None:
            return

        if path == "/api/heartbeat":
            self.server.controller.heartbeat()
            self._send_json(HTTPStatus.OK, {"ok": True})
            return

        if path == "/api/stop":
            stopped = self.server.controller.stop(reason="user stop")
            self._send_json(
                HTTPStatus.OK,
                {
                    "ok": True,
                    "stopped": stopped,
                    "state": self.server.controller.state(),
                },
            )
            return

        if path == "/api/start":
            try:
                state = self.server.controller.start(body)
            except ValueError as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return
            except RuntimeError as exc:
                self._send_json(HTTPStatus.CONFLICT, {"error": str(exc)})
                return
            self._send_json(HTTPStatus.OK, {"ok": True, "state": state})
            return

        self._send_json(HTTPStatus.NOT_FOUND, {"error": "Not found."})


def create_server(
    port: int = DEFAULT_LIVE_PORT,
    simulate: bool = False,
    controller: RobotController | None = None,
    token: str | None = None,
    static_dir: Path = STATIC_DIR,
) -> ControlHTTPServer:
    """Create a configured ``ControlHTTPServer`` bound to ``127.0.0.1:<port>``."""
    ctrl = controller or RobotController(simulate=simulate)
    tok = token or secrets.token_hex(24)
    return ControlHTTPServer(("127.0.0.1", port), ctrl, tok, static_dir=static_dir)


def _start_stdin_watcher(server: ControlHTTPServer) -> threading.Thread:
    def _watch() -> None:
        try:
            while True:
                chunk = sys.stdin.buffer.read(1)
                if not chunk:
                    break
        except (OSError, ValueError):
            pass
        server.shutdown()

    thread = threading.Thread(
        target=_watch,
        name="panel-stdin-watcher",
        daemon=True,
    )
    thread.start()
    return thread


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ECSE 211 robot control panel server")
    parser.add_argument(
        "--port",
        type=int,
        default=None,
        help="Loopback port to bind (default: 8765 with --simulate, else 8766)",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="Run in demo simulation mode without hardware",
    )
    parser.add_argument(
        "--exit-on-stdin-close",
        action="store_true",
        help="Shut down cleanly when stdin reaches EOF (for SSH tunnels)",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    ns = _parse_args(argv)
    port = ns.port if ns.port is not None else (
        DEFAULT_DEMO_PORT if ns.simulate else DEFAULT_LIVE_PORT
    )

    try:
        lock_file = acquire_instance_lock()
    except RuntimeError as exc:
        print(f"Error: {exc}", file=sys.stderr, flush=True)
        return 1

    server = create_server(port=port, simulate=ns.simulate)

    def _handle_sig(_signum: int, _frame: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    if ns.exit_on_stdin_close:
        _start_stdin_watcher(server)

    mode = "DEMO" if ns.simulate else "RASPBERRY PI"
    print(
        f"ECSE 211 Control Panel ({mode}) listening on http://127.0.0.1:{server.server_address[1]}",
        flush=True,
    )

    try:
        server.serve_forever(poll_interval=0.25)
    finally:
        server.server_close()
        server.controller.shutdown()
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        lock_file.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
