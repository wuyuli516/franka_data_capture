"""Serve the operator's editable page and relay the bounded local capture API."""

from __future__ import annotations

import argparse
import http.client
import os
import shutil
import socket
import sys
import time
from http.server import ThreadingHTTPServer
from pathlib import Path
from socketserver import BaseServer
from threading import Thread

from .desk_readiness import DeskReadiness
from .operator_http import (
    DOWNLOAD,
    HANDOFF_SETTINGS_PATH,
    PAGES,
    POST_FIELDS,
    PREVIEW,
    STATUS_PATHS,
    LocalHandler,
    UnixHTTPConnection,
)

_ASSETS = Path(__file__).parent


class UIServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(
        self, listener: socket.socket, backend: Path, desk: DeskReadiness | None = None
    ) -> None:
        self.socket = listener
        self.backend = backend
        self.desk = desk
        BaseServer.__init__(self, listener.getsockname(), UIHandler)


class UIHandler(LocalHandler):
    server: UIServer

    def do_GET(self) -> None:
        if not self._allowed_origin():
            self._json(403, {"error": "same-origin local access only"})
        elif self.path == "/api/desk-readiness" and self.server.desk is not None:
            self._json(200, self.server.desk.status())
        elif page := PAGES.get(self.path):
            data = (_ASSETS / page[0]).read_bytes()
            if self.path == "/" and self.server.desk is not None:
                data = data.replace(b'data-desk-check="off"', b'data-desk-check="required"', 1)
            self._respond(200, data, page[1])
        elif (
            self.path in STATUS_PATHS
            or DOWNLOAD.fullmatch(self.path)
            or PREVIEW.fullmatch(self.path)
        ):
            self._relay()
        else:
            self._json(404, {"error": "unknown endpoint"})

    def do_POST(self) -> None:
        if not self._allowed_origin():
            self._json(403, {"error": "same-origin local access only"})
            return
        if self.path not in POST_FIELDS:
            self._json(404, {"error": "unknown endpoint"})
            return
        try:
            data = self._read_json_bytes(32 * 1024 if self.path == "/api/export" else 2048)
        except (ValueError, TimeoutError) as exc:
            self._json(400, {"error": str(exc)})
            return
        if self.path == "/api/follow/start" and self.server.desk is not None:
            readiness = self.server.desk.status(fresh=True)
            if not readiness["ready"]:
                self._json(409, {"error": "；".join(readiness["issues"])})
                return
        self._relay(data)

    def _relay(self, data: bytes | None = None) -> None:
        conn = UnixHTTPConnection(self.server.backend, timeout=8)
        headers = {"Content-Type": "application/json"} if data is not None else {}
        try:
            conn.request(self.command, self.path, data, headers=headers)
            response = conn.getresponse()
            length = int(response.headers["Content-Length"])
        except (OSError, ValueError, TypeError, http.client.HTTPException):
            conn.close()
            self._json(503, {"error": "无法连接数采控制服务"})
            return
        try:
            self._headers(response.status, response.headers["Content-Type"], length)
            if disposition := response.headers.get("Content-Disposition"):
                self.send_header("Content-Disposition", disposition)
            self.end_headers()
            shutil.copyfileobj(response, self.wfile, length=64 * 1024)
        except (OSError, http.client.HTTPException):
            # The response already started. The client detects a short file.
            pass
        finally:
            conn.close()


def apply_repo_settings(backend: Path, config: Path) -> None:
    """Submit an optional operator config after the backend opens its socket."""
    try:
        with config.open("rb") as stream:
            body = stream.read(2049)
    except FileNotFoundError:
        return
    except OSError as exc:
        print(f"{config}: {exc}", file=sys.stderr, flush=True)
        return
    if not 0 < len(body) <= 2048:
        print(f"{config}: expected a JSON file of at most 2048 bytes", file=sys.stderr, flush=True)
        return

    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        conn = UnixHTTPConnection(backend, timeout=1)
        try:
            conn.request(
                "POST",
                HANDOFF_SETTINGS_PATH,
                body,
                headers={"Content-Type": "application/json"},
            )
            response = conn.getresponse()
            if response.status != 200:
                reason = response.read(2048).decode(errors="replace")
                print(f"{config}: HTTP {response.status} {reason}", file=sys.stderr, flush=True)
            return
        except (OSError, http.client.HTTPException):
            time.sleep(0.5)
        finally:
            conn.close()
    print(f"{config}: backend did not accept a connection", file=sys.stderr, flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", type=Path, required=True)
    parser.add_argument("--port", type=int, help="bind an independent loopback UI")
    args = parser.parse_args()
    if args.port is None:
        if os.environ.get("LISTEN_PID") != str(os.getpid()) or os.environ.get("LISTEN_FDS") != "1":
            parser.error("start the UI through its systemd socket or pass --port")
        listener = socket.socket(fileno=3)
    else:
        listener = socket.create_server(("127.0.0.1", args.port))
    config = Path.cwd() / "config/follow.json"
    Thread(target=apply_repo_settings, args=(args.backend, config), daemon=True).start()
    desk = DeskReadiness(Path.cwd() / "config/desk-status.json") if args.port is not None else None
    with listener, UIServer(listener, args.backend, desk=desk) as server:
        server.serve_forever(poll_interval=0.2)


if __name__ == "__main__":
    main()
