"""Common local HTTP transport and the operator API routes."""

from __future__ import annotations

import http.client
import json
import re
import socket
from http.server import BaseHTTPRequestHandler

HOST = re.compile(r"(?:localhost|127\.0\.0\.1)(?::([0-9]{1,5}))?", re.IGNORECASE)
DOWNLOAD = re.compile(r"/api/datasets/([A-Za-z0-9_-]{1,128})/download")
PREVIEW = re.compile(r"/preview/(default|left|right)/(color\.jpg|depth\.jpg|rgbd\.json)")
PAGES = {
    "/": ("operator_page.html", "text/html; charset=utf-8"),
    "/assets/operator_language.mjs": ("operator_language.mjs", "text/javascript; charset=utf-8"),
    "/assets/startup-alignment.mjs": ("startup_alignment.mjs", "text/javascript; charset=utf-8"),
}
HANDOFF_SETTINGS_PATH = "/api/follow/tolerances"
STATUS_PATHS = {
    "/api/status",
    "/api/follow/status",
    HANDOFF_SETTINGS_PATH,
    "/api/datasets",
    "/preview/color.jpg",
    "/preview/depth.jpg",
}
POST_FIELDS = {
    HANDOFF_SETTINGS_PATH: {"handoff_joint_tolerance_deg", "handoff_gripper_tolerance_pp"},
    "/api/record": {"task"},
    "/api/save": set(),
    "/api/discard": set(),
    "/api/initial-pose": {"operation"},
    "/api/export": {"episodes"},
    "/api/dataset/finish": set(),
    "/api/dataset/retry": {"episode"},
    "/api/dataset/output": {"directory"},
    "/api/follow/start": {"motion_confirmed"},
    "/api/follow/stop": set(),
}


class UnixHTTPConnection(http.client.HTTPConnection):
    def __init__(self, path, *, timeout: float) -> None:
        super().__init__("localhost", timeout=timeout)
        self.path = str(path)

    def connect(self) -> None:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.settimeout(self.timeout)
            sock.connect(self.path)
        except BaseException:
            sock.close()
            raise
        self.sock = sock


class LocalHandler(BaseHTTPRequestHandler):
    def setup(self) -> None:
        super().setup()
        self.connection.settimeout(5)

    def log_message(self, *args) -> None:
        pass

    def _allowed_origin(self) -> bool:
        hosts = self.headers.get_all("Host", [])
        if len(hosts) != 1 or not (host := HOST.fullmatch(hosts[0])):
            return False
        if host[1] and not 1 <= int(host[1]) <= 65535:
            return False
        origins = self.headers.get_all("Origin", [])
        if origins and origins != ["http://" + hosts[0]]:
            return False
        sites = self.headers.get_all("Sec-Fetch-Site", [])
        return not sites or sites in (["same-origin"], ["none"])

    def _headers(self, code: int, content_type: str, length: int) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")

    def _respond(self, code: int, body: bytes, content_type: str) -> None:
        try:
            self._headers(code, content_type, len(body))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def _json(self, code: int, value: dict) -> None:
        self._respond(code, json.dumps(value, ensure_ascii=False).encode(), "application/json")

    def _read_json_bytes(self, max_length: int) -> bytes:
        sizes = self.headers.get_all("Content-Length", [])
        if (
            len(sizes) != 1
            or not re.fullmatch(r"[0-9]{1,5}", sizes[0])
            or not 1 <= (length := int(sizes[0])) <= max_length
            or self.headers.get_all("Transfer-Encoding")
            or self.headers.get_content_type() != "application/json"
        ):
            raise ValueError("bounded application/json body required")
        raw = self.rfile.read(length)
        if len(raw) != length:
            raise ValueError("incomplete JSON body")
        return raw
