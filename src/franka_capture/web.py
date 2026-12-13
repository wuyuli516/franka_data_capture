"""Loopback-only controls for recording, JPEG preview and dataset export."""

from __future__ import annotations

import base64
import json
import os
import shutil
import socket
import struct
from http.server import ThreadingHTTPServer
from pathlib import Path
from socketserver import TCPServer
from threading import Lock
from typing import Protocol

from .operator_http import (
    DOWNLOAD,
    HANDOFF_SETTINGS_PATH,
    PAGES,
    POST_FIELDS,
    PREVIEW,
    LocalHandler,
)
from .recording import CaptureError, Collector

_ASSETS = Path(__file__).parent


class DatasetOperations(Protocol):
    def catalog(self) -> dict: ...
    def start(self, ids: list[str]) -> dict: ...
    def start_recording(self, task: str, target: int | None = None) -> dict: ...
    def retry_conversion(self, item: str) -> dict: ...
    def finish_recording(self, operation: str) -> dict: ...
    def finish_dataset(self) -> dict: ...
    def set_output_root(self, directory: str) -> dict: ...
    def archive(self, dataset_id: str) -> Path: ...


class OperatorServer(ThreadingHTTPServer):
    daemon_threads = True
    serve_page = True

    def __init__(
        self, port: int | str, collector: Collector, datasets: DatasetOperations | None = None
    ) -> None:
        from .follow_control import FollowClient

        self.collector = collector
        self.action_lock = Lock()
        self.datasets = datasets
        socket_path = os.environ.get("FRANKA_CAPTURE_FOLLOW_SOCKET")
        self.follow = FollowClient(socket_path) if socket_path else None
        address = ("127.0.0.1", port) if self.address_family == socket.AF_INET else port
        super().__init__(address, OperatorHandler)


class UnixOperatorServer(OperatorServer):
    address_family = socket.AF_UNIX
    serve_page = False

    def __init__(self, path, collector, datasets, *, operator) -> None:
        self.socket_path = path
        self._bound = False
        self.operator = operator
        super().__init__(str(path), collector, datasets)

    def server_bind(self) -> None:
        TCPServer.server_bind(self)
        self._bound = True
        self.server_name, self.server_port = "localhost", 0
        # Keep the operator's named access ACL inherited from the API directory.
        self.socket_path.chmod(0o660)

    def server_close(self) -> None:
        super().server_close()
        # An unsuccessful bind must not remove another active listener.
        if self._bound:
            self.socket_path.unlink(missing_ok=True)
            self._bound = False

    def verify_request(self, request, client_address) -> bool:
        credentials = request.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
        _, uid, _ = struct.unpack("3i", credentials)
        return uid in (os.geteuid(), self.operator)


class OperatorHandler(LocalHandler):
    server: OperatorServer

    def _follow_status(self) -> dict:
        follow = getattr(self.server, "follow", None)
        return follow.status() if follow else {"phase": "unmanaged"}

    def _download(self, dataset_id: str) -> None:
        datasets = self.server.datasets
        try:
            if datasets is None:
                raise FileNotFoundError
            archive = datasets.archive(dataset_id).open("rb")
        except FileNotFoundError:
            self._json(404, {"error": "dataset archive not found"})
            return
        except OSError as exc:
            self._json(500, {"error": str(exc)})
            return
        with archive:
            try:
                size = os.fstat(archive.fileno()).st_size
            except OSError as exc:
                self._json(500, {"error": str(exc)})
                return
            try:
                self._headers(200, "application/zip", size)
                self.send_header("Content-Disposition", f'attachment; filename="{dataset_id}.zip"')
                self.end_headers()
                shutil.copyfileobj(archive, self.wfile, length=64 * 1024)
            except OSError:
                # No second response after the ZIP headers have been written.
                pass

    def do_GET(self) -> None:
        if not self._allowed_origin():
            self._json(403, {"error": "same-origin local access only"})
            return
        if self.server.serve_page and (page := PAGES.get(self.path)):
            self._respond(200, (_ASSETS / page[0]).read_bytes(), page[1])
        elif self.path == HANDOFF_SETTINGS_PATH and not self.server.serve_page:
            self._json(200, self.server.collector.handoff_settings())
        elif self.path == "/api/follow/status":
            status = self._follow_status()
            if status.get("phase") == "following":
                status["episode_alignment"] = self.server.collector.alignment_preview()
            self._json(200, status)
        elif self.path == "/api/status":
            status = dict(self.server.collector.status())
            status["follow"] = self._follow_status()
            self._json(200, status)
        elif self.path == "/api/datasets":
            datasets = self.server.datasets
            try:
                catalog = (
                    datasets.catalog()
                    if datasets is not None
                    else {
                        "episodes": [],
                        "datasets": [],
                        "job": {"state": "idle", "id": None, "error": None},
                        "available": False,
                    }
                )
            except OSError as exc:
                self._json(500, {"error": str(exc)})
            else:
                self._json(200, catalog)
        elif match := DOWNLOAD.fullmatch(self.path):
            self._download(match[1])
        elif match := PREVIEW.fullmatch(self.path):
            cameras = getattr(self.server.collector, "cameras", {})
            if match[1] not in cameras:
                self._json(404, {"error": "camera is not configured"})
            else:
                self._preview(cameras[match[1]], match[2])
        elif self.path in ("/preview/color.jpg", "/preview/depth.jpg"):
            self._preview(self.server.collector.camera, self.path.rsplit("/", 1)[1])
        else:
            self._json(404, {"error": "unknown endpoint"})

    def _preview(self, camera, mode: str) -> None:
        try:
            frame = camera.frame()
        except RuntimeError as exc:
            self._json(503, {"error": str(exc)})
            return
        if mode == "rgbd.json":
            self._json(
                200,
                {
                    "color": base64.b64encode(frame.color_jpeg).decode("ascii"),
                    "depth": base64.b64encode(frame.depth_jpeg).decode("ascii"),
                },
            )
        else:
            image = frame.color_jpeg if mode == "color.jpg" else frame.depth_jpeg
            self._respond(200, image, "image/jpeg")

    def _read_body(self, required: set[str], max_length: int) -> dict:
        body = json.loads(self._read_json_bytes(max_length))
        optional = {"target"} if self.path == "/api/record" else set()
        if not isinstance(body, dict) or set(body) - optional != required:
            raise ValueError("invalid request fields")
        return body

    def do_POST(self) -> None:
        if not self._allowed_origin():
            self._json(403, {"error": "same-origin local access only"})
            return
        if self.path not in POST_FIELDS:
            self._json(404, {"error": "unknown endpoint"})
            return
        try:
            body = self._read_body(
                POST_FIELDS[self.path], 32 * 1024 if self.path == "/api/export" else 2048
            )
        except (ValueError, RecursionError, TimeoutError) as exc:
            self._json(400, {"error": str(exc)})
            return
        with self.server.action_lock:
            self._perform_post(body)

    def _perform_post(self, body: dict) -> None:
        exporting = self.path == "/api/export"
        datasets = self.server.datasets
        collector = self.server.collector
        try:
            if self.path in ("/api/follow/start", "/api/follow/stop"):
                starting = self.path.endswith("/start")
                if starting and body["motion_confirmed"] is not True:
                    raise ValueError("explicit motion confirmation is required")
                follow = getattr(self.server, "follow", None)
                if not follow:
                    self._json(404, {"error": "follow control is not configured"})
                    return
                if starting and collector.status()["phase"] != "idle":
                    raise CaptureError("finish the active recording before starting follow")
                try:
                    result = follow.start(motion_confirmed=True) if starting else follow.stop()
                except RuntimeError as exc:
                    raise CaptureError(str(exc)) from exc
            elif self.path == HANDOFF_SETTINGS_PATH:
                if self.server.serve_page:
                    self._json(404, {"error": "configured tolerances require the split backend"})
                    return
                result = collector.set_handoff_settings(body)
            elif self.path == "/api/dataset/output":
                if datasets is None:
                    self._json(503, {"error": "dataset conversion is not configured"})
                    return
                result = datasets.set_output_root(body["directory"])
            elif self.path == "/api/dataset/retry":
                if datasets is None:
                    self._json(503, {"error": "dataset conversion is not configured"})
                    return
                result = datasets.retry_conversion(body["episode"])
            elif self.path == "/api/dataset/finish":
                if datasets is None:
                    self._json(503, {"error": "dataset conversion is not configured"})
                    return
                result = datasets.finish_dataset()
            elif exporting:
                ids = body["episodes"]
                if (
                    not isinstance(ids, list)
                    or not ids
                    or not all(isinstance(eid, str) and eid for eid in ids)
                ):
                    raise ValueError("select one or more episodes")
                if datasets is None:
                    self._json(503, {"error": "dataset conversion is not configured"})
                    return
                result = datasets.start(ids)
            elif self.path == "/api/initial-pose":
                result = collector.edit_initial_pose(body["operation"])
            elif self.path == "/api/record":
                if "target" in body:
                    if datasets is None:
                        self._json(503, {"error": "dataset conversion is not configured"})
                        return
                    result = datasets.start_recording(body["task"], body["target"])
                else:
                    start = datasets.start_recording if datasets is not None else collector.start
                    result = start(body["task"])
            else:
                finish = datasets.finish_recording if datasets is not None else collector.finish
                result = finish(self.path.rsplit("/", 1)[1])
        except (ValueError, RecursionError, TimeoutError) as exc:
            self._json(400, {"error": str(exc)})
        except CaptureError as exc:
            self._json(409, {"error": str(exc)})
        except OSError as exc:
            self._json(500, {"error": str(exc)})
        else:
            self._json(202 if exporting or self.path == "/api/dataset/finish" else 200, result)
