"""Show recorded setup frames beside read-only live camera previews."""

from __future__ import annotations

import argparse
from base64 import b64encode
from datetime import datetime
from http.client import HTTPConnection, HTTPException
from http.server import ThreadingHTTPServer
from io import BytesIO
import json
from pathlib import Path
import re
import shutil
import subprocess
from threading import Lock, Timer
from time import monotonic

import numpy as np
from PIL import Image

from franka_capture.operator_http import LocalHandler

from .site_config import DEFAULT_SITE_CONFIG, load_site_config

VIEWS = ("fixed", "wrist")
CAPTURE_ROLES = ("left", "right")
REFERENCE = re.compile(r"/reference/(\d+)/(fixed|wrist)\.png")
PAGE = Path(__file__).with_name("scene_alignment.html")
IDLE_SECONDS = 3.0


def read_references(folder: Path) -> tuple[list[dict], dict[tuple[int, str], bytes]]:
    """Load the first demonstration frame for both views of each task."""
    tasks = []
    images = {}
    for entry in json.loads((folder / "manifest.json").read_text()):
        task = int(entry["task_index"])
        tasks.append({"id": task, "episode": int(entry["episode"]), "prompt": entry["prompt"]})
        for view in VIEWS:
            path = folder / f"task{task}_{view}.png"
            images[task, view] = path.read_bytes()
    if len(tasks) != 4 or len(images) != 8:
        raise ValueError("The reference folder needs four tasks and two images per task.")
    return tasks, images


def get_capture_previews(port: int) -> dict[str, bytes]:
    """Fetch the capture UI's existing dual RGB preview without opening devices."""
    conn = HTTPConnection("127.0.0.1", port, timeout=0.5)
    frames = {}
    try:
        for view, role in zip(VIEWS, CAPTURE_ROLES, strict=True):
            conn.request("GET", f"/preview/{role}/color.jpg")
            response = conn.getresponse()
            if response.status != 200:
                raise OSError(f"Capture preview returned HTTP {response.status}.")
            data = response.read(1_000_001)
            if len(data) > 1_000_000 or not data.startswith(b"\xff\xd8"):
                raise OSError("Capture preview did not return a complete JPEG.")
            frames[view] = data
    finally:
        conn.close()
    return frames


class DirectRgb:
    """Lease the two RGB devices until the last preview request becomes idle."""

    def __init__(self, serials: dict[str, str]) -> None:
        self.serials = serials
        self.pipelines: dict = {}
        self.lock = Lock()
        self.timer: Timer | None = None
        self.last_read = 0.0

    def _open(self) -> None:
        import pyrealsense2 as rs

        devices = sorted(str(path) for path in Path("/dev").glob("video*"))
        if devices and shutil.which("fuser"):
            taken = subprocess.run(
                ["fuser", "-s", *devices], capture_output=True, timeout=2, check=False
            )
            if taken.returncode == 0:
                raise RuntimeError("相机已被其他程序占用，请使用现有相机预览。")
        for view, serial in self.serials.items():
            cfg = rs.config()
            cfg.enable_device(serial)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 15)
            pipe = rs.pipeline()
            pipe.start(cfg)
            self.pipelines[view] = pipe

    def _close(self) -> None:
        for pipe in self.pipelines.values():
            try:
                pipe.stop()
            except RuntimeError:
                pass
        self.pipelines.clear()

    def close(self) -> None:
        """Release devices immediately before switching to the capture preview."""
        with self.lock:
            if self.timer is not None:
                self.timer.cancel()
                self.timer = None
            self._close()

    def _close_if_idle(self) -> None:
        with self.lock:
            if monotonic() - self.last_read >= IDLE_SECONDS:
                self._close()
                self.timer = None

    def raw_frames(self):
        """Read two owned RGB arrays with a local monotonic timestamp."""
        with self.lock:
            opening = not self.pipelines
            try:
                if opening:
                    self._open()
                for _ in range(12 if opening else 1):
                    color = {
                        view: pipe.wait_for_frames(1000).get_color_frame()
                        for view, pipe in self.pipelines.items()
                    }
                images = {}
                for view, frame in color.items():
                    if not frame:
                        raise RuntimeError(f"相机 {view} 暂未返回 RGB 画面。")
                    images[view] = np.asanyarray(frame.get_data()).copy()
            except (RuntimeError, OSError, subprocess.TimeoutExpired):
                self._close()
                raise
            self.last_read = monotonic()
            if self.timer is not None:
                self.timer.cancel()
            self.timer = Timer(IDLE_SECONDS, self._close_if_idle)
            self.timer.daemon = True
            self.timer.start()
            return images, self.last_read

    def frames(self) -> dict[str, bytes]:
        """Encode the current RGB pair for the alignment page."""
        images, _ = self.raw_frames()
        preview = {}
        for view, frame in images.items():
            buffer = BytesIO()
            Image.fromarray(frame).save(buffer, format="JPEG", quality=87)
            preview[view] = buffer.getvalue()
        return preview


def make_handler(tasks, references, preview_port: int, direct: DirectRgb | None):
    """Expose the page, recorded frames, and current snapshots over loopback."""

    class Handler(LocalHandler):
        def do_GET(self) -> None:
            if not self._allowed_origin():
                self._json(403, {"error": "仅允许本机同源访问"})
                return
            if self.path == "/":
                self._respond(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/api/tasks":
                self._json(200, {"tasks": tasks})
            elif self.path == "/api/live":
                self._live()
            elif match := REFERENCE.fullmatch(self.path):
                key = (int(match[1]), match[2])
                if key not in references:
                    self._json(404, {"error": "参考画面不存在"})
                    return
                self._respond(200, references[key], "image/png")
            else:
                self._json(404, {"error": "页面不存在"})

        def _live(self) -> None:
            try:
                try:
                    frames = get_capture_previews(preview_port)
                    source = "capture"
                    if direct is not None:
                        direct.close()
                except (OSError, HTTPException):
                    if direct is None:
                        raise RuntimeError("采集页预览当前不可用。") from None
                    frames = direct.frames()
                    source = "direct"
            except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
                self._json(503, {"error": str(exc)})
                return
            self._json(
                200,
                {
                    "time": datetime.now().astimezone().isoformat(timespec="seconds"),
                    "source": source,
                    "views": {view: b64encode(data).decode() for view, data in frames.items()},
                },
            )

    return Handler


def main() -> None:
    """Run a camera-only alignment page, separate from recording and control."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--references", type=Path, required=True)
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--preview-port", type=int, default=8079)
    parser.add_argument("--local-config", type=Path, default=DEFAULT_SITE_CONFIG)
    parser.add_argument("--fixed-serial")
    parser.add_argument("--wrist-serial")
    args = parser.parse_args()
    if not args.fixed_serial and not args.wrist_serial:
        try:
            site = load_site_config(args.local_config)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        args.fixed_serial, args.wrist_serial = site.get("fixed_serial"), site.get("wrist_serial")
    if bool(args.fixed_serial) != bool(args.wrist_serial) or (
        args.fixed_serial and args.fixed_serial == args.wrist_serial
    ):
        parser.error("Provide two distinct serial numbers to enable direct RGB preview.")
    if args.port == args.preview_port:
        parser.error("The alignment page requires its own port.")
    tasks, refs = read_references(args.references)
    direct = (
        DirectRgb({"fixed": args.fixed_serial, "wrist": args.wrist_serial})
        if args.fixed_serial
        else None
    )
    handler = make_handler(tasks, refs, args.preview_port, direct)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
            print(f"Scene alignment: http://127.0.0.1:{args.port}", flush=True)
            server.serve_forever()
    finally:
        if direct is not None:
            direct.close()


if __name__ == "__main__":
    main()
