"""Exercise the alignment routes without connecting cameras or a robot."""

from base64 import b64decode
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from unittest import TestCase, mock

from franka_capture.inference.scene_alignment import make_handler, read_references


class SceneAlignmentTest(TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        entries = [
            {"task_index": task, "episode": task * 30, "prompt": f"task {task}"}
            for task in range(4)
        ]
        (root / "manifest.json").write_text(json.dumps(entries))
        for task in range(4):
            for view in ("fixed", "wrist"):
                (root / f"task{task}_{view}.png").write_bytes(f"{task} {view}".encode())
        self.tasks, self.refs = read_references(root)

    def get(self, path, *, direct=None, method="GET"):
        handler = make_handler(self.tasks, self.refs, 8079, direct)
        with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
            worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
            worker.start()
            conn = HTTPConnection("127.0.0.1", server.server_port)
            try:
                conn.request(method, path)
                response = conn.getresponse()
                return response.status, response.read()
            finally:
                conn.close()
                server.shutdown()
                worker.join()

    def test_each_task_has_two_reference_paths(self):
        code, body = self.get("/api/tasks")
        self.assertEqual(code, 200)
        self.assertEqual([task["id"] for task in json.loads(body)["tasks"]], list(range(4)))
        for task in range(4):
            for view in ("fixed", "wrist"):
                self.assertEqual(self.get(f"/reference/{task}/{view}.png"),
                                 (200, f"{task} {view}".encode()))

    @mock.patch("franka_capture.inference.scene_alignment.get_capture_previews")
    def test_live_preview_and_direct_fallback(self, preview):
        frames = {"fixed": b"main", "wrist": b"hand"}
        preview.return_value = frames
        code, body = self.get("/api/live")
        result = json.loads(body)
        self.assertEqual((code, result["source"]), (200, "capture"))
        self.assertEqual({key: b64decode(value) for key, value in result["views"].items()}, frames)
        preview.side_effect = OSError()
        self.assertEqual(self.get("/api/live")[0], 503)
        direct = mock.Mock()
        direct.frames.return_value = frames
        code, body = self.get("/api/live", direct=direct)
        self.assertEqual((code, json.loads(body)["source"]), (200, "direct"))

    def test_no_follow_route(self):
        self.assertEqual(self.get("/api/follow/start")[0], 404)
        self.assertEqual(self.get("/api/follow/start", method="POST")[0], 501)
