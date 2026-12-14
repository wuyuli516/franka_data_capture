import json
import os
import socket
from contextlib import contextmanager
from http.client import HTTPConnection
from threading import Thread

from franka_capture.desk_readiness import DeskReadiness, DeskStatusError
from franka_capture.operator_ui import UIServer, apply_repo_settings
from franka_capture.web import UnixOperatorServer


class CollectorStub:
    def __init__(self):
        self.handoff = None

    def handoff_settings(self):
        return self.handoff

    def set_handoff_settings(self, values):
        self.handoff = values
        return values

    def status(self):
        return {"phase": "idle"}


class FollowStub:
    def __init__(self):
        self.starts = 0

    def status(self):
        return {
            "phase": "idle",
            "start_enabled": True,
            "home_degrees": [0] * 7,
            "gripper_open_mm": 90,
        }

    def start(self, *, motion_confirmed):
        assert motion_confirmed
        self.starts += 1
        return {"phase": "starting"}


@contextmanager
def serving(server):
    with server:
        thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02})
        thread.start()
        try:
            yield
        finally:
            server.shutdown()
            thread.join()


def request(listener, path, body=None, headers=None):
    conn = HTTPConnection(*listener, timeout=3)
    try:
        if body is None:
            conn.request("GET", path, headers=headers or {})
        else:
            conn.request(
                "POST", path, json.dumps(body), headers={"Content-Type": "application/json"}
            )
        response = conn.getresponse()
        return response.status, response.read()
    finally:
        conn.close()


def test_split_ui_can_request_follow_and_restart_independently(tmp_path):
    path = tmp_path / "api"
    backend = UnixOperatorServer(path, CollectorStub(), None, operator=os.getuid())
    follow = backend.follow = FollowStub()
    with serving(backend):
        listener = socket.create_server(("127.0.0.1", 0))
        address = listener.getsockname()
        with serving(UIServer(listener, path)):
            status, page = request(address, "/")
            assert status == 200
            assert b"motion-confirmed" in page
            assert b'role="radiogroup" aria-labelledby="ui-language-label"' in page
            assert page.count(b'type="radio" name="franka-language"') == 2
            assert request(address, "/assets/operator_language.mjs")[0] == 200
            assert request(address, "/assets/startup-alignment.mjs")[0] == 200
            assert (
                request(address, "/api/status", headers={"Origin": "https://elsewhere"})[0] == 403
            )
            assert request(address, "/api/status")[0] == 200
            assert follow.starts == 0
            assert request(address, "/api/follow/start", {"motion_confirmed": False})[0] == 400
            assert request(address, "/api/follow/start", {})[0] == 400
            assert request(address, "/api/follow/start", {"motion_confirmed": True})[0] == 200
        listener = socket.create_server(("127.0.0.1", 0))
        address = listener.getsockname()
        with serving(UIServer(listener, path)):
            assert request(address, "/api/status")[0] == 200
        assert follow.starts == 1


def test_split_ui_applies_repo_settings_to_control_backend(tmp_path):
    socket_path = tmp_path / "api"
    collector = CollectorStub()
    config = tmp_path / "follow.json"
    values = {"handoff_joint_tolerance_deg": 4, "handoff_gripper_tolerance_pp": 11}
    config.write_text(json.dumps(values))
    with serving(UnixOperatorServer(socket_path, collector, None, operator=os.getuid())):
        apply_repo_settings(socket_path, config)
        assert collector.handoff == values
        listener = socket.create_server(("127.0.0.1", 0))
        address = listener.getsockname()
        with serving(UIServer(listener, socket_path)):
            status, data = request(address, "/api/follow/tolerances")
            assert status == 200
            assert json.loads(data) == values


def test_standalone_ui_displays_desk_checks_and_denies_start(tmp_path, monkeypatch):
    config = tmp_path / "desk.json"
    config.write_text(json.dumps({"address": "172.16.0.2", "certificate_sha256": "a" * 64}))
    desk = DeskReadiness(config)
    reading = {
        "/api/fci": {"status": "Inactive"},
        "/api/arm/joints": [
            {"joint": joint, "brakeStatus": "Locked" if joint == 3 else "Unlocked"}
            for joint in range(1, 8)
        ],
    }
    monkeypatch.setattr(desk, "_get", reading.__getitem__)
    path = tmp_path / "api"
    backend = UnixOperatorServer(path, CollectorStub(), None, operator=os.getuid())
    follow = backend.follow = FollowStub()
    with serving(backend):
        listener = socket.create_server(("127.0.0.1", 0))
        address = listener.getsockname()
        with serving(UIServer(listener, path, desk=desk)):
            assert b'data-desk-check="required"' in request(address, "/")[1]
            status, body = request(address, "/api/desk-readiness")
            assert status == 200
            assert json.loads(body)["issues"] == ["FCI 未开启", "关节已锁定（J3）"]
            assert request(address, "/api/follow/start", {"motion_confirmed": True})[0] == 409
            reading["/api/fci"]["status"] = "Active"
            assert request(address, "/api/follow/start", {"motion_confirmed": True})[0] == 409
            reading["/api/arm/joints"][2]["brakeStatus"] = "Unlocked"
            assert request(address, "/api/follow/start", {"motion_confirmed": True})[0] == 200
        assert follow.starts == 1


def test_unknown_desk_state_does_not_allow_start(tmp_path, monkeypatch):
    config = tmp_path / "desk.json"
    config.write_text(json.dumps({"address": "172.16.0.2", "certificate_sha256": "a" * 64}))
    desk = DeskReadiness(config)

    def read(path):
        if path == "/api/fci":
            return {"status": "Active"}
        raise DeskStatusError("测试状态不可读")

    monkeypatch.setattr(desk, "_get", read)
    state = desk.status()
    assert state["fci"] == "active"
    assert state["brakes"] == "unknown"
    assert not state["ready"]
    assert state["issues"] == ["无法确认关节锁状态（测试状态不可读）"]
