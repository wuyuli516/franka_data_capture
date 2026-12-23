"""Loopback FR3 policy preview and optional local execution console."""

from __future__ import annotations

import argparse
from base64 import b64encode
from html import escape
from http.client import HTTPException
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import signal
from subprocess import TimeoutExpired

from franka_capture.operator_http import LocalHandler

from .policy_hardware import Cameras, LocalRuntime, robot_state, wall_time
from .policy_rollout import DEFAULT_EXECUTE, PolicyRun
from .scene_alignment import REFERENCE, get_capture_previews, read_references
from .site_config import DEFAULT_SITE_CONFIG, load_site_config

PAGE = Path(__file__).with_name("policy_trials_ui.html")


def make_handler(tasks, references, camera, rollout, preview_port, *, title=None):
    task_by_id = {task["id"]: task for task in tasks}
    page = (
        PAGE.read_text(encoding="utf-8")
        .replace("{{BROWSER_TITLE}}", escape(title or "Franka · 真机推理"))
        .replace("{{HEADER_TITLE}}", escape(title or "Franka 真机推理"))
        .encode("utf-8")
    )

    class Handler(LocalHandler):
        def do_GET(self):
            if not self._allowed_origin():
                self._json(403, {"error": "仅允许本机同源访问"})
                return
            if self.path == "/":
                self._respond(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/tasks":
                self._json(200, {
                    "tasks": tasks, "default_execute": DEFAULT_EXECUTE, "recording_root": str(rollout.output),
                })
            elif self.path == "/api/status":
                self._json(200, rollout.state(operator_poll=True))
            elif self.path.startswith("/api/series/"):
                task = self.path.rsplit("/", 1)[-1]
                if not task.isdecimal() or int(task) not in task_by_id:
                    self._json(404, {"error": "任务不存在"})
                else:
                    self._json(200, {"series": rollout.series.status(int(task))})
            elif self.path == "/api/live":
                self._live()
            elif match := REFERENCE.fullmatch(self.path):
                image = references.get((int(match[1]), match[2]))
                if image is None:
                    self._json(404, {"error": "参考画面不存在"})
                else:
                    self._respond(200, image, "image/png")
            else:
                self._json(404, {"error": "页面不存在"})

        def _live(self):
            try:
                try:
                    frames = get_capture_previews(preview_port)
                    source = "capture"
                except (OSError, HTTPException):
                    frames = camera.preview()
                    source = "direct"
            except (RuntimeError, OSError, TimeoutExpired) as exc:
                self._json(503, {"error": str(exc)})
                return
            self._json(200, {
                "time": wall_time(), "source": source,
                "views": {view: b64encode(data).decode() for view, data in frames.items()},
            })

        def do_POST(self):
            if not self._allowed_origin():
                self._json(403, {"error": "仅允许本机同源访问"})
                return
            if self.path not in {
                "/api/predict", "/api/home", "/api/start", "/api/stop", "/api/result", "/api/release", "/api/series",
                "/api/recording",
            }:
                self._json(404, {"error": "页面不存在"})
                return
            try:
                values = json.loads(self._read_json_bytes(4096))
                if not isinstance(values, dict):
                    raise ValueError("请求需为 JSON 对象")
                if self.path == "/api/stop":
                    rollout.cancel(values.get("return_home") is True)
                elif self.path == "/api/release":
                    rollout.release_control()
                elif self.path == "/api/result":
                    rollout.mark(values["run_id"], values["label"], values.get("notes", ""))
                else:
                    task = task_by_id[values["task"]]
                    if self.path == "/api/predict":
                        rollout.once(task)
                    elif self.path == "/api/series":
                        rollout.configure_series(task["id"], values["goal"], values.get("new") is True)
                    else:
                        execute = values.get("execute", DEFAULT_EXECUTE)
                        series_id = values.get("series_id")
                        mode = "next" if values.get("next") is True else "run"
                        if self.path == "/api/recording":
                            recording = rollout.prepare_recording(mode, task, execute, series_id, values.get("trial_name", ""))
                            self._json(200, recording)
                            return
                        if values.get("confirmed") is not True:
                            raise ValueError("请先在现场确认运动范围已清空")
                        if self.path == "/api/home":
                            rollout.launch("home", task, execute)
                        else:
                            if rollout.motion_factory is not None and values.get("recording_confirmed") is not True:
                                raise RuntimeError("请先确认本轮录像保存位置")
                            rollout.launch(mode, task, execute, series_id, values.get("recording_id"))
                self._json(200, rollout.state())
            except (ValueError, TypeError, KeyError) as exc:
                self._json(400, {"error": str(exc)})
            except (RuntimeError, OSError, HTTPException, TimeoutExpired) as exc:
                self._json(409, {"error": str(exc)})

    return Handler


def main(argv=None, *, title=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--references", required=True, type=Path)
    parser.add_argument("--local-config", type=Path, default=DEFAULT_SITE_CONFIG)
    parser.add_argument("--initial-pose", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--fixed-serial")
    parser.add_argument("--wrist-serial")
    parser.add_argument("--robot-ip")
    parser.add_argument("--port", default=8082, type=int)
    parser.add_argument("--preview-port", default=8079, type=int)
    parser.add_argument("--policy-port", default=17055, type=int)
    parser.add_argument("--model", default="Franka π0.5 · crop-h25 · step 2000")
    parser.add_argument("--enable-motion", action="store_true")
    parser.add_argument("--runtime-dir", type=Path)
    parser.add_argument("--site-env", type=Path)
    parser.add_argument("--limits", type=Path)
    args = parser.parse_args(argv)
    try:
        site = load_site_config(args.local_config)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    fixed = args.fixed_serial or site.get("fixed_serial")
    wrist = args.wrist_serial or site.get("wrist_serial")
    robot_ip = args.robot_ip or site.get("robot_ip")
    initial_pose = args.initial_pose or site.get("initial_pose")
    site_env = args.site_env or site.get("site_env")
    if not all((fixed, wrist, robot_ip, initial_pose)):
        parser.error("Set fixed_serial, wrist_serial, robot_ip and initial_pose in the local configuration.")
    if args.port in (args.preview_port, 8081, 8090, args.policy_port):
        parser.error("Choose an independent UI port.")
    if fixed == wrist:
        parser.error("Camera serials must be different.")
    runtime = None
    limits = {}
    if args.enable_motion:
        if not args.runtime_dir or not args.limits or not site_env:
            parser.error("Motion mode requires a private runtime directory, task joint limits and site_env.")
        runtime = LocalRuntime(args.runtime_dir, Path(initial_pose), Path(site_env))
        limits = json.loads(args.limits.read_text())

    tasks, refs = read_references(args.references)
    camera = Cameras({"fixed": fixed, "wrist": wrist})
    rollout = PolicyRun(
        camera,
        lambda: robot_state(Path(".native/read_startup_pose").resolve(), robot_ip),
        runtime.motion if runtime else None, args.policy_port, args.model, Path(initial_pose),
        args.output, limits, runtime=runtime,
    )
    handler = make_handler(tasks, refs, camera, rollout, args.preview_port, title=title)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
            print(f"Franka policy UI: http://127.0.0.1:{args.port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        rollout.close()
        camera.close()


if __name__ == "__main__":
    main()
