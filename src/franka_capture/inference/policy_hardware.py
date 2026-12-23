"""Camera snapshots, read-only FR3 feedback and the optional local motion adapter."""

from __future__ import annotations

import io
from datetime import datetime
import json
import logging
import math
import os
import socket
import sys
import select
import subprocess
from pathlib import Path
from threading import Lock
from time import monotonic

import numpy as np
from PIL import Image

from .scene_alignment import DirectRgb

JAW_ZERO_TOLERANCE_M = 0.0001
JAW_UPPER_TOLERANCE_M = 0.005
logger = logging.getLogger(__name__)


class Cameras(DirectRgb):
    """Share the same two RGB devices between preview, prediction and recording."""

    def __init__(self, serials):
        super().__init__(serials)
        self.capture_lock = Lock()

    def snapshot(self):
        with self.capture_lock:
            return self.raw_frames()

    def preview(self):
        images, _ = self.snapshot()
        return {view: jpeg(frame) for view, frame in images.items()}


def jpeg(frame):
    buffer = io.BytesIO()
    Image.fromarray(frame).save(buffer, format="JPEG", quality=86)
    return buffer.getvalue()


def _checked_jaw_width(width, maximum):
    upper = maximum + JAW_UPPER_TOLERANCE_M
    if not -JAW_ZERO_TOLERANCE_M <= width <= upper:
        raise RuntimeError(
            f"夹爪实测开口 {width * 1000:+.3f} mm 超出反馈范围"
            f"（{-JAW_ZERO_TOLERANCE_M * 1000:.3f}–{upper * 1000:.3f} mm，"
            f"标定最大开口 {maximum * 1000:.3f} mm）"
        )
    return max(0.0, width)


def robot_state(reader: Path, ip: str):
    """Use the existing libfranka reader, which issues no motion commands."""
    with subprocess.Popen(
        [str(reader), ip, ip], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    ) as proc:
        try:
            if not select.select([proc.stdout], [], [], 3)[0]:
                raise RuntimeError("大臂或夹爪状态读取超时")
            sample = proc.stdout.readline()
            if not sample:
                raise RuntimeError(proc.stderr.read().strip() or "大臂状态不可用")
            state = np.asarray(json.loads(sample), dtype=np.float64)
            if state.shape != (9,) or not np.isfinite(state).all() or not 0 < state[8] <= 0.10:
                raise RuntimeError("实测状态或夹爪上限无效")
            state[7] = _checked_jaw_width(state[7], state[8])
            return state[:8], float(state[8])
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


class LocalRuntime:
    """Start and stop exactly the hardware runtime owned by this UI process."""

    def __init__(self, root: Path, pose_file: Path, site_env: Path):
        self.root = root.resolve()
        self.pose_file = pose_file.resolve()
        self.site_env = site_env.resolve()
        self.lease = self.root / "runtime.pid"
        self.proc = None

    def is_ready(self):
        if self.proc is None or self.proc.poll() is not None:
            return False
        try:
            return (
                self.lease.read_text().strip() == str(self.proc.pid)
                and self.lease.with_suffix(".sock").is_socket()
            )
        except OSError:
            return False

    def prepare(self, cancelled, check_operator):
        """Launch only in response to Home and wait for both local feedback paths."""
        if cancelled.is_set():
            raise RuntimeError("已取消准备真机")
        if self.is_ready():
            return
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = self.root.stat()
        if info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise RuntimeError("本地运行目录必须由当前用户独占")
        if self.lease.exists() or self.lease.with_suffix(".sock").exists():
            raise RuntimeError("检测到别的控制会话或上次遗留的控制锁")
        log = self.root / "startup.log"
        argv = [
            "/bin/bash", "-c",
            'set -ae; source "$1"; export FRANKA_CAPTURE_SOCKET="$2";'
            ' shift 2; exec "$@"',
            "policy-runtime", str(self.site_env), str(self.root / "capture-telemetry.sock"),
            sys.executable, "-m", "franka_capture.inference.policy_runtime",
            "--initial-pose", str(self.pose_file), "--lease", str(self.lease),
        ]
        with log.open("w") as output:
            self.proc = subprocess.Popen(
                argv, stdin=subprocess.DEVNULL, stdout=output, stderr=output,
            )
        deadline = monotonic() + 90
        while monotonic() < deadline and not cancelled.is_set():
            check_operator()
            if self.is_ready():
                return
            if self.proc.poll() is not None:
                detail = log.read_text(errors="replace").strip().splitlines()
                raise RuntimeError(f"本地控制链启动失败：{detail[-1] if detail else '请检查启动日志'}")
            cancelled.wait(0.1)
        self.close()
        if cancelled.is_set():
            raise RuntimeError("已取消准备真机")
        raise RuntimeError("本地控制链未在预期时间内就绪")

    def motion(self):
        if not self.is_ready():
            raise RuntimeError("请先点「到 Initial Pose」启动本地控制链")
        return NodeMotion(self.lease, self.proc.pid)

    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=35)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError("本地控制链尚未确认退出，请查看现场状态") from exc


class NodeMotion:
    """Request physical units over the private, UI-owned Unix socket."""

    def __init__(self, lease: Path, owner: int):
        self.lease = lease
        self.owner = owner
        self.jaw_max = None
        self.reported_zero_offset = False

    def __enter__(self):
        self.state()
        return self

    def __exit__(self, *exc):
        pass

    def _rpc(self, request):
        if self.lease.read_text().strip() != str(self.owner):
            raise RuntimeError("本地真机控制会话已更换")
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(1.5)
            connection.connect(str(self.lease.with_suffix(".sock")))
            connection.sendall(json.dumps(request, allow_nan=False).encode() + b"\n")
            with connection.makefile("rb") as response:
                result = json.loads(response.readline(4096))
        if "error" in result:
            raise RuntimeError(result["error"])
        return result

    def state(self):
        reply = self._rpc({"op": "state"})
        self.jaw_max = float(reply["jaw_max"])
        result = np.asarray(reply["state"], dtype=np.float64)
        if result.shape != (8,) or not np.isfinite(result).all() or not 0 < self.jaw_max <= 0.10:
            raise RuntimeError("本地机械臂接口返回无效状态")
        raw_width = result[7]
        result[7] = _checked_jaw_width(raw_width, self.jaw_max)
        if raw_width < 0 and not self.reported_zero_offset:
            logger.warning("夹爪零点附近读数 %.3f mm，按 0 mm 处理", raw_width * 1000)
            self.reported_zero_offset = True
        return result

    def command(self, target):
        if len(target) != 8 or not all(map(math.isfinite, target)):
            raise RuntimeError("拒绝无效关节或夹爪目标")
        if not 0 <= target[7] <= self.jaw_max:
            raise RuntimeError("拒绝超出校验上限的夹爪命令")
        self._rpc({"op": "target", "target": target.tolist()})

    def hold_position(self):
        """Hold the measured arm position without issuing a new gripper command."""
        self._rpc({"op": "hold_position"})


def wall_time():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")
