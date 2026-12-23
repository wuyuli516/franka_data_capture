"""Record two RGB videos and timestamped policy events during a trial."""

from __future__ import annotations

import json
import os
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryFile
from threading import Event, Thread
from time import monotonic

import av

from .policy_hardware import wall_time
from .scene_alignment import VIEWS

START_FREE_BYTES = 1024**3
STOP_FREE_BYTES = 256 * 1024**2
DISK_CHECK_S = 1.0


class RecordingError(RuntimeError):
    """The recorder cannot reliably persist this trial."""


def check_space(directory: Path, *, starting: bool):
    usage = os.statvfs(directory)
    free = usage.f_bavail * usage.f_frsize
    minimum = START_FREE_BYTES if starting else STOP_FREE_BYTES
    if free < minimum:
        raise RecordingError(
            f"录像磁盘空间不足（剩余 {free / 1024**2:.0f} MiB，需至少 {minimum / 1024**2:.0f} MiB）"
        )
    if usage.f_files and usage.f_favail < (16 if starting else 8):
        raise RecordingError("录像盘可用的文件数量不足")
    return free


def check_recording_directory(root: Path):
    """Check the destination filesystem and test a real write as this user."""
    try:
        root.mkdir(parents=True, exist_ok=True)
        free = check_space(root, starting=True)
        with TemporaryFile(dir=root) as probe:
            probe.write(b"franka-recording\n")
            probe.flush()
            os.fsync(probe.fileno())
        return free
    except OSError as exc:
        raise RecordingError(f"录像目录不可写：{exc}") from exc


class Trial:
    """Own the output directory and flush video streams when the trial ends."""

    def __init__(self, directory: Path, cameras, metadata: dict):
        self.directory = directory
        self.cameras = cameras
        self.metadata = metadata
        self.stop = Event()
        self.ready = Event()
        self.error = None
        self.complete = False
        self.frames = 0
        self.thread = Thread(target=self._record_video, name="policy-video")
        self.started = monotonic()

    def __enter__(self):
        try:
            self.events = (self.directory / "events.jsonl").open("x", buffering=1)
            self.event("start", **self.metadata)
            self.thread.start()
            if not self.ready.wait(5):
                raise RecordingError("双路录像启动超时")
            self.check()
        except BaseException as exc:
            self.__exit__(type(exc), exc, exc.__traceback__)
            if isinstance(exc, OSError):
                raise RecordingError(f"无法创建录像记录：{exc}") from exc
            raise
        return self

    def __exit__(self, *exc):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join()
        if hasattr(self, "events"):
            try:
                self.events.close()
            except OSError as error:
                self.error = error
        self.complete = self.error is None and self.frames > 0
        if not exc[0]:
            self.check()

    def event(self, kind, **fields):
        row = {"event": kind, "time": wall_time(), "monotonic_s": monotonic(), **fields}
        try:
            print(json.dumps(row, allow_nan=False, ensure_ascii=False), file=self.events)
        except OSError as exc:
            self.error = exc
            raise RecordingError(f"推理事件写入失败：{exc}") from exc

    def check(self):
        if self.error:
            raise RecordingError(f"推理录像中断：{self.error}")

    def _record_video(self):
        try:
            with ExitStack() as stack:
                clips = {
                    view: stack.enter_context(av.open(
                        str(self.directory / f"{view}.mp4"), "w",
                        options={"movflags": "empty_moov+frag_keyframe+default_base_moof"},
                    ))
                    for view in VIEWS
                }
                timing = stack.enter_context((self.directory / "frames.jsonl").open("w", buffering=1))
                streams = {}
                for view, clip in clips.items():
                    stream = clip.add_stream("libx264", rate=15, options={"preset": "ultrafast", "g": "15"})
                    stream.width, stream.height, stream.pix_fmt = 640, 480, "yuv420p"
                    streams[view] = stream
                next_check = 0.0
                try:
                    while not self.stop.is_set():
                        now = monotonic()
                        if now >= next_check:
                            check_space(self.directory, starting=False)
                            next_check = now + DISK_CHECK_S
                        images, stamp = self.cameras.snapshot()
                        for view, stream in streams.items():
                            frame = av.VideoFrame.from_ndarray(images[view], format="rgb24")
                            for packet in stream.encode(frame):
                                clips[view].mux(packet)
                        print(json.dumps({"frame": self.frames, "monotonic_s": stamp}), file=timing)
                        self.frames += 1
                        self.ready.set()
                finally:
                    for view, stream in streams.items():
                        for packet in stream.encode():
                            clips[view].mux(packet)
        except Exception as exc:
            self.error = exc
            self.ready.set()
