"""One-shot predictions and the guarded synchronous FR3 rollout loop."""

from __future__ import annotations

from contextlib import contextmanager
from http.client import HTTPConnection
from pathlib import Path
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4

import numpy as np

from franka_capture.bridge import (
    _ALIGN_JOINT_STEP,
    _ALIGN_PERIOD,
    _ALIGN_SETTLED,
    _ALIGN_SETTLED_SAMPLES,
    _paced_joint_target,
)
from franka_capture.initial_pose import InitialPose

from .client import get_image_metadata, request_chunk
from .images import prepare_observation
from .policy_hardware import wall_time
from .policy_recording import (
    START_FREE_BYTES, RecordingError, Trial, check_recording_directory, check_space,
)
from .policy_series import RESULTS, RUN_ID, SCORED, TrialSeries, next_trial_name, write_json

HORIZON = 25
FRAME_S = 1 / 15
JAW_HOME_TOLERANCE_M = 0.005
HOME_TIMEOUT_S = 20.0
DEFAULT_EXECUTE = 10
OPERATOR_HEARTBEAT_TIMEOUT_S = 5.0
TRACKING_PAUSE_DEG = 5.0
TRACKING_RESUME_DEG = 4.0
TRACKING_PAUSE_RAD = np.deg2rad(TRACKING_PAUSE_DEG)
TRACKING_RESUME_RAD = np.deg2rad(TRACKING_RESUME_DEG)
TRACKING_TIMEOUT_S = 1.0
TRACKING_SETTLED_SAMPLES = 3


class OperatorHeartbeatTimeout(RuntimeError):
    """The operator page has stopped sending status requests."""


def predict(cameras, state, jaw_max, prompt, port, model_id):
    images, stamp = cameras.snapshot()
    connection = HTTPConnection("127.0.0.1", port, timeout=2)
    try:
        metadata = get_image_metadata(connection)
        if metadata["action_horizon"] != HORIZON or metadata["image_shape"] != [224, 224, 3]:
            raise RuntimeError("Pro 6000 返回的模型配置不是 25 步、224×224")
        if metadata["fixed_camera_crop"] != [194, 2, 624, 346]:
            raise RuntimeError("推理服务的主相机裁剪与本轮训练配置不一致")
        observation = {
            "fixed_rgb": images["fixed"],
            "wrist_rgb": images["wrist"],
            "state": np.asarray(state, dtype=np.float32),
            "prompt": np.asarray(prompt),
        }
        started = monotonic()
        prepared = prepare_observation(observation, metadata)
        prep_ms = (monotonic() - started) * 1000
        result = request_chunk(connection, prepared, compressed=True, image_layout="prepared", horizon=HORIZON)
    finally:
        connection.close()
    return {
        **result, "time": wall_time(), "source_s": stamp, "state": state.tolist(),
        "jaw_max_m": jaw_max, "prompt": prompt, "metadata": metadata, "model": model_id,
        "end_to_end_ms": result["end_to_end_ms"] + prep_ms,
    }


def at_home(state, pose, jaw_max):
    return bool(
        np.max(np.abs(state[:7] - pose.joints_rad)) <= _ALIGN_SETTLED
        and abs(state[7] - min(pose.gripper_open_m, jaw_max)) <= JAW_HOME_TOLERANCE_M
    )


def tracking_error(target, state):
    return float(np.max(np.abs(target[:7] - state[:7])))


class PolicyRun:
    """Allow a single hardware operation and keep motion off unless explicitly configured."""

    def __init__(
        self, cameras, reader, motion_factory, server_port, model_id, pose_file, output, limits,
        runtime=None,
    ):
        self.cameras = cameras
        self.reader = reader
        self.motion_factory = motion_factory
        self.runtime = runtime
        self.server_port = server_port
        self.model_id = model_id
        self.pose_file = pose_file
        self.output = output.resolve()
        self.series = TrialSeries(self.output)
        self.limits = limits
        self.lock = Lock()
        self.operation = Lock()
        self.stop = Event()
        self.hold = Event()
        self.worker = None
        self.phase = "idle"
        self.message = ""
        self.preview = None
        self.run_id = None
        self.run_task = None
        self.active_result = None
        self.prepared_recording = None
        self.series_revision = 0
        self.at_initial = False
        self.last_operator_poll = monotonic()

    def state(self, *, operator_poll=False):
        with self.lock:
            if operator_poll:
                self.last_operator_poll = monotonic()
            return {
                "phase": self.phase, "message": self.message, "prediction": self.preview,
                "run_id": self.run_id, "at_initial": self.at_initial,
                "run_task": self.run_task, "result_pending": self.active_result is not None,
                "series_revision": self.series_revision,
                "motion_enabled": self.motion_factory is not None,
                "runtime_ready": self.runtime.is_ready() if self.runtime else False,
            }

    def change(self, phase, message="", **updates):
        with self.lock:
            self.phase, self.message = phase, message
            for key, value in updates.items():
                setattr(self, key, value)

    def show_prediction(self, prediction):
        with self.lock:
            self.preview = prediction

    def series_changed(self):
        with self.lock:
            self.series_revision += 1

    def configure_series(self, task_id, goal, new):
        with self.idle_operation():
            self.series.configure(task_id, goal, new)
            self.series_changed()

    def check_operator(self):
        with self.lock:
            elapsed = monotonic() - self.last_operator_poll
        if elapsed > OPERATOR_HEARTBEAT_TIMEOUT_S:
            self.hold.set()
            self.stop.set()
            raise OperatorHeartbeatTimeout(f"推理页连接超时（{elapsed:.2f} 秒未收到网页心跳），已停止发送目标")

    def saved_pose(self):
        if (pose := InitialPose.load(self.pose_file)) is None:
            raise RuntimeError("尚未保存数采 Initial Pose")
        return pose

    @contextmanager
    def idle_operation(self):
        if not self.operation.acquire(blocking=False):
            raise RuntimeError("已有操作进行中")
        try:
            yield
        finally:
            self.operation.release()

    def once(self, task):
        with self.idle_operation():
            self.change("predicting")
            try:
                self.cameras.snapshot()  # Warm up the cameras before reading the current pose.
                if self.motion_factory is None or (self.runtime and not self.runtime.is_ready()):
                    state, jaw_max = self.reader()
                else:
                    with self.motion_factory() as motion:
                        state, jaw_max = motion.state(), motion.jaw_max
                prediction = predict(
                    self.cameras, state, jaw_max, task["prompt"], self.server_port, self.model_id,
                )
                self.show_prediction(prediction)
                self.change("idle", "只读预测已完成", at_initial=at_home(state, self.saved_pose(), jaw_max))
            except Exception as exc:
                self.change("idle", str(exc), at_initial=False)
                raise

    @staticmethod
    def _validate_execute(execute):
        if type(execute) is not int or not 1 <= execute <= HORIZON:
            raise ValueError("每块执行步数须在 1–25")

    def prepare_recording(self, mode, task, execute, series_id, trial_name=""):
        self._validate_execute(execute)
        with self.idle_operation():
            self.prepared_recording = None
            plan = self.series.for_run(task["id"], series_id)
            free = check_recording_directory(self.output)
            run_id, number, attempt, name = next_trial_name(self.output, task, trial_name)
            recording = {
                "recording_id": uuid4().hex, "run_id": run_id, "path": str(self.output / run_id),
                "trial_number": number, "trial_attempt": attempt, "trial_name": name,
                "free_bytes": free, "minimum_bytes": START_FREE_BYTES,
            }
            self.prepared_recording = ((task["id"], plan, execute, mode), recording)
            return recording

    def launch(self, mode, task, execute=DEFAULT_EXECUTE, series_id=None, recording_id=None):
        if self.motion_factory is None:
            raise RuntimeError("当前进程是只读模式")
        self._validate_execute(execute)
        if not self.operation.acquire(blocking=False):
            raise RuntimeError("已有操作进行中")
        directory = None
        try:
            plan = None
            recording = None
            if mode != "home":
                if self.runtime is not None and not self.runtime.is_ready():
                    raise RuntimeError("请先点「到 Initial Pose」")
                plan = self.series.for_run(task["id"], series_id)
                settings, prepared = self.prepared_recording or (None, None)
                if prepared is None or settings != (task["id"], plan, execute, mode) or prepared["recording_id"] != recording_id:
                    raise RuntimeError("请先检查并确认本轮录像保存位置")
                self.prepared_recording = None
                check_recording_directory(self.output)
                path = self.output / prepared["run_id"]
                path.mkdir(mode=0o700)
                directory = path
                recording = prepared
            self.stop.clear()
            self.hold.clear()
            self.state(operator_poll=True)
            self.change("preparing" if mode == "home" and self.runtime else
                        "homing" if mode == "home" else "starting", at_initial=False, active_result=None)
            self.worker = Thread(target=self._worker, args=(mode, task, execute, plan, recording), name="policy-operation")
            self.worker.start()
        except Exception:
            if directory is not None:
                directory.rmdir()
            self.operation.release()
            raise

    def cancel(self, return_home):
        with self.lock:
            if self.phase not in ("preparing", "starting", "running", "tracking_wait", "homing", "returning"):
                return
            if not return_home or self.phase not in ("running", "tracking_wait"):
                self.hold.set()
            self.stop.set()
            self.message = "正在停止发送模型动作"

    def close(self):
        self.cancel(False)
        if self.worker is not None:
            self.worker.join()
        if self.runtime is not None:
            self.runtime.close()

    def _within_box(self, joints, task):
        lo, hi = self.limits[str(task["id"])]
        if np.any(joints < lo) or np.any(joints > hi):
            raise RuntimeError("关节姿态超出本任务示范范围及允许余量")

    def _home(self, motion, pose, task, returning, trial=None, held_width=None):
        start = motion.state()
        goal = np.asarray(pose.joints_rad)
        self._within_box(start[:7], task)
        self._within_box(goal, task)
        command = start.copy()
        command[7] = np.clip(start[7], 0, motion.jaw_max)
        original_width = command[7] if held_width is None else held_width
        settled = 0
        deadline = monotonic() + HOME_TIMEOUT_S
        while monotonic() < deadline:
            self.check_operator()
            if self.hold.is_set() or (self.stop.is_set() and not returning):
                return False
            state = motion.state()
            self._within_box(state[:7], task)
            for axis in range(7):
                command[axis] = _paced_joint_target(command[axis], goal[axis], state[axis], axis + 1)
            near = np.max(np.abs(state[:7] - goal)) <= _ALIGN_SETTLED
            arrived = near and np.allclose(command[:7], goal)
            settled = settled + 1 if arrived else 0
            command[7] = (
                min(pose.gripper_open_m, motion.jaw_max)
                if settled >= _ALIGN_SETTLED_SAMPLES and not returning
                else original_width
            )
            if self.hold.is_set() or (self.stop.is_set() and not returning):
                return False
            if trial:
                trial.check()
            motion.command(command)
            if trial:
                trial.event("return_command", sent=command.tolist(), measured=state.tolist())
            if settled >= _ALIGN_SETTLED_SAMPLES and (returning or at_home(state, pose, motion.jaw_max)):
                return True
            if returning:
                self.hold.wait(_ALIGN_PERIOD)
            else:
                self.stop.wait(_ALIGN_PERIOD)
        raise RuntimeError(f"回起始位超时（{HOME_TIMEOUT_S:g} 秒），已停止发送目标")

    def _wait_for_tracking(self, motion, target, state, task, trial, request_id=None):
        error = tracking_error(target, state)
        self.change(
            "tracking_wait", f"关节最大偏差 {np.rad2deg(error):.2f}°，保持上一条目标", preview=None,
        )
        trial.event(
            "tracking_pause", max_error_deg=float(np.rad2deg(error)), request_id=request_id,
            target=target.tolist(), measured=state.tolist(),
        )
        deadline = monotonic() + TRACKING_TIMEOUT_S
        settled = 0
        while not self.stop.wait(max(0.0, min(FRAME_S, deadline - monotonic()))):
            self.check_operator()
            trial.check()
            state = motion.state()
            self._within_box(state[:7], task)
            error = tracking_error(target, state)
            if self.stop.is_set():
                break
            if monotonic() >= deadline:
                trial.event(
                    "tracking_timeout", max_error_deg=float(np.rad2deg(error)),
                    target=target.tolist(), measured=state.tolist(),
                )
                motion.hold_position()
                raise RuntimeError(
                    f"{TRACKING_TIMEOUT_S:g} 秒内关节未追上目标（最大偏差 {np.rad2deg(error):.2f}°），"
                    "已停止推理并保持实测关节位置"
                )
            settled = settled + 1 if error <= TRACKING_RESUME_RAD else 0
            if settled >= TRACKING_SETTLED_SAMPLES:
                trial.event("tracking_recovered", max_error_deg=float(np.rad2deg(error)))
                self.change("running", "关节已追上，正在重新读取画面和状态")
                return

    def _worker(self, mode, task, execute, plan, recording):
        directory = self.output / recording["run_id"] if recording else None
        try:
            pose = self.saved_pose()
            if mode == "home" and self.runtime:
                if not self.runtime.is_ready():
                    # Detect another camera owner before any hardware client begins initialization.
                    self.cameras.snapshot()
                    state, _ = self.reader()
                    self._within_box(state[:7], task)
                self.runtime.prepare(self.stop, self.check_operator)
                self.check_operator()
                if self.stop.is_set():
                    raise RuntimeError("已停止准备真机")
                self.change("homing", "控制链已就绪，正在到 Initial Pose")
            with self.motion_factory() as motion:
                if mode == "home":
                    reached = self._home(motion, pose, task, returning=False)
                    if not reached and self.runtime:
                        self.runtime.close()
                    self.change("idle", "已到达 Initial Pose" if reached else "已停止回位", at_initial=reached)
                else:
                    if mode == "next" and not at_home(motion.state(), pose, motion.jaw_max):
                        self.change("homing", "正在回到 Initial Pose，随后开始下一条")
                        if not self._home(motion, pose, task, returning=False):
                            self.change("idle", "已停止回位", at_initial=False)
                            return
                    if self.stop.is_set():
                        self.change("idle", "已取消开始推理", at_initial=False)
                        return
                    self._rollout(motion, pose, task, execute, plan, directory, recording)
        except Exception as exc:
            if mode == "home" and self.runtime:
                try:
                    self.runtime.close()
                except RuntimeError as cleanup:
                    exc = RuntimeError(f"{exc}；{cleanup}")
            self.change("idle", str(exc), at_initial=False)
        finally:
            try:
                if directory is not None and not any(directory.iterdir()):
                    directory.rmdir()
            finally:
                self.operation.release()

    def _rollout(self, motion, pose, task, execute, plan, directory, recording):
        state = motion.state()
        if not at_home(state, pose, motion.jaw_max):
            raise RuntimeError("请先到达数采保存的 Initial Pose")
        self._within_box(state[:7], task)
        run_id = directory.name
        summary = {
            "model": self.model_id, "task": task, "start_state": state.tolist(),
            "started_at": wall_time(), "trial_number": recording["trial_number"],
            "trial_attempt": recording["trial_attempt"], "trial_name": recording["trial_name"],
            "series_id": plan, "recording_path": str(directory), "recording_complete": False,
            "initial_pose": list(pose.joints_rad), "initial_gripper_m": pose.gripper_open_m,
            "execute_steps": execute, "predicted_steps": HORIZON,
            "rgb_size": [640, 480], "fixed_crop": [194, 2, 624, 346],
            "state_units": ["rad"] * 7 + ["m"], "gripper_max_m": motion.jaw_max,
            "tracking_pause_deg": TRACKING_PAUSE_DEG, "tracking_resume_deg": TRACKING_RESUME_DEG,
            "tracking_timeout_s": TRACKING_TIMEOUT_S, "tracking_settled_samples": TRACKING_SETTLED_SAMPLES,
        }
        reason = "error"
        detail = ""
        reached = False
        check_space(directory, starting=True)
        write_json(directory / "run.json", {**summary, "end_reason": "in_progress"})
        trial = Trial(directory, self.cameras, summary)
        try:
            with trial:
                self.change("running", "已开始真机推理和录像", run_id=run_id, run_task=task["id"], at_initial=False)
                target = state.copy()
                held_width = float(np.clip(state[7], 0, motion.jaw_max))
                while not self.stop.is_set():
                    self.check_operator()
                    trial.check()
                    state = motion.state()
                    self._within_box(state[:7], task)
                    if tracking_error(target, state) > TRACKING_PAUSE_RAD:
                        self._wait_for_tracking(motion, target, state, task, trial)
                        continue
                    prediction = predict(
                        self.cameras, state, motion.jaw_max, task["prompt"], self.server_port, self.model_id,
                    )
                    self.show_prediction(prediction)
                    trial.event("prediction", **prediction)
                    if self.stop.is_set():
                        break
                    if monotonic() - prediction["source_s"] > 1.0:
                        raise RuntimeError("预测所用观测已过期")
                    for index, action in enumerate(prediction["actions"][:execute]):
                        if self.stop.is_set():
                            break
                        self.check_operator()
                        trial.check()
                        state = motion.state()
                        self._within_box(state[:7], task)
                        if tracking_error(target, state) > TRACKING_PAUSE_RAD:
                            self._wait_for_tracking(motion, target, state, task, trial, prediction["request_id"])
                            break
                        target = self._command(motion, target, action, task)
                        if self.stop.is_set():
                            break
                        trial.check()
                        self.check_operator()
                        motion.command(target)
                        held_width = float(target[7])
                        trial.event(
                            "command", request_id=prediction["request_id"], step=index + 1,
                            sent=target.tolist(), measured=state.tolist(),
                            jaw_clipped=bool(target[7] != action[7]),
                        )
                        self.stop.wait(FRAME_S)
                reason = "operator_result" if self.active_result is not None else "operator_stop"
                if self.hold.is_set():
                    motion.hold_position()
                else:
                    self.change("returning", "模型动作已停止，正在检查并回起始位")
                    reached = self._home(
                        motion, pose, task, returning=True, trial=trial, held_width=held_width,
                    )
                trial.event("end", reason=reason, returned=reached)
                summary["video_frames"] = trial.frames
        except Exception as exc:
            reason, detail = "error", str(exc)
            if isinstance(exc, (RecordingError, OperatorHeartbeatTimeout)) or trial.error is not None:
                try:
                    motion.hold_position()
                except (RuntimeError, OSError) as hold_error:
                    detail = f"{detail}；保持当前位置请求失败：{hold_error}"
                    raise RuntimeError(detail) from exc
            raise
        finally:
            with self.lock:
                self.phase = "saving"
                self.message = "正在保存本轮录像和记录"
                result, self.active_result = self.active_result, None
            if directory.is_dir():
                summary.update(
                    end_reason=reason, detail=detail, returned=reached, finished_at=wall_time(),
                    recording_complete=trial.complete, video_frames=trial.frames,
                )
                try:
                    write_json(directory / "run.json", summary)
                    if result is not None and trial.complete:
                        self.series.record_result(run_id, result)
                except OSError as exc:
                    raise RecordingError(f"本轮记录未能完整保存：{exc}") from exc
                finally:
                    self.series_changed()
        message = "已保存结果与录像" if result is not None else ("已停止并回到起始位" if reached else "已停止")
        self.change("idle", message, at_initial=False)

    def _command(self, motion, previous, action, task):
        self._within_box(np.asarray(action[:7]), task)
        step = _ALIGN_JOINT_STEP * FRAME_S / _ALIGN_PERIOD
        joints = previous[:7] + np.clip(np.asarray(action[:7]) - previous[:7], -step, step)
        return np.r_[joints, np.clip(action[7], 0, motion.jaw_max)]

    def release_control(self):
        if self.runtime is None:
            raise RuntimeError("当前进程没有本地真机控制链")
        with self.idle_operation():
            self.runtime.close()
            self.cameras.close()
            self.change("idle", "已释放本地控制和相机", at_initial=False)

    def mark(self, run_id, label, notes):
        if (
            not isinstance(run_id, str) or not RUN_ID.fullmatch(run_id)
            or label not in RESULTS or not isinstance(notes, str) or len(notes) > 1000
        ):
            raise ValueError("无效的运行结果")
        result = {"label": label, "notes": notes, "time": wall_time()}
        with self.lock:
            if self.run_id == run_id and self.phase in ("running", "tracking_wait"):
                if self.stop.is_set() or label not in SCORED:
                    raise RuntimeError("请等待本轮停止后标记结果")
                self.active_result = result
                self.hold.set()
                self.stop.set()
                self.message = "已收到结果，正在停止并保存本轮"
                return
        with self.idle_operation():
            self.series.record_result(run_id, result)
            self.series_changed()
            self.change("idle", "已保存本轮结果")
