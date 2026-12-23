"""Verify the policy UI and rollout with files and a simulated actuator only."""

from contextlib import nullcontext
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import os
import socketserver
from pathlib import Path
import tempfile
from threading import Thread
import time
from types import SimpleNamespace
from unittest import TestCase, mock

import av
import numpy as np

from franka_capture.inference.policy_hardware import NodeMotion
from franka_capture.inference.policy_node_rpc import make_handler as make_motion_handler
from franka_capture.inference.policy_rollout import PolicyRun
from franka_capture.inference.policy_recording import RecordingError, check_space
from franka_capture.inference.policy_ui import make_handler
from franka_capture.inference.policy_runtime import _exclusive_controller
from franka_capture.inference.site_config import load_site_config
from franka_capture.robustness_inference import __main__ as robustness

TASK = {"id": 0, "episode": 0, "prompt": "Move the eggplant."}


def launch_confirmed(rollout, mode="run", execute=10, series_id=None, trial_name=""):
    recording = rollout.prepare_recording(mode, TASK, execute, series_id, trial_name)
    rollout.launch(mode, TASK, execute, series_id, recording["recording_id"])
    return recording


class FakeMotion:
    jaw_max = 0.080

    def __init__(self):
        self.current = np.r_[np.zeros(7), 0.08]
        self.commands = []
        self.positions_held = []

    def state(self):
        return self.current.copy()

    def command(self, target):
        self.current = target.copy()
        self.commands.append(target.copy())

    def hold_position(self):
        self.positions_held.append(self.state())


class LaggingMotion(FakeMotion):
    def __init__(self, errors_deg):
        super().__init__()
        self.errors_deg = iter(errors_deg)
        self.error_deg = 0.0

    def state(self):
        state = super().state()
        if len(self.commands) == 1:
            self.error_deg = next(self.errors_deg, self.error_deg)
            state[0] -= np.deg2rad(self.error_deg)
        return state

class FakeCameras:
    def snapshot(self):
        time.sleep(0.01)
        return {view: np.zeros((480, 640, 3), np.uint8) for view in ("fixed", "wrist")}, time.monotonic()


class PolicyUITest(TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)
        self.pose = self.directory / "pose.json"
        self.pose.write_text(json.dumps({"joints_rad": [0] * 7, "gripper_open_m": 0.08}))
        self.motion = FakeMotion()

    def runner(self, motion_factory):
        return PolicyRun(
            FakeCameras(), lambda: (self.motion.state(), self.motion.jaw_max),
            motion_factory, 17055, "test", self.pose, self.directory / "trials",
            {"0": [[-0.9] * 7, [0.9] * 7]},
        )

    def test_read_only_server_has_no_motion_path(self):
        rollout = self.runner(None)
        handler = make_handler([TASK], {(0, "fixed"): b"PNG"}, FakeCameras(), rollout, 8079)
        with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
            thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02})
            thread.start()
            conn = HTTPConnection("127.0.0.1", server.server_port)
            try:
                conn.request("GET", "/")
                reply = conn.getresponse()
                page = reply.read().decode()
                for label in ("提前终止并回位", "任务成功完成", "任务失败", "当前任务进度", "自定义英文名称"):
                    self.assertIn(label, page)
                self.assertIn('<button id="confirm-recording" type="button"', page)
                conn.request("GET", "/api/tasks")
                self.assertEqual(json.loads(conn.getresponse().read())["default_execute"], 10)
                conn.request("POST", "/api/series", '{"task":0,"goal":3}', {"Content-Type": "application/json"})
                reply = conn.getresponse()
                self.assertEqual(reply.status, 200)
                reply.read()
                conn.request("GET", "/api/series/0")
                self.assertEqual(json.loads(conn.getresponse().read())["series"]["goal"], 3)
                for action in ("home", "start"):
                    conn.request("POST", f"/api/{action}", '{"task":0,"confirmed":true}',
                                 {"Content-Type":"application/json"})
                    response = conn.getresponse()
                    self.assertEqual(response.status, 409)
                    self.assertIn("只读", json.loads(response.read())["error"])
            finally:
                conn.close()
                server.shutdown()
                thread.join()
        self.assertFalse(self.motion.commands)

    @mock.patch("franka_capture.inference.policy_rollout.predict", return_value={"actions": [[0.0] * 8] * 25})
    def test_prediction_status_is_serializable(self, _predict):
        rollout = self.runner(None)
        rollout.once(TASK)
        self.assertTrue(json.loads(json.dumps(rollout.state()))["at_initial"])

    def test_robustness_entry_uses_its_own_port_and_output(self):
        with mock.patch.object(robustness.os, "chdir"), mock.patch.object(robustness, "run_policy_ui") as start:
            robustness.main([])
            args = start.call_args.args[0]
            self.assertEqual(start.call_args.kwargs["title"], "真机推理——鲁棒性评测")
            self.assertEqual(args[args.index("--port") + 1], "8083")
            self.assertEqual(args[args.index("--output") + 1], ".run/policy-ui/robustness_trials")
            self.assertNotIn("--fixed-serial", args)
            self.assertNotIn("--wrist-serial", args)
            self.assertNotIn("--robot-ip", args)
            self.assertNotIn("--initial-pose", args)
            self.assertNotIn("--enable-motion", args)
            robustness.main(["--enable-motion"])
            args = start.call_args.args[0]
            self.assertIn("--enable-motion", args)
            self.assertEqual(args[args.index("--runtime-dir") + 1], ".run/policy-ui/robustness_control")

    def test_local_site_config_loads_hardware_values_and_rejects_bad_input(self):
        path = self.directory / "site.json"
        values = {"fixed_serial": "camera-fixed", "wrist_serial": "camera-wrist", "robot_ip": "192.0.2.2"}
        path.write_text(json.dumps(values))
        self.assertEqual(load_site_config(path), values)
        path.write_text('{"fixed_serial": 123}')
        with self.assertRaisesRegex(ValueError, "nonempty text"):
            load_site_config(path)

    def test_standard_and_robustness_controllers_can_only_hold_one_lease(self):
        lock = self.directory / "fr3-control.lock"
        with _exclusive_controller(lock):
            with self.assertRaisesRegex(SystemExit, "已有推理窗口占用真机控制"):
                with _exclusive_controller(lock):
                    self.fail("a second console acquired the robot lease")
        with _exclusive_controller(lock):
            self.assertTrue(lock.is_file())

    def test_home_confirmation_starts_runtime_once_then_allows_rollout(self):
        motion = self.motion
        motion.current[5:7] = original_angles = np.deg2rad([46.8, 63.1])

        class FakeRuntime:
            starts = 0

            def close(self):
                pass

            def is_ready(self):
                return self.starts == 1

            def prepare(self, cancelled, check_operator):
                assert not cancelled.is_set()
                check_operator()
                self.starts += 1

        runtime = FakeRuntime()
        rollout = self.runner(lambda: nullcontext(motion))
        rollout.runtime = runtime
        rollout.limits["0"] = [[-1.5] * 7, [1.5] * 7]
        now = 100.0

        def advance_clock(seconds):
            nonlocal now
            now += seconds
            rollout.state(operator_poll=True)

        handler = make_handler([TASK], {}, FakeCameras(), rollout, 8079)
        with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
            worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02})
            worker.start()
            client = HTTPConnection("127.0.0.1", server.server_port)

            def post(action, body):
                client.request("POST", f"/api/{action}", json.dumps(body),
                               {"Content-Type": "application/json"})
                reply = client.getresponse()
                return reply.status, json.loads(reply.read())

            try:
                self.assertEqual(post("start", {"task": 0, "confirmed": True})[0], 409)
                self.assertEqual(post("home", {"task": 0})[0], 400)
                self.assertEqual(runtime.starts, 0)
                self.assertFalse(motion.commands)
                with mock.patch("franka_capture.inference.policy_rollout.monotonic", side_effect=lambda: now):
                    with mock.patch.object(rollout.stop, "wait", side_effect=advance_clock):
                        self.assertEqual(post("home", {"task": 0, "confirmed": True})[0], 200)
                        rollout.worker.join(3)
                self.assertEqual(runtime.starts, 1)
                self.assertTrue(rollout.state()["at_initial"])
                np.testing.assert_allclose(motion.current[:7], 0)
                angles = np.vstack([original_angles, np.asarray(motion.commands)[:, 5:7]])
                self.assertLessEqual(np.max(np.abs(np.diff(angles, axis=0))), 0.0125 + 1e-9)
                self.assertEqual(post("start", {"task": 0, "confirmed": True})[0], 409)
                self.assertEqual(post("recording", {"task": 0, "trial_name": "茄子靠左"})[0], 400)
                code, recording = post("recording", {"task": 0, "trial_name": "eggplant-left"})
                self.assertEqual(code, 200)
                self.assertTrue(Path(recording["path"]).is_relative_to(rollout.output))
                self.assertEqual(post("start", {
                    "task": 0, "confirmed": True, "recording_id": recording["recording_id"],
                })[0], 409)
                self.assertFalse(Path(recording["path"]).exists())
                self.assertEqual(Path(recording["path"]).name, "task-0__move-the-eggplant__trial-001__eggplant-left")
            finally:
                client.close()
                server.shutdown()
                worker.join()

    def test_home_still_rejects_a_pose_outside_the_task_box(self):
        self.motion.current[6] = 0.95
        rollout = self.runner(lambda: nullcontext(self.motion))
        rollout.launch("home", TASK)
        rollout.worker.join(2)
        self.assertIn("超出本任务示范范围", rollout.state()["message"])
        self.assertFalse(self.motion.commands)

    def test_home_allows_late_feedback_but_stops_after_twenty_seconds(self):
        for ready_after in (12.0, None):
            with self.subTest(ready_after=ready_after):
                self.motion = motion = FakeMotion()
                motion.current[7] = 0.0
                rollout = self.runner(lambda: nullcontext(motion))
                ticks = 0
                send = motion.command

                def clock():
                    return 100.0 + ticks * 0.05

                def advance(_):
                    nonlocal ticks
                    ticks += 1
                    rollout.state(operator_poll=True)

                def command(target):
                    measured = target.copy()
                    if ready_after is None or clock() < 100.0 + ready_after:
                        measured[7] = 0.0
                    send(measured)

                with (
                    mock.patch("franka_capture.inference.policy_rollout.monotonic", side_effect=clock),
                    mock.patch.object(rollout.stop, "wait", side_effect=advance),
                    mock.patch.object(motion, "command", side_effect=command),
                ):
                    rollout.launch("home", TASK)
                    rollout.worker.join(3)
                self.assertFalse(rollout.worker.is_alive())
                if ready_after is not None:
                    self.assertTrue(rollout.state()["at_initial"])
                    self.assertGreater(clock() - 100.0, 8)
                    self.assertLess(clock() - 100.0, 20)
                else:
                    self.assertEqual(clock() - 100.0, 20)
                    self.assertIn("回起始位超时（20 秒）", rollout.state()["message"])

    def test_motion_socket_accepts_metre_targets_after_readiness(self):
        lease = self.directory / "runtime.pid"
        lease.write_text(str(os.getpid()))

        class Robot:
            max_width = 0.08
            held = False

            def state(inner):
                return self.motion.state().tolist()

            def command(inner, target):
                self.motion.command(np.asarray(target))

            def hold_position(inner):
                inner.held = True

        robot = Robot()
        with socketserver.UnixStreamServer(str(lease.with_suffix(".sock")), make_motion_handler(robot)) as server:
            worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02})
            worker.start()
            try:
                with NodeMotion(lease, os.getpid()) as motion:
                    self.assertEqual(motion.jaw_max, 0.08)
                    self.assertFalse(self.motion.commands)
                    motion.command(np.r_[np.zeros(7), 0.035])
                    self.assertAlmostEqual(self.motion.commands[-1][-1], 0.035)
                    motion.hold_position()
                    self.assertTrue(robot.held)
                    self.assertEqual(len(self.motion.commands), 1)
            finally:
                server.shutdown()
                worker.join()

    def test_jaw_feedback_allows_small_zero_offset_and_reports_larger_violations(self):
        motion = NodeMotion(self.directory / "runtime.pid", os.getpid())
        with mock.patch.object(motion, "_rpc") as rpc:
            rpc.return_value = {"state": [0.0] * 7 + [-0.00005], "jaw_max": 0.08}
            with self.assertLogs("franka_capture.inference.policy_hardware", level="WARNING") as logs:
                self.assertEqual(motion.state()[7], 0)
            self.assertIn("-0.050 mm", logs.output[0])
            self.assertEqual(motion.jaw_max, 0.08)
            for width, text in [(-0.0002, "-0.200 mm"), (0.086, "+86.000 mm")]:
                with self.subTest(width=width):
                    rpc.return_value["state"][7] = width
                    with self.assertRaises(RuntimeError) as failure:
                        motion.state()
                    self.assertIn(text, str(failure.exception))
                    self.assertIn("85.000 mm", str(failure.exception))
            with self.assertRaisesRegex(RuntimeError, "夹爪命令"):
                motion.command(np.r_[np.zeros(7), -0.00005])

    def test_requires_initial_pose(self):
        self.motion.current[0] = 0.2
        rollout = self.runner(lambda: nullcontext(self.motion))
        launch_confirmed(rollout, execute=5)
        rollout.worker.join(2)
        self.assertIn("Initial Pose", rollout.state()["message"])
        self.assertFalse(self.motion.commands)

    def test_operator_heartbeat_tolerates_brief_gaps_and_stops_after_five_seconds(self):
        rollout = self.runner(None)
        with mock.patch("franka_capture.inference.policy_rollout.monotonic") as clock:
            clock.return_value = 100.0
            rollout.state(operator_poll=True)
            clock.return_value = 104.9
            rollout.check_operator()
            self.assertFalse(rollout.stop.is_set())
            rollout.state(operator_poll=True)
            clock.return_value = 109.8
            rollout.check_operator()
            clock.return_value = 110.0
            with self.assertRaisesRegex(RuntimeError, "5.10 秒未收到网页心跳"):
                rollout.check_operator()
        self.assertTrue(rollout.stop.is_set())
        self.assertTrue(rollout.hold.is_set())

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_heartbeat_timeout_stops_rollout_and_holds_current_joints(self, predictor):
        rollout = self.runner(lambda: nullcontext(self.motion))

        def reply(*args):
            if predictor.call_count == 2:
                rollout.last_operator_poll = time.monotonic() - 5.1
            return {"request_id": str(predictor.call_count), "source_s": time.monotonic(),
                    "actions": [[0.14] * 7 + [0.035]] * 25}

        predictor.side_effect = reply
        recording = launch_confirmed(rollout, execute=1)
        rollout.worker.join(3)
        self.assertFalse(rollout.worker.is_alive())
        self.assertEqual(len(self.motion.commands), 1)
        self.assertEqual(len(self.motion.positions_held), 1)
        summary = json.loads((Path(recording["path"]) / "run.json").read_text())
        self.assertIn("推理页连接超时", summary["detail"])
        self.assertFalse(summary["returned"])

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_stops_before_late_chunk_and_records_return_and_two_videos(self, predictor):
        rollout = self.runner(lambda: nullcontext(self.motion))

        def reply(*args):
            if predictor.call_count == 2:
                rollout.cancel(return_home=True)
            return {"request_id": str(predictor.call_count), "source_s": time.monotonic(),
                    "actions": [[0.14] * 7 + [0.093]] * 25}

        predictor.side_effect = reply
        launch_confirmed(rollout)
        rollout.worker.join(5)
        self.assertFalse(rollout.worker.is_alive())
        run = next(rollout.output.iterdir())
        events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()]
        commands = [row for row in events if row["event"] == "command"]
        self.assertEqual([row["step"] for row in commands], list(range(1, 11)))
        self.assertTrue(all(row["sent"][7] == 0.080 and row["jaw_clipped"] for row in commands))
        self.assertTrue(any(row["event"] == "return_command" for row in events))
        self.assertTrue(json.loads((run / "run.json").read_text())["returned"])
        for view in ("fixed", "wrist"):
            with av.open(str(run / f"{view}.mp4")) as file:
                frame = next(file.decode(video=0))
                self.assertEqual((frame.width, frame.height), (640, 480))
        rollout.mark(run.name, "提前终止", "simulated")
        self.assertEqual(json.loads((run / "result.json").read_text())["notes"], "simulated")

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_tracking_pause_discards_old_chunk_then_predicts_from_fresh_state(self, predictor):
        motion = LaggingMotion([6.0, 4.5, 3.0, 3.0, 3.0, 0.0])
        rollout = self.runner(lambda: nullcontext(motion))
        observed = []

        def reply(cameras, state, *args):
            cameras.snapshot()
            observed.append(state.copy())
            if predictor.call_count == 2:
                self.assertEqual(len(motion.commands), 1)
                self.assertIsNone(rollout.state()["prediction"])
            if predictor.call_count == 3:
                rollout.cancel(return_home=False)
            jaw = 0.035 if predictor.call_count == 1 else 0.045
            return {"request_id": str(predictor.call_count), "source_s": time.monotonic(),
                    "actions": [[0.14] * 7 + [jaw]] * 25}

        predictor.side_effect = reply
        launch_confirmed(rollout, execute=2)
        rollout.worker.join(4)
        self.assertFalse(rollout.worker.is_alive())
        run = next(rollout.output.iterdir())
        events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()]
        self.assertEqual([row["event"] for row in events], [
            "start", "prediction", "command", "tracking_pause", "tracking_recovered",
            "prediction", "command", "command", "prediction", "end",
        ])
        self.assertEqual(events[3]["request_id"], "1")
        self.assertEqual(events[6]["request_id"], "2")
        self.assertEqual([action[7] for action in motion.commands], [0.035, 0.045, 0.045])
        np.testing.assert_array_equal(observed[1], motion.commands[0])
        self.assertEqual(len(motion.positions_held), 1)

    @mock.patch("franka_capture.inference.policy_rollout.TRACKING_TIMEOUT_S", 0.18)
    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_tracking_timeout_holds_measured_position_without_automatic_return(self, predictor):
        motion = LaggingMotion([6.0])
        predictor.side_effect = lambda *args: {
            "request_id": "1", "source_s": time.monotonic(), "actions": [[0.14] * 7 + [0.035]] * 25,
        }
        rollout = self.runner(lambda: nullcontext(motion))
        launch_confirmed(rollout, execute=1)
        rollout.worker.join(4)
        self.assertFalse(rollout.worker.is_alive())
        self.assertIn("关节未追上目标", rollout.state()["message"])
        self.assertFalse(rollout.state()["at_initial"])
        self.assertEqual(len(motion.commands), 1)
        self.assertEqual(len(motion.positions_held), 1)
        self.assertAlmostEqual(motion.positions_held[0][0], motion.commands[0][0] - np.deg2rad(6))
        self.assertEqual(predictor.call_count, 1)
        run = next(rollout.output.iterdir())
        result = json.loads((run / "run.json").read_text())
        self.assertEqual(result["end_reason"], "error")
        self.assertFalse(result["returned"])
        self.assertIn('"tracking_timeout"', (run / "events.jsonl").read_text())

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_operator_can_stop_and_hold_during_tracking_pause(self, predictor):
        motion = LaggingMotion([6.0, 0.0])
        rollout = self.runner(lambda: nullcontext(motion))
        read_state = motion.state

        def feedback():
            if rollout.state()["phase"] == "tracking_wait":
                rollout.cancel(return_home=False)
            return read_state()

        motion.state = feedback
        predictor.side_effect = lambda *args: {
            "request_id": "1", "source_s": time.monotonic(), "actions": [[0.14] * 7 + [0.035]] * 25,
        }
        launch_confirmed(rollout, execute=2)
        rollout.worker.join(4)
        self.assertFalse(rollout.worker.is_alive())
        self.assertEqual(predictor.call_count, 1)
        self.assertEqual(len(motion.commands), 1)
        self.assertEqual(len(motion.positions_held), 1)
        run = next(rollout.output.iterdir())
        result = json.loads((run / "run.json").read_text())
        self.assertEqual(result["end_reason"], "operator_stop")
        self.assertFalse(result["returned"])

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_scoring_stops_each_trial_and_persists_progress_by_task(self, predictor):
        rollout = self.runner(lambda: nullcontext(self.motion))
        rollout.configure_series(0, 2, False)
        rollout.configure_series(1, 7, False)
        series_id = rollout.series.status(0)["id"]
        label = "成功"

        def reply(*args):
            run_id = rollout.state()["run_id"]
            rollout.mark(run_id, label, "simulated outcome")
            return {"request_id": run_id, "source_s": time.monotonic(), "actions": [[0.14] * 7 + [0.035]] * 25}

        predictor.side_effect = reply
        first_recording = launch_confirmed(rollout, series_id=series_id, trial_name="Eggplant Left")
        rollout.worker.join(3)
        self.assertFalse(rollout.worker.is_alive())
        first = rollout.state()["run_id"]
        self.assertEqual(Path(first_recording["path"]), rollout.output / first)
        self.assertEqual(first, "task-0__move-the-eggplant__trial-001__eggplant-left")
        self.assertEqual(rollout.series.status(0)["completed"], 1)
        self.assertFalse(self.motion.commands)
        self.assertEqual(len(self.motion.positions_held), 1)

        label = "失败"
        self.motion.current[0] = 0.13
        self.motion.current[7] = 0.035
        launch_confirmed(rollout, mode="next", series_id=series_id)
        rollout.worker.join(4)
        self.assertFalse(rollout.worker.is_alive())
        second = rollout.state()["run_id"]
        self.assertEqual(second, "task-0__move-the-eggplant__trial-002")
        self.assertTrue(self.motion.commands)
        self.assertAlmostEqual(self.motion.current[0], 0)
        recreated = self.runner(lambda: nullcontext(self.motion))
        status = recreated.series.status(0)
        self.assertEqual((status["completed"], status["successes"], status["failures"]), (2, 1, 1))
        self.assertEqual(recreated.series.status(1)["completed"], 0)
        rollout.mark(first, "成功", "duplicate submission")
        self.assertEqual(rollout.series.status(0)["completed"], 2)
        for run_id, result in [(first, "成功"), (second, "失败")]:
            directory = rollout.output / run_id
            summary = json.loads((directory / "run.json").read_text())
            labels = json.loads((directory / "result.json").read_text())
            self.assertEqual(summary["series_id"], series_id)
            self.assertEqual(summary["end_reason"], "operator_result")
            self.assertEqual(labels["label"], result)
        first_summary = json.loads((rollout.output / first / "run.json").read_text())
        self.assertEqual(first_summary["trial_name"], "Eggplant Left")
        self.assertEqual(first_summary["trial_number"], 1)
        with self.assertRaisesRegex(RuntimeError, "本组试验已完成"):
            launch_confirmed(rollout, mode="next", series_id=series_id)
        rollout.configure_series(0, 1, True)
        self.assertEqual(rollout.series.status(0)["completed"], 0)
        next_recording = recreated.prepare_recording("run", TASK, 10, None)
        self.assertEqual(next_recording["run_id"], "task-0__move-the-eggplant__trial-003")
        other_task = {**TASK, "id": 1}
        other_recording = recreated.prepare_recording("run", other_task, 10, None)
        self.assertEqual(other_recording["run_id"], "task-1__move-the-eggplant__trial-001")

    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_unscored_trial_can_be_skipped_before_starting_next(self, predictor):
        rollout = self.runner(lambda: nullcontext(self.motion))
        rollout.configure_series(0, 1, False)

        def reply(*args):
            rollout.cancel(return_home=False)
            return {"request_id": "1", "source_s": time.monotonic(), "actions": [[0.14] * 7 + [0.035]] * 25}

        predictor.side_effect = reply
        first = launch_confirmed(rollout, trial_name="left")
        rollout.worker.join(3)
        run_id = rollout.state()["run_id"]
        self.assertEqual(rollout.series.status(0)["pending_run"], run_id)
        with self.assertRaisesRegex(RuntimeError, "请先标记上一条记录"):
            launch_confirmed(rollout)
        rollout.mark(run_id, "提前终止", "")
        self.assertEqual(rollout.series.status(0)["completed"], 0)
        self.assertIsNone(rollout.series.status(0)["pending_run"])
        self.assertTrue(Path(first["path"]).is_dir())

        restarted = self.runner(lambda: nullcontext(self.motion))
        rollout = restarted
        retry = launch_confirmed(restarted, trial_name="right")
        restarted.worker.join(3)
        self.assertFalse(restarted.worker.is_alive())
        self.assertEqual(first["trial_number"], retry["trial_number"])
        self.assertEqual(retry["run_id"], "task-0__move-the-eggplant__trial-001-attempt-02__right")
        record = json.loads((Path(retry["path"]) / "run.json").read_text())
        self.assertEqual(record["trial_attempt"], 2)
        restarted.mark(retry["run_id"], "失败", "")
        self.assertEqual(restarted.series.status(0)["completed"], 1)
        restarted.configure_series(0, 1, True)
        following = restarted.prepare_recording("run", TASK, 10, None)
        self.assertEqual(following["run_id"], "task-0__move-the-eggplant__trial-002")

    def test_recording_confirmation_is_bound_to_settings_and_checks_disk_again(self):
        rollout = self.runner(lambda: nullcontext(self.motion))
        with self.assertRaisesRegex(RuntimeError, "确认"):
            rollout.launch("run", TASK)
        recording = rollout.prepare_recording("run", TASK, 10, None)
        with self.assertRaisesRegex(RuntimeError, "确认"):
            rollout.launch("run", TASK, 9, recording_id=recording["recording_id"])
        with mock.patch("franka_capture.inference.policy_rollout.check_recording_directory",
                        side_effect=RecordingError("容量不足")):
            with self.assertRaisesRegex(RecordingError, "容量不足"):
                rollout.launch("run", TASK, 10, recording_id=recording["recording_id"])
        self.assertFalse(Path(recording["path"]).exists())
        self.assertFalse(self.motion.commands)

    def test_names_cannot_escape_the_recording_directory_or_reuse_an_old_confirmation(self):
        rollout = self.runner(lambda: nullcontext(self.motion))
        first = rollout.prepare_recording("run", TASK, 10, None, "  Left_A  ")
        self.assertEqual(Path(first["path"]).parent, rollout.output)
        self.assertEqual(first["run_id"], "task-0__move-the-eggplant__trial-001__left-a")
        second = rollout.prepare_recording("run", TASK, 10, None, "  Left_A  ")
        self.assertEqual(first["path"], second["path"])
        with self.assertRaisesRegex(RuntimeError, "确认"):
            rollout.launch("run", TASK, recording_id=first["recording_id"])
        with self.assertRaisesRegex(ValueError, "英文字母"):
            rollout.prepare_recording("run", TASK, 10, None, "../")
        chinese_prompt = {**TASK, "prompt": "拿起茄子"}
        recording = rollout.prepare_recording("run", chinese_prompt, 10, None, "left")
        self.assertEqual(recording["run_id"], "task-0__prompt__trial-001__left")
        with self.assertRaisesRegex(ValueError, "无效"):
            rollout.mark("../invalid", "失败", "")

    @mock.patch("franka_capture.inference.policy_recording.os.statvfs")
    def test_disk_thresholds_reject_low_storage_for_the_destination(self, statvfs):
        statvfs.return_value = SimpleNamespace(f_bavail=500 * 1024, f_frsize=1024, f_files=100, f_favail=100)
        with self.assertRaisesRegex(RecordingError, "磁盘空间不足"):
            check_space(self.directory, starting=True)
        self.assertEqual(check_space(self.directory, starting=False), 500 * 1024**2)
        statvfs.return_value.f_bavail = 100 * 1024
        with self.assertRaisesRegex(RecordingError, "磁盘空间不足"):
            check_space(self.directory, starting=False)

    @mock.patch("franka_capture.inference.policy_recording.DISK_CHECK_S", 0)
    @mock.patch("franka_capture.inference.policy_recording.check_space")
    @mock.patch("franka_capture.inference.policy_rollout.predict")
    def test_low_space_during_recording_stops_and_preserves_an_incomplete_trial(self, predictor, disk_check):
        rollout = self.runner(lambda: nullcontext(self.motion))
        rollout.configure_series(0, 1, False)

        def space(*args, starting):
            if not starting and self.motion.commands:
                raise RecordingError("磁盘空间不足")
            return 20 * 1024**3

        disk_check.side_effect = space
        predictor.side_effect = lambda *args: {
            "request_id": "1", "source_s": time.monotonic(), "actions": [[0.14] * 7 + [0.035]] * 25,
        }
        recording = launch_confirmed(rollout)
        rollout.worker.join(3)
        self.assertFalse(rollout.worker.is_alive())
        run = Path(recording["path"])
        summary = json.loads((run / "run.json").read_text())
        self.assertEqual(summary["end_reason"], "error")
        self.assertIn("磁盘空间不足", summary["detail"])
        self.assertFalse(summary["recording_complete"])
        self.assertFalse(summary["returned"])
        self.assertEqual(len(self.motion.positions_held), 1)
        self.assertFalse(rollout.series.status(0)["pending_complete"])
        with self.assertRaisesRegex(RuntimeError, "录像未完整保存"):
            rollout.mark(run.name, "失败", "")
        rollout.mark(run.name, "提前终止", "")
        self.assertEqual(rollout.series.status(0)["completed"], 0)
