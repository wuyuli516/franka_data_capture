import json
import math
import time
from dataclasses import replace

import pytest

from franka_capture.bridge import EpisodeReturn
from franka_capture.initial_pose import HOLD_NS, InitialPose, InitialPoseGate
from franka_capture.telemetry import Cycle

EPOCH = "a" * 32
REQUEST = "b" * 32
TICK_NS = 50_000_000


def feedback(at, joints=0.0, opening=0.8, seq=0):
    return Cycle(EPOCH, seq, at, at, (joints,) * 7 + (opening,), (0.0,) * 8)


def test_start_pose_gate_uses_continuous_measured_joint_and_gripper_feedback(tmp_path):
    path = tmp_path / "initial_pose.json"
    gate = InitialPoseGate(path, tmp_path / "request.json")
    now = time.monotonic_ns()
    initial = feedback(now)
    gate.save(initial)
    assert InitialPose.load(path) == InitialPose((0.0,) * 7, initial.state[-1])
    gate.ingest(initial, False)
    assert not gate.status(initial, True)["ready"]
    moved = feedback(now + HOLD_NS, joints=math.radians(10.1), seq=1)
    gate.ingest(moved, True)
    assert not gate.status(moved, True)["ready"]
    back = feedback(
        now + HOLD_NS + TICK_NS, joints=math.radians(9), opening=0.8 - 0.034 / 0.09, seq=2
    )
    gate.ingest(back, True)
    after = replace(
        back, seq=8, observed_ns=back.observed_ns + HOLD_NS, command_ns=back.command_ns + HOLD_NS
    )
    gate.ingest(after, True)
    assert gate.status(after, True)["ready"]
    assert not gate.status(after, False)["ready"]
    gripper_changed = feedback(after.observed_ns + TICK_NS, opening=0.8 - 0.036 / 0.09, seq=9)
    gate.ingest(gripper_changed, True)
    assert not gate.status(gripper_changed, True)["ready"]

    gate.episode_finished(False, gripper_changed, now)
    assert not (tmp_path / "request.json").exists()
    gate.episode_finished(True, gripper_changed, time.monotonic_ns())
    request = json.loads((tmp_path / "request.json").read_text())
    assert request["epoch"] == EPOCH
    assert request["joints_rad"] == [0.0] * 7
    assert gate.status(gripper_changed, True)["return_phase"] == "pending"
    ack = replace(gripper_changed, return_status=(request["id"], "returning", ""))
    assert not gate.status(ack, True)["ready"]


def test_return_keeps_gripper_and_waits_for_leader(tmp_path):
    mailbox = tmp_path / "request.json"
    now = time.monotonic_ns()
    mailbox.write_text(
        json.dumps(
            {
                "id": REQUEST,
                "epoch": EPOCH,
                "expires_ns": now + 1_000_000_000,
                "joints_rad": [0.10] * 7,
            }
        )
    )
    track = EpisodeReturn(mailbox, EPOCH)
    previous = [0.0] * 7 + [0.85]
    measured = [0.0] * 7 + [0.60]
    leader = [-0.2] * 7 + [0.0]
    for _ in range(28):
        command = track.choose(leader, measured, previous, now_ns=now)
        assert command[-1] == 0.85
        assert max(abs(a - b) for a, b in zip(command[:7], previous[:7], strict=True)) <= 0.012501
        measured, previous = command[:7] + [0.60], command
        now += TICK_NS
    assert track.phase == "awaiting_leader"
    assert measured[:7] == pytest.approx([0.10] * 7)
    diagnosis = track.status[3]
    assert diagnosis["target_rad"] == pytest.approx([-0.30] * 7)
    assert diagnosis["follower_rad"] == pytest.approx([-0.30] * 7)
    assert diagnosis["opening"] == pytest.approx(0.85)
    for _ in range(3):
        command = track.choose([0.10] * 7 + [0.85], measured, previous, now_ns=now)
        now += TICK_NS
    assert command == pytest.approx([0.10] * 7 + [0.85])
    assert track.phase == "idle"


def test_return_rejects_distant_target_and_another_follow_epoch(tmp_path):
    mailbox = tmp_path / "request.json"
    now = time.monotonic_ns()
    request = {
        "id": REQUEST,
        "epoch": "c" * 32,
        "expires_ns": now + 1_000_000_000,
        "joints_rad": [1.0] * 7,
    }
    mailbox.write_text(json.dumps(request))
    track = EpisodeReturn(mailbox, EPOCH)
    command = [0.0] * 8
    assert track.choose(command, command, command, now_ns=now) == command
    assert track.status is None
    mailbox.write_text(json.dumps({**request, "epoch": EPOCH}))
    assert track.choose(command, command, command, now_ns=now + TICK_NS) == command
    assert track.status[0] == REQUEST and "J1" in track.status[2] and "45.8°" in track.status[2]


def test_return_progress_is_not_persisted_in_robot_rows():
    cycle = feedback(time.monotonic_ns())
    row = cycle.row()
    decoded = Cycle.decode(json.dumps({**row, "return_status": [REQUEST, "idle", ""]}).encode())
    assert decoded.return_status == (REQUEST, "idle", "")
    assert decoded.row() == row


def test_leader_alignment_reports_the_differences_that_gate_recording(tmp_path):
    path = tmp_path / "pose.json"
    path.write_text(json.dumps({"joints_rad": [0] * 7, "gripper_open_m": 0.072}))
    gate = InitialPoseGate(path, tmp_path / "request.json")
    now = time.monotonic_ns()
    cycle = feedback(now)
    gate.episode_finished(True, cycle, now)
    progress = [
        gate.request_id,
        "awaiting_leader",
        "",
        {
            "target_rad": [0.0, -0.12, 0.004, 0, 0, 0, 0],
            "follower_rad": [0.0, -0.10, 0.06, 0, 0, 0, 0],
            "opening": 0.2,
            "tolerance": 0.05,
        },
    ]
    row = cycle.row()
    measured = Cycle.decode(json.dumps({**row, "return_status": progress}).encode())
    assert measured.row() == row
    status = gate.status(measured, True)
    report = status["leader_alignment"]
    assert not status["ready"]
    assert [i + 1 for i, j in enumerate(report["joints"]) if not j["aligned"]] == [2, 3]
    assert report["joints"][1]["target_deg"] == pytest.approx(-6.87549)
    assert report["joints"][2]["follower_deg"] == pytest.approx(3.43775)
    assert report["gripper_error_pp"] == pytest.approx(20)
    assert not report["gripper_aligned"]
    assert gate.status(measured, False)["leader_alignment"] is None

    held = replace(measured, requested=(0.0,) * 7 + (0.65,))
    preview = gate.alignment_preview(held)
    assert preview["return_phase"] == "awaiting_leader"
    assert preview["leader_angles_deg"][1] == pytest.approx(math.degrees(-0.12))
    assert preview["follower_joints_deg"][2] == pytest.approx(math.degrees(0.06))
    assert preview["target_opening"] == pytest.approx(0.35)
    assert preview["leader_opening"] == pytest.approx(0.55)
    assert preview["follower_opening"] == pytest.approx(0.8)
    assert preview["gripper_limit_pp"] == 5

    returning = replace(held, return_status=(gate.request_id, "returning", ""))
    preview = gate.alignment_preview(returning)
    assert preview["follower_online"] and not preview["leader_online"]
    assert "leader_angles_deg" not in preview

    manual = replace(held, return_status=(gate.request_id, "idle", "too far"))
    preview = gate.alignment_preview(manual)
    assert preview["return_phase"] == "failed" and preview["leader_online"]
    assert preview["leader_angles_deg"] == [0.0] * 7
    assert preview["target_opening"] == pytest.approx(0.8)


def test_handoff_uses_recording_limits_but_ramps_larger_moves(tmp_path):
    pose = tmp_path / "pose.json"
    mailbox = tmp_path / "request.json"
    gate = InitialPoseGate(pose, mailbox)
    now = time.monotonic_ns()
    cycle = feedback(now)
    gate.save(cycle)
    old_values = {"handoff_joint_tolerance_deg": 5, "handoff_gripper_tolerance_pp": 12}
    (tmp_path / "handoff-tolerances.json").write_text(json.dumps(old_values))
    gate = InitialPoseGate(pose, mailbox)
    values = {"handoff_joint_tolerance_deg": 10, "handoff_gripper_tolerance_pp": 100 * 0.035 / 0.09}
    assert gate.set_handoff(values) == values
    with pytest.raises(ValueError, match="same tolerances"):
        gate.set_handoff(old_values)
    gate.episode_finished(True, cycle, now)
    assert json.loads(mailbox.read_text())["handoff"] == values

    track = EpisodeReturn(mailbox, EPOCH)
    command = [0.0] * 7 + [0.5]
    measured = command[:7] + [0.5]
    leader = [math.radians(8)] * 7 + [0.85]
    for _ in range(4):
        command = track.choose(leader, measured, command, now_ns=now)
        now += TICK_NS
    assert track.phase == "awaiting_leader"
    for too_far in (leader[:7] + [0.9], [math.radians(11)] * 7 + leader[7:]):
        for _ in range(4):
            command = track.choose(too_far, measured, command, now_ns=now)
            assert command == [0.0] * 7 + [0.5]
            now += TICK_NS
    assert track.status[3]["tolerance"] == pytest.approx(math.radians(10))
    assert track.status[3]["gripper_tolerance"] == pytest.approx(0.035 / 0.09)

    for _ in range(20):
        next_command = track.choose(leader, measured, command, now_ns=now)
        assert max(abs(b - a) for a, b in zip(command[:7], next_command[:7], strict=True)) <= (
            0.012500001
        )
        assert abs(next_command[7] - command[7]) <= 0.050000001
        command = next_command
        measured = command[:7] + [1 - command[7]]
        now += TICK_NS
        if track.phase == "idle":
            break
    assert track.phase == "idle"
    assert command == pytest.approx(leader)
