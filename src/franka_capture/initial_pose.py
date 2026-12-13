"""Reference pose and return-request admission for real-world demonstrations."""

from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from uuid import uuid4

from .episode import atomic_json
from .telemetry import MAX_OPEN_M, Cycle

JOINT_TOLERANCE_RAD = math.radians(10)
GRIPPER_TOLERANCE_M = 0.035
HOLD_NS = 300_000_000
REQUEST_NS = 1_500_000_000


@dataclass(frozen=True)
class HandoffSettings:
    handoff_joint_tolerance_deg: float = math.degrees(JOINT_TOLERANCE_RAD)
    handoff_gripper_tolerance_pp: float = 100 * GRIPPER_TOLERANCE_M / MAX_OPEN_M


@dataclass(frozen=True)
class InitialPose:
    joints_rad: tuple[float, ...]
    gripper_open_m: float

    def __post_init__(self) -> None:
        if len(self.joints_rad) != 7 or not all(
            type(q) in (int, float) and math.isfinite(q) for q in self.joints_rad
        ):
            raise ValueError("initial pose must contain seven finite joint angles")
        if (
            type(self.gripper_open_m) not in (int, float)
            or not 0 <= self.gripper_open_m <= MAX_OPEN_M
        ):
            raise ValueError("initial pose gripper opening must be in [0, 0.09] metres")

    @classmethod
    def load(cls, path: Path) -> InitialPose | None:
        try:
            data = json.loads(path.read_text())
        except FileNotFoundError:
            return None
        if not isinstance(data, dict) or not isinstance(data.get("joints_rad"), (list, tuple)):
            raise ValueError("invalid initial pose file")
        return cls(tuple(data["joints_rad"]), data.get("gripper_open_m"))

    def deltas(self, cycle: Cycle) -> tuple[tuple[float, ...], float]:
        state = cycle.state
        return (
            tuple(q - want for q, want in zip(state[:7], self.joints_rad, strict=True)),
            state[7] - self.gripper_open_m,
        )


class InitialPoseGate:
    """Track continuous feedback and schedule return only after a successful save."""

    def __init__(self, pose_file: Path | None, request_file: Path | None):
        self.pose_file = pose_file
        self.request_file = request_file
        self.pose = InitialPose.load(pose_file) if pose_file is not None else None
        self.near_since_ns: int | None = None
        self.editing = False
        self.request_id: str | None = None
        self.request_epoch: str | None = None
        self.request_until_ns = 0
        self.request_error = ""
        self.handoff = HandoffSettings()

    def set_handoff(self, values: dict) -> dict:
        """Accept matching legacy UI settings without overriding the shared limits."""
        if self.pose_file is None or self.request_file is None:
            raise ValueError("the automatic return workflow is not configured")
        shared = asdict(self.handoff)
        if set(values) != set(shared) or any(
            type(values[key]) not in (int, float)
            or not math.isclose(values[key], limit, rel_tol=0.0, abs_tol=0.005)
            for key, limit in shared.items()
        ):
            raise ValueError("handoff uses the same tolerances as recording")
        return shared

    def save(self, cycle: Cycle) -> None:
        if self.pose_file is None:
            raise ValueError("initial pose storage is not configured")
        state = cycle.state
        pose = InitialPose(state[:7], state[7])
        self.pose_file.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        atomic_json(self.pose_file, asdict(pose))
        self.pose = pose
        self.editing = False
        self.near_since_ns = None

    def ingest(self, cycle: Cycle, continuous: bool) -> None:
        if not continuous:
            self.near_since_ns = None
        if self.pose is None:
            return
        joints, gripper = self.pose.deltas(cycle)
        if max(map(abs, joints)) > JOINT_TOLERANCE_RAD or abs(gripper) > GRIPPER_TOLERANCE_M:
            self.near_since_ns = None
        elif self.near_since_ns is None:
            self.near_since_ns = cycle.observed_ns

    def episode_finished(self, return_requested: bool, cycle: Cycle | None, now_ns: int) -> None:
        self.near_since_ns = None
        if not return_requested or self.pose is None or self.request_file is None:
            return
        self.request_id = uuid4().hex
        self.request_epoch = cycle.epoch if cycle is not None else None
        self.request_until_ns = now_ns + REQUEST_NS
        self.request_error = ""
        if cycle is None:
            self.request_error = "robot feedback was stale when the save finished"
            return
        try:
            atomic_json(
                self.request_file,
                {
                    "epoch": cycle.epoch,
                    "id": self.request_id,
                    "expires_ns": self.request_until_ns,
                    "joints_rad": self.pose.joints_rad,
                    "handoff": asdict(self.handoff),
                },
            )
        except OSError as exc:
            self.request_error = str(exc)

    def _return_status(self, cycle: Cycle | None) -> tuple[str, str]:
        phase, error = "idle", ""
        if self.request_id and self.request_error:
            phase, error = "failed", self.request_error
        elif self.request_id and cycle is not None and cycle.epoch == self.request_epoch:
            returned = cycle.return_status
            if returned and returned[0] == self.request_id:
                phase, error = returned[1:]
                if error:
                    phase = "failed"
            elif time.monotonic_ns() <= self.request_until_ns:
                phase = "pending"
            else:
                phase, error = "failed", "the follower did not acknowledge the return"
        return phase, error

    def alignment_preview(self, cycle: Cycle) -> dict | None:
        """Show live telemetry against the start pose without issuing commands."""
        if self.pose is None or self.editing:
            return None
        phase, _ = self._return_status(cycle)
        target_joints = self.pose.joints_rad
        target_opening = self.pose.gripper_open_m / MAX_OPEN_M
        joint_limit = JOINT_TOLERANCE_RAD
        gripper_limit = GRIPPER_TOLERANCE_M / MAX_OPEN_M
        leader_joints = None
        leader_opening = None
        # The outgoing command holds the follower during the handoff. Reconstruct
        # the actual leader reading from its signed difference to that command.
        if phase == "awaiting_leader" and (alignment := cycle.leader_alignment) is not None:
            target_joints = cycle.requested[:7]
            target_opening = 1 - cycle.requested[-1]
            leader_joints = tuple(
                target + delta
                for target, delta in zip(target_joints, alignment.target_rad, strict=True)
            )
            leader_opening = target_opening + alignment.opening
            joint_limit, gripper_limit = alignment.tolerance, alignment.gripper_limit
        elif phase in ("idle", "failed"):
            leader_joints = cycle.requested[:7]
            leader_opening = 1 - cycle.requested[-1]

        preview = {
            "return_phase": phase,
            "target_angles_deg": [math.degrees(q) for q in target_joints],
            "target_opening": target_opening,
            "follower_online": True,
            "follower_angles_deg": [math.degrees(q) for q in cycle.feedback[:7]],
            "follower_opening": cycle.feedback[-1],
            "leader_online": leader_joints is not None,
            "joint_limit_deg": math.degrees(joint_limit),
            "gripper_limit_pp": gripper_limit * 100,
        }
        if leader_joints is not None and leader_opening is not None:
            preview.update(
                leader_angles_deg=[math.degrees(q) for q in leader_joints],
                leader_opening=min(1.0, max(0.0, leader_opening)),
                target_joints_deg=[
                    math.degrees(q - target)
                    for q, target in zip(leader_joints, target_joints, strict=True)
                ],
                target_gripper_pp=(leader_opening - target_opening) * 100,
            )
            if phase == "awaiting_leader" and cycle.leader_alignment is not None:
                preview["follower_joints_deg"] = [
                    math.degrees(q) for q in cycle.leader_alignment.follower_rad
                ]
        return preview

    def status(self, cycle: Cycle | None, fresh: bool) -> dict:
        pose = self.pose
        phase, error = self._return_status(cycle)
        joints, gripper = (
            pose.deltas(cycle) if pose is not None and cycle is not None and fresh else (None, None)
        )
        at_pose = bool(
            joints is not None
            and cycle is not None
            and self.near_since_ns is not None
            and cycle.observed_ns - self.near_since_ns >= HOLD_NS
        )
        current = cycle.state if self.editing and fresh and cycle is not None else None
        return {
            "available": self.pose_file is not None,
            "editing": self.editing,
            "current": (
                {
                    "joints_deg": [math.degrees(q) for q in current[:7]],
                    "gripper_mm": current[7] * 1000,
                }
                if current is not None
                else None
            ),
            "target": asdict(pose) if pose is not None else None,
            "joints_error_deg": [math.degrees(q) for q in joints] if joints is not None else None,
            "gripper_error_mm": gripper * 1000 if gripper is not None else None,
            "at_pose": at_pose,
            "return_phase": phase,
            "return_error": error,
            "leader_alignment": (
                cycle.leader_alignment.display()
                if phase == "awaiting_leader"
                and fresh
                and cycle is not None
                and cycle.leader_alignment is not None
                else None
            ),
            "ready": not self.editing
            and (pose is None or (at_pose and phase in ("idle", "failed"))),
        }
