"""Copy this standard-library module next to Franka's run_env.py (Python 3.8+)."""

import json
import math
import socket
import time
import uuid
from numbers import Real
from pathlib import Path
from typing import Iterable, List


# Midpoints of the published Franka Research 3 joint position ranges.
FR3_LEADER_JOINT_CENTER_RAD = (0.0, 0.0, 0.0, -1.59695, 0.0, 2.5307, 0.0)


def unwrap_fr3_leader_joints(joints: Iterable[float]) -> List[float]:
    """Choose the equivalent encoder angle nearest each FR3 range midpoint."""
    angles = list(joints)
    if len(angles) != len(FR3_LEADER_JOINT_CENTER_RAD):
        raise ValueError("FR3 leader feedback must contain seven joint angles")
    turn = 2 * math.pi
    return [
        angle - turn * round((angle - center) / turn)
        for angle, center in zip(angles, FR3_LEADER_JOINT_CENTER_RAD)
    ]


def fr3_feedback_in_action_coordinates(feedback: Iterable[float]) -> List[float]:
    """Copy the seven FR3 joints and convert opening feedback to closure for startup."""
    try:
        joints = list(feedback)
        valid = len(joints) == 8 and all(
            isinstance(joint, Real) and not isinstance(joint, bool) and math.isfinite(joint)
            for joint in joints
        )
    except (TypeError, ValueError, OverflowError):
        valid = False
    if not valid:
        raise ValueError("FR3 startup feedback must contain eight finite values")

    opening = float(joints[-1])
    if not 0.0 <= opening <= 1.0:
        raise ValueError("FR3 startup gripper opening must be between 0 and 1")
    return [float(joint) for joint in joints[:7]] + [1.0 - opening]


_ALIGN_PERIOD = 0.05
_ALIGN_JOINT_STEP = 0.25 * _ALIGN_PERIOD
_ALIGN_DURATION = 8.0
_ALIGN_START_LIMIT = 0.8
_ALIGN_SETTLED = 0.05
_HANDOFF_GRIPPER_STEP = 0.05
_HANDOFF_JOINT_MAX_DEG = 10
_HANDOFF_GRIPPER_MAX_PP = 100 * 0.035 / 0.09
_ALIGN_CLOSURE_LIMIT = 0.5
_ALIGN_SETTLED_SAMPLES = 3


def _alignment_sample(read):
    leader, follower = read()
    sample = []
    for role, vector in (("leader", leader), ("follower", follower)):
        try:
            values = list(vector)
        except TypeError:
            raise ValueError(f"FR3 alignment requires eight finite {role} values") from None
        if len(values) != 8 or any(
            not isinstance(x, Real) or isinstance(x, bool) or not math.isfinite(x) for x in values
        ):
            raise ValueError(f"FR3 alignment requires eight finite {role} values")
        if not 0.0 <= values[7] <= 1.0:
            raise ValueError(f"FR3 alignment requires {role} gripper closure in [0, 1]")
        sample.append([float(x) for x in values])
    return sample


def _alignment_gap(leader, follower, limits):
    details = []
    for i in range(8):
        target, observed, limit = leader[i], follower[i], limits[i]
        if abs(target - observed) > limit:
            label, unit = (f"J{i + 1}", " rad") if i < 7 else ("gripper closure", "")
            details.append(
                f"{label}: gap {abs(target - observed):.3f}{unit}, "
                f"leader {target:+.3f}, follower {observed:+.3f} (limit {limit:.3f})"
            )
    return "; ".join(details)


def _check_alignment_gap(leader, follower, phase):
    if gap := _alignment_gap(leader, follower, [_ALIGN_START_LIMIT] * 8):
        raise ValueError(f"FR3 {phase} pose gap exceeds {_ALIGN_START_LIMIT}: {gap}")
    if gap := _alignment_gap(leader, follower, [math.inf] * 7 + [_ALIGN_CLOSURE_LIMIT]):
        raise ValueError(f"FR3 {phase} {gap}. Match leader and follower gripper openings.")


def _paced_joint_target(previous, wanted, observed, axis):
    # Limit both commanded slew and how far a setpoint can lead actual feedback.
    low = max(previous - _ALIGN_JOINT_STEP, observed - _ALIGN_SETTLED)
    high = min(previous + _ALIGN_JOINT_STEP, observed + _ALIGN_SETTLED)
    if low > high + 1e-9:
        raise ValueError(
            f"FR3 alignment: J{axis} feedback moved too far from the previous target "
            f"(feedback {observed:+.3f} rad, previous target {previous:+.3f} rad)"
        )
    return min(max(wanted, low), high)


def align_fr3(read, send, *, clock=time.monotonic, sleep=time.sleep, log=print):
    """Pace the seven arm joints, hold measured gripper closure, and verify feedback."""
    leader, follower = _alignment_sample(read)
    _check_alignment_gap(leader, follower, "initial")
    previous = follower
    started = clock()
    deadline = started + _ALIGN_DURATION
    next_send = started + _ALIGN_PERIOD
    settled = 0
    log("Paced FR3 alignment: up to 20 Hz, 0.25 rad/s per arm joint, 8 s timeout.")

    while True:
        pause = min(next_send, deadline) - clock()
        if pause > 0:
            sleep(pause)
        leader, follower = _alignment_sample(read)
        now = clock()
        _check_alignment_gap(leader, follower, "during alignment")
        gap = _alignment_gap(leader, follower, [_ALIGN_SETTLED] * 7 + [_ALIGN_CLOSURE_LIMIT])
        if now >= deadline - 1e-9:
            largest = gap or "targets did not settle across consecutive samples"
            raise ValueError(f"FR3 alignment timed out after {_ALIGN_DURATION:.0f} s: {largest}")

        near_target = all(
            abs(leader[i] - previous[i]) <= _ALIGN_JOINT_STEP + 1e-9 for i in range(7)
        )
        settled = settled + 1 if not gap and near_target else 0
        if settled == _ALIGN_SETTLED_SAMPLES:
            log(f"FR3 alignment converged in {now - started:.2f} s.")
            return leader

        command = [
            _paced_joint_target(previous[i], leader[i], follower[i], i + 1) for i in range(7)
        ] + [follower[7]]
        send(command)
        previous = command
        # Don't send catch-up bursts when a read or RPC was delayed.
        next_send = now + _ALIGN_PERIOD


class EpisodeReturn:
    """Handle a saved episode's return in the existing follower command loop."""

    def __init__(self, mailbox, epoch):
        self.mailbox = Path(mailbox)
        self.epoch = epoch
        self.request_id = ""
        self.phase = "idle"
        self.detail = ""
        self._poll_ns = 0
        self._deadline_ns = 0
        self._next_step_ns = 0
        self._settled = 0
        self._target = None
        self._command = None
        self._leader_alignment = None
        self._handoff_joint = _ALIGN_SETTLED
        self._handoff_gripper = _HANDOFF_GRIPPER_STEP
        self._held_gripper = None
        self._joining = False

    @property
    def status(self):
        if not self.request_id:
            return None
        result = [self.request_id, self.phase, self.detail]
        if self.phase == "awaiting_leader" and self._leader_alignment is not None:
            result.append(self._leader_alignment)
        return result

    def _read_request(self, now_ns):
        if self.phase != "idle" or now_ns < self._poll_ns:
            return None
        self._poll_ns = now_ns + 50_000_000
        try:
            with self.mailbox.open("rb") as handle:
                data = json.loads(handle.read(2048))
            if (
                data["epoch"] != self.epoch
                or uuid.UUID(hex=data["id"]).hex != data["id"]
                or data["id"] == self.request_id
                or not 0 <= data["expires_ns"] - now_ns <= 2_000_000_000
            ):
                return None
            target = data["joints_rad"]
            if len(target) != 7 or not all(
                type(q) in (int, float) and math.isfinite(q) for q in target
            ):
                return None
            handoff = data.get("handoff", {})
            joint = handoff.get("handoff_joint_tolerance_deg", math.degrees(_ALIGN_SETTLED))
            gripper = handoff.get("handoff_gripper_tolerance_pp", _HANDOFF_GRIPPER_STEP * 100)
            if (
                type(joint) not in (int, float)
                or type(gripper) not in (int, float)
                or not 0 < joint <= _HANDOFF_JOINT_MAX_DEG
                or not 0 < gripper <= _HANDOFF_GRIPPER_MAX_PP
            ):
                return None
        except (OSError, ValueError, KeyError, TypeError, OverflowError, AttributeError):
            return None
        return data["id"], target, math.radians(joint), gripper / 100

    def choose(self, leader, feedback, previous_action, *, now_ns):
        """Supply the return setpoint or pass through the leader when teleop is active."""
        request = self._read_request(now_ns)
        if request is None and self.phase == "idle":
            return leader
        observed = fr3_feedback_in_action_coordinates(feedback)
        if request is not None:
            self.request_id, self._target, self._handoff_joint, self._handoff_gripper = request
            self._joining = False
            self.detail = ""
            self._leader_alignment = None
            gaps = [abs(self._target[i] - observed[i]) for i in range(7)]
            axis = max(range(7), key=gaps.__getitem__)
            if gaps[axis] > _ALIGN_START_LIMIT:
                self.detail = (
                    f"J{axis + 1} 距起始位 {math.degrees(gaps[axis]):.1f}°，"
                    f"超过 {math.degrees(_ALIGN_START_LIMIT):.1f}° 的自动回位上限"
                )
                return leader
            self.phase = "returning"
            self._held_gripper = float(previous_action[7])
            self._command = observed[:7] + [self._held_gripper]
            self._deadline_ns = now_ns + int(_ALIGN_DURATION * 1e9)
            self._next_step_ns = now_ns
            self._settled = 0
        if self.phase == "returning" and now_ns >= self._next_step_ns:
            if now_ns >= self._deadline_ns:
                raise ValueError("FR3 automatic return timed out before the arm settled")
            near = max(abs(self._target[i] - observed[i]) for i in range(7)) <= _ALIGN_SETTLED
            command_at_target = all(
                abs(self._command[i] - self._target[i]) <= 1e-9 for i in range(7)
            )
            self._settled = self._settled + 1 if near and command_at_target else 0
            self._command[:7] = [
                _paced_joint_target(self._command[i], self._target[i], observed[i], i + 1)
                for i in range(7)
            ]
            if self._settled >= _ALIGN_SETTLED_SAMPLES:
                self.phase = "awaiting_leader"
                self._settled = 0
            self._next_step_ns = now_ns + int(_ALIGN_PERIOD * 1e9)
        elif self.phase == "awaiting_leader":
            self._join_leader(leader, observed, now_ns)
            if self.phase == "idle":
                return leader
        return list(self._command)

    def _join_leader(self, leader, observed, now_ns):
        to_command = [float(leader[i] - self._command[i]) for i in range(7)]
        to_follower = [float(leader[i] - observed[i]) for i in range(7)]
        opening = float(self._command[7] - leader[7])
        self._leader_alignment = {
            "target_rad": to_command,
            "follower_rad": to_follower,
            "opening": opening,
            "tolerance": self._handoff_joint,
            "gripper_tolerance": self._handoff_gripper,
        }
        gap = max(abs(leader[i] - self._target[i]) for i in range(7))
        close = (
            max(gap, max(map(abs, to_follower))) <= self._handoff_joint
            and abs(self._held_gripper - leader[7]) <= self._handoff_gripper
        )
        if not close:
            self._settled = 0
            return
        self._settled += 1
        if self._settled < _ALIGN_SETTLED_SAMPLES:
            return

        # Keep the original budget for a direct handoff. Larger admitted gaps are
        # closed using the same joint slew as automatic return.
        direct = (
            max(map(abs, to_command + to_follower)) <= _ALIGN_SETTLED
            and abs(opening) <= _HANDOFF_GRIPPER_STEP
        )
        if not self._joining and direct:
            self.phase = "idle"
            return
        self._joining = True
        if now_ns < self._next_step_ns:
            return
        self._next_step_ns = now_ns + int(_ALIGN_PERIOD * 1e9)
        self._command[:7] = [
            _paced_joint_target(self._command[i], leader[i], observed[i], i + 1) for i in range(7)
        ]
        delta = min(_HANDOFF_GRIPPER_STEP, max(-_HANDOFF_GRIPPER_STEP, -opening))
        self._command[7] += delta
        self._leader_alignment["target_rad"] = [
            float(leader[i] - self._command[i]) for i in range(7)
        ]
        self._leader_alignment["opening"] = float(self._command[7] - leader[7])
        if (
            max(map(abs, to_follower)) <= _ALIGN_SETTLED
            and max(map(abs, self._leader_alignment["target_rad"])) <= 1e-9
            and abs(self._leader_alignment["opening"]) <= 1e-9
        ):
            self.phase = "idle"


class Sender:
    """Send at most one datagram per completed cycle; no retries or waiting."""

    def __init__(self, endpoint):
        self.endpoint = str(endpoint)
        self.epoch = uuid.uuid4().hex
        self.seq = 0
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)

    def publish(self, feedback, requested, observed_ns, command_ns, return_status=None):
        seq, self.seq = self.seq, self.seq + 1
        try:
            packet = json.dumps(
                {
                    "v": 1,
                    "epoch": self.epoch,
                    "seq": seq,
                    "feedback": list(map(float, feedback)),
                    "requested": list(map(float, requested)),
                    "observed_ns": observed_ns,
                    "command_ns": command_ns,
                    **({"return_status": return_status} if return_status is not None else {}),
                },
                separators=(",", ":"),
                allow_nan=False,
            ).encode()
            if len(packet) > 4096:
                return False
            self.socket.sendto(packet, self.endpoint)
        except (OSError, ValueError, TypeError, OverflowError):
            return False
        return True

    def close(self):
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
