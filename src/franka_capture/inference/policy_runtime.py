"""Own the local FR3 services without invoking the vendor node's automatic home."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from franka_capture import session
from franka_capture.initial_pose import InitialPose


def feedback_ready(cfg, kind, port):
    if not session.tcp_ready(port):
        return False
    try:
        return subprocess.run(
            session.conda_command(
                cfg, "python", "-c", session.FEEDBACK_PROBE, f"{session.LOOPBACK}:{port}", kind,
            ),
            cwd=cfg.teleop, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=3, check=False,
        ).returncode == 0
    except subprocess.TimeoutExpired:
        return False


@contextmanager
def _exclusive_controller(path: Path):
    """Keep the standard and robustness consoles from starting the same hardware."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("已有推理窗口占用真机控制，请先在那里释放控制。") from None
        yield


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial-pose", required=True, type=Path)
    parser.add_argument("--lease", required=True, type=Path)
    args = parser.parse_args()
    cfg = session.config()
    with _exclusive_controller(cfg.repo / ".run/policy-ui/fr3-control.lock"):
        run(cfg, args)


def run(cfg, args):
    pose = InitialPose.load(args.initial_pose)
    if pose is None:
        raise SystemExit("Save the capture Initial Pose first.")
    session.check_ports(cfg.capture_endpoint, include_capture=False)
    if not session.sudo_ready():
        raise SystemExit("The existing realtime FR3 service lacks non-interactive authorization.")
    args.lease.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    private_socket = args.lease.with_suffix(".sock")
    if args.lease.exists() or private_socket.exists():
        raise SystemExit("The local policy runtime lease or socket already exists.")
    logs = Path(tempfile.mkdtemp(prefix="runtime-", dir=args.lease.parent))
    children = []
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    try:
        cwd = cfg.teleop / session.POLY / "python/polymetis"
        for role, ready, timeout in (
            ("robot", lambda: feedback_ready(cfg, "robot", session.ROBOT_PORT), 35),
            ("gripper", lambda: feedback_ready(cfg, "gripper", session.GRIPPER_PORT), 35),
        ):
            argv = session.robot_command(cfg, role, startup_pose=pose.joints_rad)
            if role == "robot":
                argv.append(f"hydra.run.dir={logs / 'hydra'}")
            session.spawn(children, role, argv, logs, cwd)
            session.wait_ready(children, role, timeout, ready, role=role, logs=logs)

        # This companion opens feedback and holds only when the UI sends a target.
        # It does not call the vendor node's go_home or opening command.
        companion = Path(__file__).with_name("policy_node_rpc.py").resolve()
        argv = session.conda_command(cfg, "python", str(companion), str(private_socket))
        session.spawn(children, "policy-node", argv, logs, cwd)
        session.wait_ready(
            children, "private motion socket", 15, private_socket.is_socket,
            role="policy-node", logs=logs,
        )
        args.lease.write_text(f"{os.getpid()}\n")
        print(f"FR3 runtime ready. Logs: {logs}", flush=True)
        renew = time.monotonic() + session.SUDO_RENEW_SECONDS
        while True:
            session.check_children(children, logs=logs, subphase="policy runtime")
            if time.monotonic() >= renew:
                if not session.sudo_ready():
                    raise RuntimeError("Realtime service authorization has expired")
                renew = time.monotonic() + session.SUDO_RENEW_SECONDS
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if args.lease.is_file() and args.lease.read_text().strip() == str(os.getpid()):
            args.lease.unlink()
        session.stop_owned(children, logs=logs)
        private_socket.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
