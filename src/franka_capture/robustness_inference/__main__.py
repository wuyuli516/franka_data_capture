"""Start the robustness evaluation console on loopback port 8083."""

import argparse
import os
from pathlib import Path

from franka_capture.inference.policy_ui import main as run_policy_ui

TITLE = "真机推理——鲁棒性评测"
PORT = 8083
OUTPUT = Path(".run/policy-ui/robustness_trials")
CONTROL = Path(".run/policy-ui/robustness_control")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enable-motion", action="store_true")
    settings = parser.parse_args(argv)
    os.chdir(Path(__file__).resolve().parents[3])
    args = [
        "--references", ".run/scene-alignment/reference",
        "--output", str(OUTPUT),
        "--port", str(PORT),
        "--policy-port", "17055",
    ]
    if settings.enable_motion:
        args += [
            "--enable-motion", "--runtime-dir", str(CONTROL),
            "--limits", ".run/policy-ui/joint_limits.json",
        ]
    run_policy_ui(args, title=TITLE)


if __name__ == "__main__":
    main()
