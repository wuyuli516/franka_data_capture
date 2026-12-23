"""Serve the policy's private motion socket using the vendor Python runtime."""

import argparse
import json
import math
import os
import socketserver
from pathlib import Path


class RuntimeRobot:
    def __init__(self):
        import grpc
        import polymetis_pb2
        import polymetis_pb2_grpc
        import torch
        from polymetis import RobotInterface

        self.robot = RobotInterface(ip_address="127.0.0.1", port=50051)
        self.channel = grpc.insecure_channel("127.0.0.1:50052")
        self.hand = polymetis_pb2_grpc.GripperServerStub(self.channel)
        self.proto = polymetis_pb2
        self.torch = torch
        self.empty = polymetis_pb2.Empty()
        self.max_width = self.hand.GetRobotClientMetadata(self.empty, timeout=0.5).max_width
        if not math.isfinite(self.max_width) or not 0 < self.max_width <= 0.10:
            raise ValueError("Invalid physical gripper maximum")
        self.last_width = None
        self.holding = False
        self.state()

    def state(self):
        import time

        arm = self.robot.grpc_connection.GetRobotState(self.empty, timeout=0.5)
        hand = self.hand.GetState(self.empty, timeout=0.5)
        for sample in (arm, hand):
            if sample.error_code:
                raise RuntimeError("Local controller reported a hardware error")
            timestamp = sample.timestamp.seconds + sample.timestamp.nanos / 1e9
            if not 0 <= time.time() - timestamp <= 0.5:
                raise RuntimeError("Local arm or gripper feedback is stale")
        positions = list(arm.joint_positions) + [hand.width]
        if len(positions) != 8 or not all(map(math.isfinite, positions)):
            raise RuntimeError("Invalid local arm state")
        return positions

    def command(self, target):
        if len(target) != 8 or not all(map(math.isfinite, target)):
            raise ValueError("Invalid physical joint or gripper target")
        width = min(float(self.max_width), max(0.0, target[7]))
        if not self.holding:
            self.robot.start_joint_impedance()  # Start by holding measured joints.
            self.holding = True
        self.robot.update_desired_joint_positions(self.torch.tensor(target[:7]))
        if self.last_width is None or abs(width - self.last_width) > 0.001:
            command = self.proto.GripperCommand(width=width, speed=0.06, force=1, grasp=True)
            command.timestamp.GetCurrentTime()
            self.hand.Goto(command, timeout=0.5)
            self.last_width = width

    def hold_position(self):
        """Replace the arm target with fresh feedback if impedance control is active."""
        if self.holding:
            state = self.state()
            self.robot.update_desired_joint_positions(self.torch.tensor(state[:7]))


def make_handler(robot):
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.request.settimeout(1)
            try:
                request = json.loads(self.rfile.readline(4096))
                if request["op"] == "state":
                    result = {"state": robot.state(), "jaw_max": float(robot.max_width)}
                elif request["op"] == "target":
                    robot.command(request["target"])
                    result = {"accepted": True}
                elif request["op"] == "hold_position":
                    robot.hold_position()
                    result = {"accepted": True}
                else:
                    raise ValueError("Unknown local motion operation")
            except Exception as exc:
                result = {"error": str(exc)}
            self.wfile.write(json.dumps(result, allow_nan=False).encode() + b"\n")

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", type=Path)
    args = parser.parse_args()
    os.umask(0o077)
    robot = RuntimeRobot()
    with socketserver.UnixStreamServer(str(args.socket), make_handler(robot)) as server:
        try:
            server.serve_forever()
        finally:
            args.socket.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
