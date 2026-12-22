"""Read the leader's present-position registers with the installed Dynamixel SDK."""

import json
import math
import sys
import time
from pathlib import Path

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler
from teleop.agents.teleop_agent import PORT_CONFIG_MAP


def signed_angle(value):
    return (value - (1 << 32) if value >= (1 << 31) else value) * math.pi / 2048


def run(device):
    # This reader runs in the teleop Python environment, alongside the capture checkout.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from franka_capture.bridge import unwrap_fr3_leader_joints

    mapping = PORT_CONFIG_MAP[device]
    grip_id, opened_deg, closed_deg = mapping.gripper_config
    ids = (*mapping.joint_ids, grip_id)
    port = PortHandler(device)
    try:
        if not port.openPort() or not port.setBaudRate(57600):
            raise RuntimeError("cannot open the leader serial port")
        # The read-only sync instruction reads Present Position (132) on all eight IDs.
        address, size = 132, 4
        reader = GroupSyncRead(port, PacketHandler(2.0), address, size)
        if not all(reader.addParam(servo) for servo in ids):
            raise RuntimeError("cannot configure leader position read")
        while True:
            if reader.txRxPacket() == COMM_SUCCESS and all(
                reader.isAvailable(servo, address, size) for servo in ids
            ):
                angles = [signed_angle(reader.getData(servo, address, size)) for servo in ids]
                joints = unwrap_fr3_leader_joints(
                    (angles[i] - mapping.joint_offsets[i]) * mapping.joint_signs[i]
                    for i in range(7)
                )
                closure = (math.degrees(angles[-1]) - opened_deg) / (closed_deg - opened_deg)
                print(json.dumps([*joints, 1.0 - max(0.0, min(1.0, closure))]), flush=True)
            time.sleep(0.15)
    finally:
        port.closePort()


if __name__ == "__main__":
    run(sys.argv[1])
