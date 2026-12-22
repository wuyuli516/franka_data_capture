import io
import json

import numpy as np
import pytest

from franka_capture.inference.client import ACTION_UNITS, request_chunk


class Reply(io.BytesIO):
    status = 200


class FakeConnection:
    def __init__(self, actions, units=ACTION_UNITS):
        self.actions = actions
        self.units = units

    def request(self, method, path, body, headers):
        assert method == "POST" and path == "/replay"
        with np.load(io.BytesIO(body), allow_pickle=False) as packet:
            assert set(packet.files) == {"state"}
        self.request_id = headers["X-Request-ID"]

    def getresponse(self):
        return Reply(json.dumps({
            "request_id": self.request_id, "actions": self.actions, "units": self.units,
            "model_ms": 12.5, "server_ms": 14.0,
        }).encode())


@pytest.mark.parametrize("compressed", [False, True])
def test_replay_accepts_joint_and_gripper_contract(compressed):
    connection = FakeConnection([[0.0] * 8 for _ in range(10)])
    result = request_chunk(connection, {"state": np.zeros(8, np.float32)}, compressed=compressed)
    assert np.asarray(result["actions"]).shape == (10, 8)
    assert result["units"] == ["rad"] * 7 + ["m"]


@pytest.mark.parametrize("actions, units", [
    ([[0.0] * 7] * 10, ACTION_UNITS),
    ([[float("nan")] * 8] * 10, ACTION_UNITS),
    ([[0.0] * 8] * 10, ["rad"] * 7 + ["mm"]),
])
def test_replay_rejects_invalid_actions_or_units(actions, units):
    connection = FakeConnection(actions, units)
    with pytest.raises(ValueError, match="10×8"):
        request_chunk(connection, {"state": np.zeros(8, np.float32)}, compressed=False)


def test_prepared_images_match_reference_crop_and_keep_wrist_field_of_view():
    from franka_capture.inference.images import prepare_observation

    source = np.zeros((4, 8, 3), dtype=np.uint8)
    source[:, 2:6] = 200
    observation = {"fixed_rgb": source, "wrist_rgb": source, "state": np.zeros(8)}
    metadata = {"image_shape": [224, 224, 3], "fixed_camera_crop": [2, 0, 6, 4]}
    transformed = prepare_observation(observation, metadata)
    assert transformed["fixed_rgb"].shape == transformed["wrist_rgb"].shape == (224, 224, 3)
    assert (transformed["fixed_rgb"] == 200).all()
    assert (transformed["wrist_rgb"][:56] == 0).all()
    assert transformed["state"] is observation["state"]
