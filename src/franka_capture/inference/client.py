"""Talk to the replay policy through a loopback SSH forward."""

from __future__ import annotations

import http.client
import io
import json
import time
import uuid

import numpy as np

ACTION_UNITS = ["rad"] * 7 + ["m"]


def get_image_metadata(connection: http.client.HTTPConnection) -> dict:
    """Read the crop, input size and prediction horizon from the server."""
    connection.request("GET", "/metadata")
    response = connection.getresponse()
    body = response.read()
    if response.status != 200:
        raise RuntimeError(f"Metadata request returned HTTP {response.status}")
    return json.loads(body)


def _exchange(
    connection: http.client.HTTPConnection,
    observation: dict[str, np.ndarray],
    *,
    compressed: bool,
    image_layout: str,
    endpoint: str,
) -> dict:
    request_id = uuid.uuid4().hex
    buffer = io.BytesIO()
    serialize = np.savez_compressed if compressed else np.savez
    begin = time.perf_counter()
    serialize(buffer, **observation)
    payload = buffer.getvalue()
    sent = time.perf_counter()
    connection.request(
        "POST",
        endpoint,
        body=payload,
        headers={
            "Content-Type": "application/octet-stream",
            "X-Request-ID": request_id,
            "X-Image-Layout": image_layout,
        },
    )
    response = connection.getresponse()
    body = response.read()
    finished = time.perf_counter()
    if response.status != 200:
        raise RuntimeError(f"Replay server returned HTTP {response.status}: {body[:240]!r}")
    reply = json.loads(body)
    if reply["request_id"] != request_id:
        raise ValueError("Reply request identifier does not match")
    server_ms = float(reply["server_ms"])
    if not 0 <= server_ms < np.inf:
        raise ValueError("Invalid replay server timings")
    roundtrip_ms = 1000 * (finished - sent)
    return {
        **reply,
        "server_ms": server_ms,
        "roundtrip_ms": roundtrip_ms,
        "outside_server_ms": roundtrip_ms - server_ms,
        "pack_ms": 1000 * (sent - begin),
        "end_to_end_ms": 1000 * (finished - begin),
        "payload_bytes": len(payload),
    }


def request_chunk(
    connection: http.client.HTTPConnection,
    observation: dict[str, np.ndarray],
    *,
    compressed: bool,
    image_layout: str = "raw",
    horizon: int = 10,
) -> dict:
    """Send an observation and validate the returned physical action chunk."""
    reply = _exchange(
        connection, observation, compressed=compressed,
        image_layout=image_layout, endpoint="/replay",
    )
    actions = np.asarray(reply["actions"], dtype=np.float32)
    if reply["units"] != ACTION_UNITS or actions.shape != (horizon, 8) or not np.isfinite(actions).all():
        raise ValueError(f"Expected finite {horizon}×8 actions in rad (J1–J7) and m (gripper)")
    model_ms = float(reply["model_ms"])
    if not 0 <= model_ms <= reply["server_ms"]:
        raise ValueError("Invalid replay model timings")
    return {**reply, "actions": actions.tolist(), "model_ms": model_ms}


def request_verification(
    connection: http.client.HTTPConnection,
    observation: dict[str, np.ndarray],
    *,
    compressed: bool,
    image_layout: str,
) -> dict:
    """Check model-ready pixels and transport timing without requesting actions."""
    return _exchange(
        connection, observation, compressed=compressed,
        image_layout=image_layout, endpoint="/verify",
    )
