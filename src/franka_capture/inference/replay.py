"""Verify or benchmark remote Franka policy replay from a recorded observation."""

from __future__ import annotations

import argparse
from http.client import HTTPConnection
import json
from pathlib import Path
import time

import numpy as np

from .client import get_image_metadata, request_chunk, request_verification
from .images import prepare_observation

OBSERVATION_KEYS = ("fixed_rgb", "wrist_rgb", "state", "prompt")
TIMING_KEYS = (
    "image_preprocess_ms",
    "pack_ms",
    "model_ms",
    "server_ms",
    "outside_server_ms",
    "roundtrip_ms",
    "end_to_end_ms",
)


def summarize(samples: list[dict]) -> dict:
    """Summarize warmed requests while keeping individual measurements."""
    return {
        "count": len(samples),
        "payload_bytes": samples[0]["payload_bytes"],
        **{
            key: dict(zip(("p50", "p95", "max"), np.percentile(
                [row[key] for row in samples], [50, 95, 100]
            ).tolist(), strict=True))
            for key in TIMING_KEYS if key in samples[0]
        },
    }


def main() -> None:
    """Compare server-side and pnp-side preprocessing over the same connection."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", type=Path, required=True)
    parser.add_argument("--port", type=int, default=17052)
    parser.add_argument("--repeats", type=int, default=20)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--request-gap", type=float, default=0.0, help="Idle seconds between requests")
    args = parser.parse_args()
    if args.repeats < 1 or not 0 <= args.request_gap < np.inf:
        parser.error("Expected positive repeats and a finite nonnegative request gap")

    with np.load(args.fixture, allow_pickle=False) as fixture:
        observation = {key: fixture[key] for key in OBSERVATION_KEYS}
        demonstration = fixture["demonstration"]
        origin = {key: fixture[key].item() for key in ("episode", "frame", "timestamp_s")}

    connection = HTTPConnection("127.0.0.1", args.port, timeout=30)
    try:
        metadata = get_image_metadata(connection)
        horizon = metadata["action_horizon"]
        if not args.verify_only and (
            demonstration.shape != (horizon, 8) or not np.isfinite(demonstration).all()
        ):
            parser.error("Demonstration window must match the server action horizon")

        def measure(layout: str) -> dict:
            if args.request_gap:
                time.sleep(args.request_gap)
            start = time.perf_counter()
            prepared = prepare_observation(observation, metadata) if layout == "prepared" else observation
            preprocess_ms = 1000 * (time.perf_counter() - start)
            if args.verify_only:
                result = request_verification(
                    connection, prepared, compressed=True, image_layout=layout
                )
            else:
                result = request_chunk(
                    connection, prepared, compressed=True, image_layout=layout, horizon=horizon
                )
            result["image_preprocess_ms"] = preprocess_ms
            result["end_to_end_ms"] += preprocess_ms
            return result

        first = {layout: measure(layout) for layout in ("raw", "prepared")}
        if args.verify_only and first["raw"]["image_digests"] != first["prepared"]["image_digests"]:
            raise ValueError("Fixed or wrist input differs after client-side preprocessing")

        timings = {"raw": [], "prepared": []}
        for repeat in range(args.repeats):
            order = ("raw", "prepared") if repeat % 2 == 0 else ("prepared", "raw")
            for layout in order:
                result = measure(layout)
                if args.verify_only:
                    if result["image_digests"] != first["raw"]["image_digests"]:
                        raise ValueError("Image fingerprints changed between requests")
                else:
                    np.testing.assert_allclose(
                        result.pop("actions"), first["raw"]["actions"], atol=1e-5, rtol=1e-5
                    )
                timings[layout].append(result)
    finally:
        connection.close()

    report = {
        **origin,
        "prompt": observation["prompt"].item(),
        "metadata": metadata,
        "verify_only": args.verify_only,
        "first_requests": first,
        "timings": {layout: summarize(rows) for layout, rows in timings.items()},
        "requests": timings,
    }
    if args.verify_only:
        report["image_digests"] = first["raw"]["image_digests"]
    else:
        prediction = np.array(first["prepared"]["actions"])
        error = np.abs(prediction - demonstration)
        report.update(
            joint_mae_deg=float(np.rad2deg(error[:, :7]).mean()),
            gripper_mae_mm=float(1000 * error[:, 7].mean()),
            prediction=prediction.tolist(),
            demonstration=demonstration.tolist(),
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(f"Validated {args.repeats * 2} measured requests and saved {args.output}")


if __name__ == "__main__":
    main()
