"""Convert saved episodes independently and package one completed capture batch."""

from __future__ import annotations

import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

from .episode import atomic_json
from .export import (
    _REPO_ID,
    _bundle_input,
    _camera_profiles,
    _check_space,
    _unused_output,
    _write_bundle_dataset,
    _zip_dataset,
)


def convert_part(raw: Path, output: Path, reserve: int) -> dict:
    """Publish one immutable, locally validated LeRobot part without a ZIP."""
    episode = _bundle_input(raw)
    _, manifest, cameras = episode
    fps = min(camera["configuration"]["fps"] for camera in cameras.values())
    _unused_output(output)
    with TemporaryDirectory(prefix=".part-", dir=output.parent) as directory:
        part = Path(directory)
        frames = _write_bundle_dataset(part / "dataset", [episode], fps, reserve)
        fields = {
            "episode": raw.name,
            "frames": frames,
            "fps": fps,
            "task": manifest["task"],
            "simulated": manifest["simulated"],
            "format": manifest["format"],
            "profile": _camera_profiles(cameras),
        }
        atomic_json(part / "part.json", fields)
        _unused_output(output)
        part.rename(output)
    return fields


def _copy_sidecars(dataset: Path, roots: list[Path], metadata: list[dict]) -> None:
    sources = []
    offset = 0
    with (dataset / "franka_alignment.jsonl").open("x") as target:
        for index, (root, fields) in enumerate(zip(roots, metadata, strict=True)):
            name = f"episode-{index:06d}"
            shutil.copytree(root / "depth/episode-000000", dataset / "depth" / name)
            with (root / "franka_alignment.jsonl").open() as stream:
                for line in stream:
                    row = json.loads(line)
                    row["episode_index"] = index
                    row["dataset_index"] += offset
                    for view in row.get("cameras", {"front": row}).values():
                        view["depth_image"] = view["depth_image"].replace(
                            "depth/episode-000000/", f"depth/{name}/", 1
                        )
                    target.write(json.dumps(row) + "\n")
            source = json.loads((root / "franka_source.json").read_text())["episodes"][0]
            source["episode_index"] = index
            source["dataset_from_index"] += offset
            source["dataset_to_index"] += offset
            sources.append(source)
            offset += fields["frames"]
    atomic_json(dataset / "franka_source.json", {"fps": metadata[0]["fps"], "episodes": sources})


def finalize_parts(parts: list[Path], output: Path, reserve: int) -> dict:
    """Combine already encoded episodes and atomically publish a single archive."""
    from lerobot.datasets.aggregate import aggregate_datasets

    if not parts:
        raise ValueError("at least one converted episode is required")
    metadata = [json.loads((part / "part.json").read_text()) for part in parts]
    first = metadata[0]
    for item in metadata:
        if any(
            item[key] != first[key] for key in ("task", "simulated", "format", "profile", "fps")
        ):
            raise ValueError(
                f"episode {item['episode']} has an incompatible camera or task profile"
            )
    roots = [part / "dataset" for part in parts]
    frames = sum(item["frames"] for item in metadata)
    _unused_output(output)
    # The aggregate copies encoded MP4s and the resulting ZIP contains their bytes again.
    bytes_to_copy = sum(
        path.stat().st_size for root in roots for path in root.rglob("*") if path.is_file()
    )
    _check_space(output.parent, reserve + 2 * bytes_to_copy)
    with TemporaryDirectory(prefix=".batch-", dir=output.parent) as directory:
        bundle = Path(directory)
        dataset = bundle / "dataset"
        aggregate_datasets(
            [_REPO_ID] * len(roots),
            _REPO_ID,
            roots=roots,
            aggr_root=dataset,
            concatenate_videos=False,
            concatenate_data=False,
        )
        info = json.loads((dataset / "meta/info.json").read_text())
        if info["total_episodes"] != len(parts) or info["total_frames"] != frames:
            raise RuntimeError("assembled dataset has unexpected episode or frame count")
        _copy_sidecars(dataset, roots, metadata)
        archive = bundle / "dataset.zip"
        _zip_dataset(dataset, archive, reserve)
        catalog = {
            "id": output.name,
            "task": first["task"],
            "episodes": [item["episode"] for item in metadata],
            "frames": frames,
            "fps": first["fps"],
            "simulated": first["simulated"],
            "archive_bytes": archive.stat().st_size,
        }
        atomic_json(bundle / "catalog.json", catalog)
        _unused_output(output)
        bundle.rename(output)
    return catalog
