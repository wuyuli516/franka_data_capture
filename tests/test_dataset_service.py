import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from franka_capture.datasets import DatasetService
from franka_capture.recording import CaptureError

FIRST = "20261126T072229-174cb4b5eefa"
SECOND = "20261126T072230-174cb4b5eefb"


class CollectorStub:
    simulated = False
    min_free_mb = 0

    def __init__(self, raw):
        self.root = raw
        self.phase = "idle"

    def status(self):
        return {"phase": self.phase}

    def start(self, task):
        self.phase = "recording"
        return {"phase": self.phase, "task": task}


def materialize(root, identifier, *, task="pick", result="complete", simulated=False):
    directory = root / identifier
    (directory / "camera").mkdir(parents=True)
    (directory / "manifest.json").write_text(
        json.dumps(
            {
                "format": "franka_capture_v1",
                "task": task,
                "simulated": simulated,
                "episode": identifier.removesuffix(".partial"),
                "result": result,
                "report": {"matched_pairs": 12},
            }
        )
    )
    (directory / "camera/manifest.json").write_text(
        json.dumps(
            {
                "metadata": {"configuration": {"fps": 30}},
            }
        )
    )
    return directory


@pytest.fixture
def service(tmp_path, monkeypatch):
    raw = tmp_path / "raw"
    raw.mkdir()
    collector = CollectorStub(raw)
    ds = DatasetService(collector, tmp_path / "lerobot")
    monkeypatch.setattr(ds, "available", True)
    try:
        yield ds
    finally:
        ds.close()


def test_catalog_only_exposes_completed_real_episodes(service):
    materialize(service.collector.root, FIRST)
    materialize(service.collector.root, SECOND, simulated=True)
    materialize(service.collector.root, SECOND + ".partial", result="discarded")
    (service.collector.root / "20261126T072231-174cb4b5eefc").symlink_to(
        service.collector.root / FIRST, target_is_directory=True
    )
    assert service.catalog()["episodes"] == [
        {"id": FIRST, "task": "pick", "frames": 12, "fps": 30, "simulated": False}
    ]
    with pytest.raises(ValueError):
        service.start(["../" + FIRST])
    with pytest.raises(FileNotFoundError):
        service.archive("../" + FIRST)


def test_manual_exports_are_queued_in_order_without_blocking_recording(service, monkeypatch):
    materialize(service.collector.root, FIRST)
    materialize(service.collector.root, SECOND)
    jobs = []

    def launch(command, **kwargs):
        process = SimpleNamespace(command=command, returncode=None)
        process.poll = lambda: process.returncode
        jobs.append(process)
        return process

    monkeypatch.setattr(service, "_start_auto_worker", lambda: None)
    monkeypatch.setattr("franka_capture.datasets.subprocess.Popen", launch)
    job = service.start([FIRST])
    assert job["state"] == "running"
    assert service.start_recording("pick", 2)["phase"] == "recording"
    second = service.start([SECOND])
    third = service.start([FIRST, SECOND])
    assert second["state"] == third["state"] == "queued"
    assert service.catalog()["export_queue"] == 2
    service._auto_tick()
    assert len(jobs) == 1

    jobs[0].returncode = 1
    service._auto_tick()
    assert service.catalog()["job"]["id"] == second["id"]
    assert jobs[1].command[-1] == str(service.collector.root / SECOND)
    jobs[1].returncode = 1
    service._auto_tick()
    assert service.catalog()["job"]["id"] == third["id"]
    assert service.catalog()["export_queue"] == 0
    assert jobs[2].command[-2:] == [str(service.collector.root / i) for i in (FIRST, SECOND)]
    assert service.collector.status()["phase"] == "recording"
    jobs[2].returncode = 1
    with pytest.raises(FileNotFoundError):
        service.archive(job["id"])


def test_published_archive_must_be_owned_by_finalized_catalog(service):
    ident = "dataset-20261126T072229-174cb4b5eefa"
    p = service.root / ident
    p.mkdir()
    archive = p / "dataset.zip"
    archive.write_bytes(b"PK")
    with pytest.raises(FileNotFoundError):
        service.archive(ident)
    (p / "catalog.json").write_text(
        json.dumps(
            {
                "id": ident,
                "task": "pick",
                "episodes": [FIRST],
                "frames": 12,
                "fps": 30,
                "simulated": False,
                "archive_bytes": 2,
            }
        )
    )
    assert service.archive(ident) == archive
    archive.unlink()
    archive.symlink_to(Path("/etc/passwd"))
    with pytest.raises(FileNotFoundError):
        service.archive(ident)


def test_custom_export_root_persists_and_preserves_downloads(service, tmp_path, monkeypatch):
    ident = "dataset-20261126T072229-174cb4b5eefa"
    original = service.default_root / ident
    original.mkdir()
    archive = original / "dataset.zip"
    archive.write_bytes(b"PK")
    (original / "catalog.json").write_text(
        json.dumps(
            {
                "id": ident,
                "task": "pick",
                "episodes": [FIRST],
                "frames": 12,
                "fps": 30,
                "simulated": False,
                "archive_bytes": 2,
            }
        )
    )
    target = tmp_path / "another drive" / "export"
    assert service.set_output_root(str(target)) == {
        "raw": str(service.collector.root),
        "default": str(service.default_root),
        "current": str(target),
    }
    assert service.archive(ident) == archive

    materialize(service.collector.root, FIRST)
    process = SimpleNamespace(returncode=None)
    process.poll = lambda: process.returncode
    started = []

    def launch(command, **_):
        started.append(Path(command[4]))
        return process

    monkeypatch.setattr("franka_capture.datasets.subprocess.Popen", launch)
    service.start([FIRST])
    assert started[0].parent.parent == target
    with pytest.raises(CaptureError, match="conversion"):
        service.set_output_root(str(service.default_root))
    process.returncode = 1
    service.catalog()

    restored = DatasetService(service.collector, service.default_root)
    try:
        assert restored.root == target
        assert restored.archive(ident) == archive
        assert restored.catalog()["datasets"][0]["directory"] == str(original)
    finally:
        restored.close()


def test_output_root_rejects_relative_and_raw_paths_or_active_recording(service, tmp_path):
    with pytest.raises(ValueError, match="absolute"):
        service.set_output_root("relative/path")
    with pytest.raises(ValueError, match="overlap"):
        service.set_output_root(str(service.collector.root / "nested"))
    service.collector.phase = "recording"
    with pytest.raises(CaptureError, match="record"):
        service.set_output_root(str(tmp_path / "custom"))
    assert service.root == service.default_root


def test_closing_rejects_late_requests(service):
    materialize(service.collector.root, FIRST)
    service.close()
    with pytest.raises(CaptureError, match="shutting down"):
        service.start([FIRST])
    with pytest.raises(CaptureError, match="shutting down"):
        service.start_recording("pick")


def test_dual_catalog_and_legacy_archive_do_not_mix(service):
    materialize(service.collector.root, FIRST)
    dual = materialize(service.collector.root, SECOND)
    manifest = dual / "manifest.json"
    m = json.loads(manifest.read_text())
    m.update(format="franka_capture_v2", cameras=["left", "right"])
    manifest.write_text(json.dumps(m))
    for role, fps in (("left", 30), ("right", 15)):
        folder = dual / "cameras" / role
        folder.mkdir(parents=True)
        (folder / "manifest.json").write_text(
            json.dumps({"metadata": {"configuration": {"fps": fps}}})
        )
    new, old = service.catalog()["episodes"]
    assert new["cameras"] == 2 and new["fps"] == 15
    assert "cameras" not in old
    with pytest.raises(ValueError, match="cannot share"):
        service.start([FIRST, SECOND])
