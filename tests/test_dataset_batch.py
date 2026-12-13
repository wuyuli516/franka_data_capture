import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from test_dataset_service import FIRST, SECOND, materialize

from franka_capture.datasets import DatasetService
from franka_capture.recording import CaptureError

THIRD = "20261126T072231-174cb4b5eefc"


class BatchCollector:
    simulated = False
    min_free_mb = 0

    def __init__(self, root):
        self.root = root
        self.episode = None
        self.ids = iter((FIRST, SECOND, THIRD))
        self.following = True
        self.task = None

    def status(self):
        return {"phase": "recording" if self.episode else "idle", "episode": self.episode}

    def start(self, task):
        self.task = task
        self.episode = next(self.ids)
        return self.status()

    def finish(self, operation):
        ident, self.episode = self.episode, None
        if operation == "save":
            path = materialize(self.root, ident, task=self.task)
            return {"result": "complete", "path": str(path)}
        return {"result": "discarded", "path": str(self.root / (ident + ".partial"))}


@pytest.fixture
def batch(tmp_path, monkeypatch):
    root = tmp_path / "raw"
    root.mkdir()
    collector = BatchCollector(root)
    service = DatasetService(collector, tmp_path / "datasets")
    monkeypatch.setattr(service, "available", True)
    return service


def test_finish_batch_starts_conversion_of_only_saved_episodes(batch, monkeypatch):
    materialize(batch.collector.root, "20251126T072229-174cb4b5eefa")  # Same task, not this batch.
    batch.start_recording("pick")
    batch.finish_recording("save")
    batch.start_recording("pick")
    batch.finish_recording("discard")
    batch.start_recording("pick")
    batch.finish_recording("save")
    process = SimpleNamespace(returncode=None)
    process.poll = lambda: process.returncode
    cmdlines = []

    def launch(argv, **kwargs):
        cmdlines.append(argv)
        return process

    monkeypatch.setattr("franka_capture.datasets.subprocess.Popen", launch)
    assert batch.finish_dataset()["state"] == "running"
    assert batch.collector.following
    assert cmdlines[0][-3:] == [
        "--",
        str(batch.collector.root / FIRST),
        str(batch.collector.root / THIRD),
    ]
    process.returncode = 1
    catalog = batch.catalog()
    assert catalog["job"]["state"] == "failed"
    assert catalog["batch"]["episodes"] == [FIRST, THIRD]
    with pytest.raises(CaptureError, match="retry conversion"):
        batch.start_recording("pick")
    assert batch.finish_dataset()["state"] == "running"
    assert cmdlines[1][-2:] == cmdlines[0][-2:]
    process.returncode = 1
    batch.close()


def test_task_name_and_active_episode_guard(batch):
    with pytest.raises(CaptureError, match="saved"):
        batch.finish_dataset()
    batch.start_recording("pick")
    with pytest.raises(CaptureError, match="finish recording"):
        batch.finish_dataset()
    batch.finish_recording("save")
    with pytest.raises(CaptureError, match="current dataset"):
        batch.start_recording("place")


def test_saved_episode_after_interruption_is_recovered_into_its_batch(batch):
    batch.start_recording("pick")
    batch.collector.finish("save")  # Raw publish completed prior to service restart/state update.
    restarted = DatasetService(batch.collector, batch.root)
    assert restarted.catalog()["batch"]["episodes"] == [FIRST]
    assert restarted.catalog()["batch"]["task"] == "pick"


def test_historical_export_waits_for_active_batch_worker_while_recording(batch, monkeypatch):
    historical = "20261126T072228-174cb4b5eef9"
    materialize(batch.collector.root, historical, task="place")
    monkeypatch.setattr(batch, "_start_auto_worker", lambda: None)
    jobs = []

    def launch(command, **kwargs):
        process = SimpleNamespace(command=command, returncode=None)
        process.poll = lambda: process.returncode
        jobs.append(process)
        return process

    monkeypatch.setattr("franka_capture.datasets.subprocess.Popen", launch)
    batch.start_recording("pick", 3)
    batch.finish_recording("save")
    batch._auto_tick()
    assert "_convert-batch-part" in jobs[0].command
    batch.start_recording("pick", 3)
    assert batch.start([historical])["state"] == "queued"
    batch.finish_recording("save")
    batch._auto_tick()
    assert len(jobs) == 1

    jobs[0].returncode = 1
    batch._auto_tick()
    batch._auto_tick()
    assert "_export-bundle" in jobs[1].command
    assert jobs[1].command[-1].endswith(historical)
    assert batch.start_recording("pick", 3)["phase"] == "recording"
    batch._auto_tick()
    assert len(jobs) == 2
    jobs[1].returncode = 1
    batch._auto_tick()
    assert "_convert-batch-part" in jobs[2].command
    assert jobs[2].command[-1].endswith(SECOND)


def test_background_batch_records_during_conversion_and_retries_one_episode(batch, monkeypatch):
    monkeypatch.setattr(batch, "_start_auto_worker", lambda: None)
    jobs = []

    def launch(argv, **kwargs):
        process = SimpleNamespace(returncode=None, argv=argv)
        process.poll = lambda: process.returncode
        jobs.append(process)
        return process

    monkeypatch.setattr("franka_capture.datasets.subprocess.Popen", launch)

    def complete_part(job):
        output = Path(job.argv[4])
        output.mkdir()
        (output / "part.json").write_text("{}")
        job.returncode = 0
        batch._auto_tick()

    batch.start_recording("pick", 2)
    batch.finish_recording("save")
    batch._auto_tick()
    assert len(jobs) == 1 and jobs[0].argv[-1].endswith(FIRST)
    batch.start_recording("pick", 2)
    batch.finish_recording("discard")
    assert batch.catalog()["batch"]["progress"]["saved"] == 1
    batch.start_recording("pick", 2)
    batch.finish_recording("save")
    assert batch.catalog()["batch"]["sealed"]
    jobs[0].returncode = 1
    batch._auto_tick()
    batch._auto_tick()
    assert len(jobs) == 2 and jobs[1].argv[-1].endswith(THIRD)
    complete_part(jobs[1])
    progress = batch.catalog()["batch"]["progress"]
    assert progress["saved"] == 2 and progress["converted"] == 1
    assert set(progress["errors"]) == {FIRST}
    batch.retry_conversion(FIRST)
    batch._auto_tick()
    assert len(jobs) == 3 and jobs[2].argv[-1].endswith(FIRST)
    complete_part(jobs[2])
    batch._auto_tick()
    final_job = jobs[3]
    assert "_finalize-batch-parts" in final_job.argv
    assert [Path(path).name for path in final_job.argv[-2:]] == [FIRST, THIRD]
    output = Path(final_job.argv[4])
    output.mkdir()
    (output / "dataset.zip").write_bytes(b"zip")
    (output / "catalog.json").write_text(
        json.dumps(
            {
                "id": output.name,
                "episodes": [FIRST, THIRD],
                "simulated": False,
                "frames": 20,
                "fps": 15,
                "task": "pick",
                "archive_bytes": 3,
            }
        )
    )
    final_job.returncode = 0
    batch._auto_tick()
    assert batch.catalog()["job"]["state"] == "complete"
    assert batch.catalog()["batch"] is None
    assert batch.collector.following
    assert not list(batch.root.glob(".capture-parts-*"))
