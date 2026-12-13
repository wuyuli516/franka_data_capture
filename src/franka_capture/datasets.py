"""Controller-side conversion jobs and a catalog of complete downloadable datasets."""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import threading
from collections import deque
from datetime import UTC, datetime
from pathlib import Path
from tempfile import mkdtemp
from uuid import uuid4

from .episode import FORMAT, FORMAT_MULTI, atomic_json, camera_directories
from .recording import CaptureError, Collector

EPISODE_ID = re.compile(r"[0-9]{8}T[0-9]{6}-[0-9a-f]{12}\Z")
DATASET_ID = re.compile(r"dataset-[0-9]{8}T[0-9]{6}-[0-9a-f]{12}\Z")
MAX_EPISODES = 200


def _object(root: Path, name: str) -> dict:
    path = root / name
    if path.resolve() != path or not path.is_file():
        raise FileNotFoundError(name)
    with path.open("rb") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError(f"invalid metadata: {name}")
    return value


class DatasetService:
    def __init__(self, collector: Collector, root: Path):
        self.collector = collector
        raw = self.collector.root
        self.default_root = self._validate_output_root(root.expanduser().absolute())
        self._output_path = raw / ".dataset-output.json"
        self.root = self.default_root
        self._output_roots = [self.default_root]
        if self._output_path.exists() or self._output_path.is_symlink():
            settings = _object(raw, self._output_path.name)
            known = settings.get("roots")
            current = settings.get("current")
            if (
                not isinstance(current, str)
                or not isinstance(known, list)
                or current not in known
                or not all(isinstance(path, str) for path in known)
            ):
                raise ValueError("invalid dataset output settings")
            self.root = self._validate_output_root(Path(current))
            self._output_roots = list(
                dict.fromkeys(
                    [self.default_root, *(self._validate_output_root(Path(path)) for path in known)]
                )
            )
        self._prepare_output_root(self.root)
        self.available = importlib.util.find_spec("lerobot") is not None
        self._lock = threading.RLock()
        self._process: subprocess.Popen | None = None
        self._work: Path | None = None
        self._closed = False
        self._job: dict = {"state": "idle", "id": None, "error": None}
        self._manual_queue: deque[tuple[str, list[Path]]] = deque()
        self._batch_path = raw / ".dataset-batch.json"
        self._batch = self._restore_batch()
        self._auto_stop = threading.Event()
        self._auto_thread: threading.Thread | None = None
        self._auto_process: subprocess.Popen | None = None
        self._auto_item: str | None = None
        self._auto_log: Path | None = None
        self._start_auto_worker()

    def _validate_output_root(self, path: Path) -> Path:
        if not path.is_absolute():
            raise ValueError("dataset output directory must be an absolute path")
        resolved = path.resolve()
        raw = self.collector.root
        if resolved.is_relative_to(raw) or raw.is_relative_to(resolved):
            raise ValueError("raw and dataset directories must not overlap")
        return resolved

    @staticmethod
    def _prepare_output_root(path: Path) -> None:
        path.mkdir(mode=0o700, parents=True, exist_ok=True)
        if not os.access(path, os.W_OK | os.X_OK):
            raise PermissionError(f"dataset output directory is not writable: {path}")

    def output_paths(self) -> dict:
        return {
            "raw": str(self.collector.root),
            "default": str(self.default_root),
            "current": str(self.root),
        }

    def set_output_root(self, directory: str) -> dict:
        """Select a server directory for subsequent exports and keep previous archives visible."""
        if not isinstance(directory, str) or not directory.strip() or "\x00" in directory:
            raise ValueError("enter an absolute dataset output directory")
        with self._lock:
            self._reap()
            self._reconcile_batch()
            if self._closed:
                raise CaptureError("capture service is shutting down")
            if (
                self._process is not None
                or self._manual_queue
                or (self._batch and self._batch.get("target") is not None)
                or self.collector.status()["phase"] != "idle"
            ):
                raise CaptureError("finish recording and conversion before changing the output")
            root = self._validate_output_root(Path(directory.strip()))
            self._prepare_output_root(root)
            roots = list(dict.fromkeys([*self._output_roots, root]))
            atomic_json(self._output_path, {"current": str(root), "roots": list(map(str, roots))})
            self.root = root
            self._output_roots = roots
            return self.output_paths()

    def _restore_batch(self) -> dict | None:
        if not self._batch_path.exists() and not self._batch_path.is_symlink():
            return None
        value = _object(self.collector.root, self._batch_path.name)
        episodes = value.get("episodes")
        if (
            set(value) - {"target", "conversion_errors"}
            != {"id", "task", "episodes", "pending", "export_id", "sealed"}
            or type(value.get("sealed")) is not bool
            or not isinstance(value["id"], str)
            or not re.fullmatch(r"[0-9a-f]{32}", value["id"])
            or not isinstance(value["task"], str)
            or not 1 <= len(value["task"]) <= 160
            or not isinstance(episodes, list)
            or len(episodes) > MAX_EPISODES
            or not all(isinstance(i, str) and EPISODE_ID.fullmatch(i) for i in episodes)
            or len(set(episodes)) != len(episodes)
            or (
                value["pending"] is not None
                and (
                    not isinstance(value["pending"], str)
                    or not EPISODE_ID.fullmatch(value["pending"])
                )
            )
            or (
                value["export_id"] is not None
                and (
                    not isinstance(value["export_id"], str)
                    or not DATASET_ID.fullmatch(value["export_id"])
                )
            )
        ):
            raise ValueError("invalid dataset batch state")
        target = value.get("target")
        errors = value.get("conversion_errors", {})
        if target is not None and (
            type(target) is not int or not len(episodes) <= target <= MAX_EPISODES or target < 1
        ):
            raise ValueError("invalid dataset target")
        if not isinstance(errors, dict) or any(
            (key != "final" and key not in episodes) or not isinstance(reason, str)
            for key, reason in errors.items()
        ):
            raise ValueError("invalid dataset conversion failures")
        return value

    def _store_batch(self, batch: dict | None) -> None:
        if batch is None:
            self._batch_path.unlink(missing_ok=True)
        else:
            atomic_json(self._batch_path, batch)
        self._batch = batch
        self._start_auto_worker()

    def _reconcile_batch(self) -> None:
        batch = self._batch
        if batch is None:
            return
        queued = batch["export_id"]
        if queued is not None:
            if batch.get("target") is not None and self._auto_item == "final":
                return
            try:
                self._find_dataset(queued)
            except FileNotFoundError:
                running = self._process is not None and self._job["id"] == queued
                if not running:
                    self._store_batch({**batch, "export_id": None})
            else:
                self._store_batch(None)
                if batch.get("target") is not None:
                    shutil.rmtree(self._parts_root(batch), ignore_errors=True)
                    self._job.update(id=queued, state="complete", error=None)
            return
        pending = batch["pending"]
        if pending and self.collector.status()["phase"] == "idle":
            episodes = list(batch["episodes"])
            try:
                _, info = self._episode(pending)
            except (OSError, ValueError, KeyError, TypeError):
                pass  # Failed, incomplete, or deliberately discarded.
            else:
                if info["task"] == batch["task"] and pending not in episodes:
                    episodes.append(pending)
            sealed = batch["sealed"] or (
                batch.get("target") is not None and len(episodes) >= batch["target"]
            )
            self._store_batch({**batch, "episodes": episodes, "pending": None, "sealed": sealed})

    def _episode(self, identifier: str) -> tuple[Path, dict]:
        if not isinstance(identifier, str) or not EPISODE_ID.fullmatch(identifier):
            raise ValueError("invalid raw episode ID")
        root = self.collector.root / identifier
        if root.resolve() != root or not root.is_dir():
            raise ValueError("episode is not in the saved catalog")
        manifest = _object(root, "manifest.json")
        if (
            manifest.get("format") not in (FORMAT, FORMAT_MULTI)
            or manifest.get("result") != "complete"
            or manifest.get("simulated") is not self.collector.simulated
            or manifest.get("episode") != identifier
        ):
            raise ValueError("episode is incomplete or from a different capture mode")
        roles = camera_directories(manifest)
        rates = tuple(
            _object(root, str(path / "manifest.json"))["metadata"]["configuration"]["fps"]
            for path in roles.values()
        )
        task, frames = manifest.get("task"), manifest["report"]["matched_pairs"]
        if (
            not isinstance(task, str)
            or type(frames) is not int
            or not all(type(fps) is int and fps > 0 for fps in rates)
        ):
            raise ValueError("invalid episode metadata")
        item = {
            "id": identifier,
            "task": task,
            "frames": frames,
            "fps": min(rates),
            "simulated": self.collector.simulated,
        }
        if len(roles) > 1:
            item["cameras"] = len(roles)
        return root, item

    def _dataset(self, identifier: str, parent: Path | None = None) -> tuple[Path, dict]:
        if not isinstance(identifier, str) or not DATASET_ID.fullmatch(identifier):
            raise FileNotFoundError("dataset not found")
        root = (parent or self.root) / identifier
        archive = root / "dataset.zip"
        if archive.resolve() != archive or not archive.is_file():
            raise FileNotFoundError("dataset not found")
        try:
            fields = _object(root, "catalog.json")
            if (
                fields.get("id") != identifier
                or fields.get("simulated") is not self.collector.simulated
                or fields.get("archive_bytes") != archive.stat().st_size
                or not isinstance(fields.get("task"), str)
                or not isinstance(fields.get("episodes"), list)
                or not all(
                    isinstance(e, str) and EPISODE_ID.fullmatch(e) for e in fields["episodes"]
                )
                or type(fields.get("frames")) is not int
                or type(fields.get("fps")) is not int
            ):
                raise FileNotFoundError("dataset not found")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise FileNotFoundError("dataset not found") from exc
        return archive, fields

    def _find_dataset(self, identifier: str) -> tuple[Path, dict]:
        for parent in self._output_roots:
            try:
                return self._dataset(identifier, parent)
            except FileNotFoundError:
                continue
        raise FileNotFoundError("dataset not found")

    def _reap(self) -> None:
        if self._process is None:
            return
        code = self._process.poll()
        if code is None:
            return
        self._process = None
        work, self._work = self._work, None
        assert work is not None
        try:
            if code != 0:
                raise RuntimeError("conversion worker exited unsuccessfully")
            identifier = self._job["id"]
            self._dataset(identifier, work)
            final = self.root / identifier
            if final.exists() or final.is_symlink():
                raise FileExistsError("dataset output already exists")
            (work / identifier).rename(final)
        except (OSError, RuntimeError) as exc:
            detail = ""
            log = work / "export.log"
            try:
                with log.open("rb") as stream:
                    stream.seek(max(0, log.stat().st_size - 1000))
                    output = stream.read().decode(errors="replace").strip()
                    detail = output.splitlines()[-1][:400] if output else ""
            except OSError:
                pass
            self._job.update(state="failed", error=detail or str(exc))
        else:
            self._job.update(state="complete", error=None)
        finally:
            shutil.rmtree(work, ignore_errors=True)

    def _parts_root(self, batch: dict) -> Path:
        return self.root / f".capture-parts-{batch['id']}"

    def _progress(self, batch: dict) -> dict:
        errors = batch.get("conversion_errors", {})
        parts = self._parts_root(batch)
        complete = [item for item in batch["episodes"] if (parts / item / "part.json").is_file()]
        return {
            "target": batch["target"],
            "saved": len(batch["episodes"]),
            "converted": len(complete),
            "running": self._auto_item,
            "queued": sum(
                item not in complete and item not in errors and item != self._auto_item
                for item in batch["episodes"]
            ),
            "errors": dict(errors),
        }

    def retry_conversion(self, item: str) -> dict:
        """Requeue an errored part or the final package, without rerecording."""
        with self._lock:
            self._reconcile_batch()
            batch = self._batch
            if self._closed or batch is None or not isinstance(item, str):
                raise CaptureError("no failed conversion to retry")
            errors = dict(batch.get("conversion_errors", {}))
            if item not in errors:
                raise CaptureError("no failed conversion for that item")
            del errors[item]
            updated = {**batch, "conversion_errors": errors}
            self._store_batch(updated)
            return self._progress(updated)

    def _start_auto_worker(self) -> None:
        if (
            self.available
            and not self._closed
            and self._auto_thread is None
            and (
                self._manual_queue
                or (self._batch is not None and self._batch.get("target") is not None)
            )
        ):
            self._auto_thread = threading.Thread(
                target=self._auto_loop, name="capture-export", daemon=True
            )
            self._auto_thread.start()

    def _auto_loop(self) -> None:
        while not self._auto_stop.wait(0.25):
            with self._lock:
                try:
                    self._auto_tick()
                except (OSError, ValueError, RuntimeError) as exc:
                    self._job.update(state="failed", error=str(exc))
                    if self._auto_process is None:
                        # Keep acquisition available if the output filesystem is unavailable.
                        self._auto_item, self._auto_log = None, None

    def _auto_tick(self) -> None:
        self._reap()
        if self._process is not None:
            return
        batch = self._batch
        if self._auto_process is not None:
            assert batch is not None
            code = self._auto_process.poll()
            if code is None:
                return
            self._auto_process = None
            item, log = self._auto_item, self._auto_log
            self._auto_item, self._auto_log = None, None
            assert item is not None and log is not None
            if code == 0:
                if item == "final":
                    try:
                        self._find_dataset(batch["export_id"])
                    except FileNotFoundError:
                        code = 1
                elif not (self._parts_root(batch) / item / "part.json").is_file():
                    code = 1
            if code != 0:
                try:
                    with log.open("rb") as stream:
                        stream.seek(max(0, log.stat().st_size - 1024))
                        lines = stream.read().decode(errors="replace").strip().splitlines()
                except OSError:
                    lines = []
                errors = {
                    **batch.get("conversion_errors", {}),
                    item: lines[-1][-400:] if lines else "conversion failed",
                }
                batch = {**batch, "conversion_errors": errors}
                self._store_batch({**batch, "export_id": None} if item == "final" else batch)
            else:
                self._reconcile_batch()
            return

        self._reconcile_batch()
        if self._manual_queue:
            identifier, inputs = self._manual_queue.popleft()
            try:
                self._start_export(identifier, inputs)
            except OSError as exc:
                self._job = {"id": identifier, "state": "failed", "error": str(exc)}
            return
        batch = self._batch
        if batch is None or batch.get("target") is None:
            return
        parts = self._parts_root(batch)
        errors = batch.get("conversion_errors", {})
        outstanding = [
            item for item in batch["episodes"] if not (parts / item / "part.json").is_file()
        ]
        for item in outstanding:
            if item not in errors:
                try:
                    raw, _ = self._episode(item)
                    self._spawn_auto(batch, item, parts / item, [raw])
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    self._store_batch({**batch, "conversion_errors": {**errors, item: str(exc)}})
                return
        if batch["sealed"] and batch["episodes"] and not outstanding and "final" not in errors:
            stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S")
            identifier = f"dataset-{stamp}-{uuid4().hex[:12]}"
            queued = {**batch, "export_id": identifier}
            try:
                self._store_batch(queued)
                self._spawn_auto(
                    queued,
                    "final",
                    self.root / identifier,
                    [parts / item for item in batch["episodes"]],
                )
            except OSError as exc:
                self._store_batch({**batch, "conversion_errors": {**errors, "final": str(exc)}})

    def _spawn_auto(self, batch: dict, item: str, destination: Path, inputs: list[Path]) -> None:
        parts = self._parts_root(batch)
        parts.mkdir(mode=0o700, exist_ok=True)
        log = parts / f"{item}.log"
        cmd = [
            sys.executable,
            "-m",
            "franka_capture",
            "_finalize-batch-parts" if item == "final" else "_convert-batch-part",
            str(destination),
            "--min-free-bytes",
            str(self.collector.min_free_mb * 1_000_000),
            "--",
            *(str(path) for path in inputs),
        ]
        with log.open("wb") as stream:
            process = subprocess.Popen(
                cmd,
                stdout=stream,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                env=self._conversion_env(parts),
                start_new_session=True,
            )
        self._auto_process, self._auto_item, self._auto_log = process, item, log

    def catalog(self) -> dict:
        with self._lock:
            self._reap()
            self._reconcile_batch()
            episodes, finished = [], []
            for name in sorted(self.collector.root.iterdir(), reverse=True):
                if EPISODE_ID.fullmatch(name.name):
                    try:
                        episodes.append(self._episode(name.name)[1])
                    except (OSError, ValueError, KeyError, TypeError):
                        continue
            for parent in self._output_roots:
                try:
                    entries = list(parent.iterdir())
                except OSError:
                    continue
                for name in entries:
                    if not DATASET_ID.fullmatch(name.name):
                        continue
                    try:
                        fields = self._dataset(name.name, parent)[1]
                    except FileNotFoundError:
                        continue
                    finished.append({**fields, "directory": str(name)})
            finished.sort(key=lambda item: item["id"], reverse=True)
            return {
                "episodes": episodes,
                "datasets": finished,
                "job": dict(self._job),
                "export_queue": len(self._manual_queue),
                "paths": self.output_paths(),
                "available": self.available,
                "batch": (
                    {
                        **self._batch,
                        "episodes": list(self._batch["episodes"]),
                        "progress": (
                            self._progress(self._batch)
                            if self._batch.get("target") is not None
                            else None
                        ),
                    }
                    if self._batch
                    else None
                ),
            }

    def archive(self, identifier: str) -> Path:
        with self._lock:
            return self._find_dataset(identifier)[0]

    def start_recording(self, task: str, target: int | None = None) -> dict:
        with self._lock:
            if self._closed:
                raise CaptureError("capture service is shutting down")
            self._reap()
            self._reconcile_batch()
            if not isinstance(task, str) or not 1 <= len(task.strip()) <= 160:
                raise CaptureError("enter a task name (1–160 characters)")
            task = task.strip()
            if target is not None and (type(target) is not int or not 1 <= target <= MAX_EPISODES):
                raise ValueError("set a target of 1–200 episodes")
            if target is not None and not self.available:
                raise CaptureError("background conversion requires the export dependency extra")
            batch = self._batch
            if batch and batch["sealed"]:
                raise CaptureError("this dataset is closed; retry conversion before recording")
            if batch and batch["episodes"] and batch["task"] != task:
                raise CaptureError("finish the current dataset before changing its task name")
            if batch and len(batch["episodes"]) >= MAX_EPISODES:
                raise CaptureError("finish the current dataset: it already has 200 saved episodes")
            saved = len(batch["episodes"]) if batch and batch["task"] == task else 0
            previous_target = batch.get("target") if batch and batch["task"] == task else None
            if previous_target is not None and target not in (None, previous_target) and saved:
                raise CaptureError("finish this batch before changing its target")
            target = previous_target if target is None else target
            if target is not None and saved >= target:
                raise CaptureError("the target must exceed the number already saved")
            state = self.collector.start(task)
            ident = state.get("episode")
            if ident is not None and (
                not isinstance(ident, str) or not EPISODE_ID.fullmatch(ident)
            ):
                self.collector.finish("abort", reason="recorder returned an invalid episode ID")
                raise CaptureError("recorder returned an invalid episode ID")
            if batch is None or batch["task"] != task:
                batch = {
                    "id": uuid4().hex,
                    "task": task,
                    "episodes": [],
                    "export_id": None,
                    "sealed": False,
                }
            try:
                next_batch = {**batch, "pending": ident}
                if target is not None:
                    next_batch["target"] = target
                self._store_batch(next_batch)
            except OSError as exc:
                self.collector.finish("abort", reason="could not persist dataset batch")
                raise CaptureError(f"could not persist dataset batch: {exc}") from exc
            return state

    def finish_recording(self, operation: str) -> dict:
        with self._lock:
            if self._closed:
                raise CaptureError("capture service is shutting down")
            result = self.collector.finish(operation)
            self._reconcile_batch()
            return result

    def finish_dataset(self) -> dict:
        with self._lock:
            if self._closed:
                raise CaptureError("capture service is shutting down")
            self._reap()
            self._reconcile_batch()
            if self.collector.status()["phase"] != "idle":
                raise CaptureError("finish recording before ending the dataset")
            batch = self._batch
            if batch is None or not batch["episodes"]:
                raise CaptureError("at least one saved episode is required")
            if batch.get("target") is not None:
                self._store_batch({**batch, "sealed": True})
                return {"state": "queued"}
            return self.start(list(batch["episodes"]), _batch={**batch, "sealed": True})

    def start(self, identifiers: list[str], *, _batch: dict | None = None) -> dict:
        if (
            not isinstance(identifiers, list)
            or not 1 <= len(identifiers) <= MAX_EPISODES
            or not all(isinstance(i, str) for i in identifiers)
            or len(set(identifiers)) != len(identifiers)
        ):
            raise ValueError("select 1–200 distinct saved episodes")
        with self._lock:
            if self._closed:
                raise CaptureError("capture service is shutting down")
            self._reap()
            if not self.available:
                raise CaptureError("dataset conversion requires the export dependency extra")
            checked = [self._episode(i) for i in identifiers]
            if len({info["task"] for _, info in checked}) != 1:
                raise ValueError("select episodes from the same task")
            if len({info.get("cameras", 1) for _, info in checked}) != 1:
                raise ValueError("single- and dual-camera episodes cannot share one dataset")
            stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S")
            identifier = f"dataset-{stamp}-{uuid4().hex[:12]}"
            inputs = [path for path, _ in checked]
            if self._process is not None or self._auto_process is not None or self._manual_queue:
                if _batch is not None:
                    raise CaptureError("wait for dataset conversion before ending the legacy batch")
                self._manual_queue.append((identifier, inputs))
                self._start_auto_worker()
                return {"id": identifier, "state": "queued", "error": None}
            return self._start_export(identifier, inputs, _batch=_batch)

    def _start_export(
        self, identifier: str, inputs: list[Path], *, _batch: dict | None = None
    ) -> dict:
        work = Path(mkdtemp(prefix=f".{identifier}.", dir=self.root))
        cmd = [
            sys.executable,
            "-m",
            "franka_capture",
            "_export-bundle",
            str(work / identifier),
            "--min-free-bytes",
            str(self.collector.min_free_mb * 1_000_000),
            "--",
            *(str(path) for path in inputs),
        ]
        try:
            if _batch is not None:
                self._store_batch({**_batch, "export_id": identifier})
            with (work / "export.log").open("xb") as stream:
                self._process = subprocess.Popen(
                    cmd,
                    stdout=stream,
                    stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL,
                    env=self._conversion_env(work),
                    start_new_session=True,
                )
        except OSError:
            shutil.rmtree(work, ignore_errors=True)
            if _batch is not None:
                self._reconcile_batch()
            raise
        self._work = work
        self._job = {"id": identifier, "state": "running", "error": None}
        return dict(self._job)

    @staticmethod
    def _conversion_env(work: Path) -> dict[str, str]:
        return {
            **os.environ,
            "HF_HUB_OFFLINE": "1",
            "HF_DATASETS_OFFLINE": "1",
            "OPENBLAS_NUM_THREADS": "1",
            "OMP_NUM_THREADS": "1",
            "MKL_NUM_THREADS": "1",
            "TMPDIR": str(work),
            "HF_HOME": str(work / "hf"),
            "HF_DATASETS_CACHE": str(work / "hf" / "datasets"),
        }

    def close(self) -> None:
        self._auto_stop.set()
        with self._lock:
            self._closed = True
            for process in (self._process, self._auto_process):
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
            self._reap()
        if self._auto_thread is not None:
            self._auto_thread.join()
