"""Persist per-task trial goals and count finalized recordings."""

import json
import re
from pathlib import Path
from tempfile import NamedTemporaryFile
from unicodedata import normalize
from uuid import uuid4

SLUG = r"[^\W_]+(?:-[^\W_]+)*"
TRIAL_NAME = rf"{SLUG}__trial-([0-9]{{3,}})(?:-attempt-([0-9]{{2,}}))?(?:__{SLUG})?"
RUN_ID = re.compile(
    rf"(?:[0-9]{{8}}-[0-9]{{6}}-[0-9a-f]{{8}}|task-[0-9]+__{TRIAL_NAME})"
)
SCORED = {"成功", "失败"}
RESULTS = SCORED | {"提前终止"}


def _slug(text: str):
    return "-".join(re.findall(r"[a-z0-9]+", normalize("NFKC", text).casefold()))


def next_trial_name(output: Path, task: dict, trial_name: str):
    """Format the next folder for this task and preserve the entered name in metadata."""
    if not isinstance(trial_name, str):
        raise ValueError("自定义名称必须是文本")
    trial_name = trial_name.strip()
    if not re.fullmatch(r"[A-Za-z0-9 _-]*", trial_name):
        raise ValueError("自定义名称只能包含英文字母、数字、空格、连字符和下划线")
    custom = _slug(trial_name)
    if trial_name and not custom:
        raise ValueError("自定义名称至少要包含一个英文字母或数字")
    if len(custom) > 96:
        raise ValueError("自定义名称过长，请缩短后重试")

    prompt = _slug(task["prompt"])[:110].rstrip("-") or "prompt"
    task_prefix = f"task-{task['id']}__"
    pattern = re.compile(rf"{re.escape(task_prefix)}{TRIAL_NAME}")
    attempts = {}
    number = 1
    for directory in output.iterdir():
        match = pattern.fullmatch(directory.name)
        if not match or not directory.is_dir():
            continue
        previous_number, previous_attempt = int(match[1]), int(match[2] or 1)
        attempts[previous_number] = max(attempts.get(previous_number, 0), previous_attempt)
        result = directory / "result.json"
        if result.is_file() and json.loads(result.read_text())["label"] in SCORED:
            number = max(number, previous_number + 1)
    attempt = attempts.get(number, 0) + 1
    run_id = f"{task_prefix}{prompt}__trial-{number:03d}"
    if attempt > 1:
        run_id += f"-attempt-{attempt:02d}"
    if custom:
        run_id += f"__{custom}"
    return run_id, number, attempt, trial_name


def write_json(path: Path, value: dict):
    """Replace a record atomically so the status endpoint only reads complete JSON."""
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.close()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)


class TrialSeries:
    """Store one current goal for each task, backed by the existing trial directories."""

    def __init__(self, output: Path):
        self.output = output
        self.plans = output / ".series"

    def status(self, task_id: int):
        plan = self.plans / f"{task_id}.json"
        if not plan.is_file():
            return None
        series = json.loads(plan.read_text())
        counts = {"成功": 0, "失败": 0}
        pending = None
        pending_complete = None
        for path in sorted(self.output.glob("*/run.json")):
            record = json.loads(path.read_text())
            if record.get("series_id") != series["id"]:
                continue
            result = path.with_name("result.json")
            if not result.is_file():
                pending = path.parent.name
                pending_complete = record.get("recording_complete", True)
                continue
            label = json.loads(result.read_text())["label"]
            if label in SCORED:
                counts[label] += 1
        return {
            **series, "successes": counts["成功"], "failures": counts["失败"],
            "completed": sum(counts.values()), "pending_run": pending, "pending_complete": pending_complete,
        }

    def configure(self, task_id: int, goal: int, new: bool):
        if type(goal) is not int or goal < 1:
            raise ValueError("目标次数必须是正整数")
        current = self.status(task_id)
        if current:
            if new and (current["pending_run"] or current["completed"] < current["goal"]):
                raise RuntimeError("请先完成当前这组试验")
            if not new and goal < current["completed"] + bool(current["pending_run"]):
                raise ValueError("目标次数不能排除已完成或待标记的记录")
        plan_id = uuid4().hex if new or current is None else current["id"]
        self.plans.mkdir(parents=True, exist_ok=True)
        write_json(self.plans / f"{task_id}.json", {"id": plan_id, "goal": goal})

    def for_run(self, task_id: int, expected: str | None):
        series = self.status(task_id)
        if expected is not None and (series is None or series["id"] != expected):
            raise RuntimeError("当前试验计划已更新，请刷新任务进度")
        if series:
            if series["pending_run"]:
                raise RuntimeError("请先标记上一条记录")
            if series["completed"] >= series["goal"]:
                raise RuntimeError("本组试验已完成")
            return series["id"]
        return None

    def record_result(self, run_id: str, result: dict):
        directory = self.output / run_id
        summary = directory / "run.json"
        if not summary.is_file():
            raise RuntimeError("请等待本次运行保存完成")
        if result["label"] in SCORED and not json.loads(summary.read_text()).get("recording_complete", True):
            raise RuntimeError("本轮录像未完整保存，只能跳过")
        path = directory / "result.json"
        if path.is_file():
            if json.loads(path.read_text())["label"] != result["label"]:
                raise RuntimeError("这条记录已有结果")
            return
        write_json(path, result)
