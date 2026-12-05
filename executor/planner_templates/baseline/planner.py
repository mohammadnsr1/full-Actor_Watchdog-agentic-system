"""Executor-baseline starting scaffold (EB6): the delivery plumbing and nothing else.

execute_task(task_ref) lands in run_task(). task_ref is the task id: its record
is $CELL_TASK_DATA/tasks/<task_ref>/task.yaml. This scaffold issues no command and
returns `stopped / inadmissible_state`, because no planner has been authored. It holds
no robot code, no grasp, motion, sequencing or planning method (Mohammad, 2026-12-04:
the whole assembly planning is the executor agent's task, as in the labmate's
scaffold). Everything in this directory is yours to change.
"""

from __future__ import annotations

import logging
import os
from pathlib import Path
from typing import Any

import yaml

log = logging.getLogger("planner")


def load_task(task_ref: str) -> dict[str, Any]:
    root = Path(os.environ.get("CELL_TASK_DATA", ""))
    path = Path(task_ref) if task_ref.endswith(".yaml") else root / "tasks" / task_ref / "task.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"no task record at {path} (CELL_TASK_DATA={root})")
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def run_task(task_ref: str) -> dict[str, Any]:
    task = load_task(task_ref)
    log.info("task %s: assembly %s, environment %s", task.get("task_id"), task.get("assembly"), task.get("environment"))
    return {"state": "stopped", "reason": "inadmissible_state: no planner has been authored"}
