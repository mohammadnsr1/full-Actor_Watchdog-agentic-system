"""events_executor.jsonl: what happened in an authoring session, beside the executor agent's
tool calls (mcp_calls_executor.jsonl, tools/agent_calls.py), as the WatchDog has
events_watchdog.jsonl beside mcp_calls_watchdog.jsonl.

One JSON object per line, in the WatchDog's envelope:

    {"seq": 7, "event_type": "episode_ended", "wall_time_iso": "...Z", "payload": {...}}

seq counts from 1 in this process (a gap means a lost line). Event types:

    session_started          condition, task, budget
    lab_action               a kit lab verb that changes the scene (reset_scene, set, restore, ...)
    kit_call_refused         a kit call the lab policy refused, and why
    robot_moved              move_robot
    evaluation_started       evaluation n, episodes, first seed, artifact hash
    episode_ended            one evaluation episode: outcome, stage, charged, wall time
    evaluation_ended         evaluation n, budget charged and left
    consultation_requested   the executor agent asked the WatchDog (request_id, topic, detail)
    consultation_received    the WatchDog's consultation reached the platform
    consultation_delivered   which consultations went out with which tool result
    work_submitted           submit_work: state, artifact hash
    session_ended            the platform server stopped

The platform server sets the path at start (PLATFORM_RECORD_DIR); without one, emit() does
nothing, so tests and stdio runs need no record dir.
"""

from __future__ import annotations

import json
import threading
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


def _utc() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f") + "Z"


class EventLog:
    def __init__(self, path: str | Path | None = None) -> None:
        self.path = Path(path) if path else None
        self._lock = threading.Lock()
        self._seq = 0

    def open(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def emit(self, event_type: str, **payload: Any) -> dict[str, Any] | None:
        """Append one event. Never raises: a failed log write must not change the session."""
        if self.path is None:
            return None
        try:
            with self._lock:
                self._seq += 1
                record = {"seq": self._seq, "event_type": event_type, "wall_time_iso": _utc(), "payload": payload}
                with self.path.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(record, default=str) + "\n")
            return record
        except Exception:  # noqa: BLE001
            return None


EVENTS = EventLog()
