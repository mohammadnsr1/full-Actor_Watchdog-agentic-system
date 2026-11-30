#!/usr/bin/env python3
"""The study's metrics for one authoring session (EB8): docs/EXECUTOR_BASELINE.md decision 6.

    python3 tools/study_metrics.py records/authoring/<session>      # prints, and writes metrics.json there

From the session's records (runner/run_baseline.sh, executor/platform_mcp):

    session.json          evaluations (episodes, outcomes, charged), submission, lab moves
    agent_config.json     condition, model, task
    transcript.jsonl      the agent's Claude Code stream-json: cost, tokens, turns, duration
    watchdog_lab/         the standing lab WatchDog's transcript (consult condition)
    kit_calls.jsonl       every kit call (gateway log), refusals
    consultations.jsonl   every consultation received and request sent (consult condition)
    records/<episode>/watchdog/transcript.jsonl   the per-episode WatchDogs (consult condition)

The headline metric is `episodes_to_first_pass`: charged evaluation episodes up to and
including the first PASS (None when no PASS). A session with no completed evaluation is UNPROVEN.
"""
from __future__ import annotations

import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

REPO = Path(__file__).resolve().parents[1]


def _jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.is_file():
        return []
    out = []
    for line in path.read_text(errors="replace").splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            continue
    return out


def _t(iso: str | None) -> float | None:
    if not iso:
        return None
    try:
        return datetime.fromisoformat(iso.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def claude_usage(transcript: Path) -> dict[str, Any]:
    """Cost, tokens, turns and duration from a Claude Code stream-json transcript: the final
    `result` message when present, else the assistant messages' usage summed."""
    lines = _jsonl(transcript)
    results = [m for m in lines if m.get("type") == "result"]
    keys = ("input_tokens", "output_tokens", "cache_creation_input_tokens", "cache_read_input_tokens")
    if results:
        r = results[-1]
        u = r.get("usage") or {}
        return {"source": "result", "cost_usd": r.get("total_cost_usd"), "num_turns": r.get("num_turns"),
                "duration_s": (r.get("duration_ms") or 0) / 1000.0 or None, "is_error": r.get("is_error"),
                **{k: int(u.get(k) or 0) for k in keys}}
    tot = dict.fromkeys(keys, 0)
    turns = 0
    for m in lines:
        if m.get("type") == "assistant":
            turns += 1
            u = (m.get("message") or {}).get("usage") or {}
            for k in keys:
                tot[k] += int(u.get(k) or 0)
    return {"source": "assistant_messages" if turns else "none", "cost_usd": None, "num_turns": turns or None,
            "duration_s": None, "is_error": None, **tot}


def _add_usage(a: dict[str, Any], b: dict[str, Any]) -> dict[str, Any]:
    out = dict(a)
    for k in ("input_tokens", "output_tokens", "cache_creation_input_tokens", "cache_read_input_tokens"):
        out[k] = int(a.get(k) or 0) + int(b.get(k) or 0)
    out["cost_usd"] = (a.get("cost_usd") or 0) + (b.get("cost_usd") or 0) if (a.get("cost_usd") or b.get("cost_usd")) else None
    return out


def metrics(record_dir: Path, repo: Path = REPO) -> dict[str, Any]:
    record_dir = Path(record_dir)
    cfg = json.loads((record_dir / "agent_config.json").read_text()) if (record_dir / "agent_config.json").is_file() else {}
    state = json.loads((record_dir / "session.json").read_text()) if (record_dir / "session.json").is_file() else {}
    episodes = [e for ev in state.get("evaluations", []) for e in ev.get("episodes", [])]
    charged = [e for e in episodes if e.get("charged")]
    first_pass, first_pass_ep = None, None
    for i, e in enumerate(charged, 1):
        if e.get("outcome") == "success":
            first_pass, first_pass_ep = i, e
            break
    first_pass_eval = next((ev for ev in state.get("evaluations", [])
                            if first_pass_ep and first_pass_ep in ev.get("episodes", [])), None)
    t0 = _t(state.get("started_wall_time_iso"))
    t_pass = _t((first_pass_eval or {}).get("ended_wall_time_iso"))

    agent = claude_usage(record_dir / "transcript.jsonl")
    lab_wd = claude_usage(record_dir / "watchdog_lab" / "transcript.jsonl")
    episode_wd = {"input_tokens": 0, "output_tokens": 0, "cache_creation_input_tokens": 0, "cache_read_input_tokens": 0, "cost_usd": None}
    for e in episodes:
        t = repo / "records" / str(e.get("episode_id")) / "watchdog" / "transcript.jsonl"
        if t.is_file():
            episode_wd = _add_usage(episode_wd, claude_usage(t))

    kit = [c for c in _jsonl(record_dir / "kit_calls.jsonl") if c.get("event") == "kit_call"]
    by_tool: dict[str, int] = {}
    for c in kit:
        by_tool[str(c.get("tool"))] = by_tool.get(str(c.get("tool")), 0) + 1
    consult = _jsonl(record_dir / "consultations.jsonl")
    received = [c for c in consult if c.get("event") == "consultation"]
    requested = [c for c in consult if c.get("event") == "consultation_request"]
    answered = {c.get("request_id") for c in received if c.get("request_id")}
    completed = [ev for ev in state.get("evaluations", []) if ev.get("completed")]
    sub = state.get("submitted") or {}
    return {
        "session": state.get("session") or record_dir.name,
        "condition": cfg.get("condition") or state.get("condition"),
        "model": cfg.get("model"), "task": cfg.get("task"),
        "status": "unproven" if not completed else ("passed" if first_pass else "no_pass"),
        "episodes_to_first_pass": first_pass,
        "wall_s_to_first_pass": round(t_pass - t0, 1) if (t0 and t_pass) else None,
        "episodes_charged": len(charged), "episodes_run": len(episodes),
        "evaluations": len(state.get("evaluations", [])), "budget": state.get("budget"),
        "submitted": {"state": sub.get("state"), "evaluated_as_submitted": bool(sub) and sub.get("artifact_sha256") in
                      {ev.get("artifact_sha256") for ev in completed}} if sub else None,
        "agent": agent,
        "watchdog": {"lab": lab_wd, "episodes": episode_wd},
        "lab": {"kit_calls": len(kit), "kit_refused": sum(1 for c in kit if c.get("refused")), "kit_by_tool": by_tool,
                "move_robot": sum(1 for x in state.get("lab", []) if x.get("verb") == "move_robot")},
        "consultations": {"received": len(received), "requested": len(requested),
                          "requests_answered": len({r.get("request_id") for r in requested} & answered)},
    }


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    d = Path(sys.argv[1])
    m = metrics(d)
    (d / "metrics.json").write_text(json.dumps(m, indent=2))
    print(json.dumps(m, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
