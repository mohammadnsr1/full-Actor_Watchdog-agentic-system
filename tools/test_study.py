"""EB8 metrics and summary on a synthetic session."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import study_metrics as M  # noqa: E402
import study_summary as S  # noqa: E402


def _session(repo: Path, name: str, condition: str, outcomes: list[str]) -> Path:
    d = repo / "records" / "authoring" / name
    d.mkdir(parents=True)
    (d / "agent_config.json").write_text(json.dumps({"session": name, "condition": condition, "model": "m", "task": "t"}))
    eps = [{"episode_id": f"{name}-e{i}", "outcome": o, "charged": o != "invalid"} for i, o in enumerate(outcomes)]
    evals = [{"n": 1, "episodes": eps[:2], "completed": True, "artifact_sha256": "a", "ended_wall_time_iso": "2026-11-30T10:30:00Z"},
             {"n": 2, "episodes": eps[2:], "completed": True, "artifact_sha256": "b", "ended_wall_time_iso": "2026-11-30T11:00:00Z"}]
    (d / "session.json").write_text(json.dumps({"session": name, "started_wall_time_iso": "2026-11-30T10:00:00Z", "budget": 18,
                                                "evaluations": evals, "submitted": {"state": "done", "artifact_sha256": "b"},
                                                "lab": [{"verb": "move_robot"}]}))
    (d / "transcript.jsonl").write_text(json.dumps({"type": "assistant", "message": {"usage": {"input_tokens": 5}}}) + "\n" +
                                        json.dumps({"type": "result", "total_cost_usd": 1.5, "num_turns": 40, "duration_ms": 3600000,
                                                    "usage": {"input_tokens": 100, "output_tokens": 20}}) + "\n")
    (d / "mcp_calls_executor.jsonl").write_text("\n".join(json.dumps(x) for x in (
        {"server": "kit", "tool": "lab__resolve", "ok": True}, {"server": "kit", "tool": "run_python", "ok": False},
        {"server": "claude_code", "tool": "Read", "ok": True})) + "\n")
    ev = [("kit_call_refused", {"tool": "run_python"})]
    if condition == "consult":
        ev += [("consultation_requested", {"request_id": "r1"}), ("consultation_received", {"request_id": "r1"}),
               ("consultation_received", {"request_id": None})]
    (d / "events_executor.jsonl").write_text("\n".join(json.dumps({"seq": i + 1, "event_type": t, "payload": p})
                                                       for i, (t, p) in enumerate(ev)) + "\n")
    return d


def test_metrics_count_to_the_first_pass(tmp_path):
    d = _session(tmp_path, "s1", "consult", ["failure", "invalid", "failure", "success"])
    m = M.metrics(d, tmp_path)
    assert m["status"] == "passed" and m["episodes_to_first_pass"] == 3      # invalid not counted
    assert m["wall_s_to_first_pass"] == 3600.0 and m["episodes_charged"] == 3
    assert m["agent"]["cost_usd"] == 1.5 and m["agent"]["input_tokens"] == 100 and m["agent"]["source"] == "result"
    assert m["lab"]["kit_calls"] == 2 and m["lab"]["kit_refused"] == 1 and m["lab"]["move_robot"] == 1
    assert m["calls"] == {"total": 3, "by_server": {"kit": 2, "claude_code": 1}, "failed": 1}
    assert m["consultations"] == {"received": 2, "requested": 1, "requests_answered": 1}
    assert m["submitted"]["evaluated_as_submitted"]


def test_summary_groups_by_condition(tmp_path):
    _session(tmp_path, "a", "baseline", ["failure", "failure", "failure", "failure"])
    _session(tmp_path, "b", "consult", ["success", "failure"])
    s = S.summary(tmp_path)
    assert s["by_condition"]["baseline"]["passed"] == 0 and s["by_condition"]["consult"]["episodes_to_first_pass"] == [1]
    assert s["by_condition"]["baseline"]["episodes_to_first_pass"] == [None]
