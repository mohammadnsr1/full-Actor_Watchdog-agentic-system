"""tools/agent_calls.py: a stream-json transcript to WatchDog-format call lines."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import agent_calls as A  # noqa: E402


def _lines():
    use = lambda i, name, inp, t: {"type": "assistant", "timestamp": t, "message": {"content": [  # noqa: E731
        {"type": "tool_use", "id": i, "name": name, "input": inp}]}}
    res = lambda i, content, t, err=False: {"type": "user", "timestamp": t, "message": {"content": [  # noqa: E731
        {"type": "tool_result", "tool_use_id": i, "content": content, "is_error": err}]}}
    notes = [{"index": 0, "text": "u_brown sits 4 mm off its seat"}]
    return [
        {"type": "system", "subtype": "thinking_tokens"},
        use("a", "Read", {"file_path": "/data/x"}, "2026-11-30T10:00:00.000Z"),
        res("a", "1\tline", "2026-11-30T10:00:00.250Z"),
        use("b", "mcp__kit__lab__reset_scene", {"seed": 0}, "2026-11-30T10:00:01.000Z"),
        res("b", [{"type": "text", "text": json.dumps({"result": json.dumps({"ok": True, "changed": 4})})
                   + "\n\nwatchdog_notes: " + json.dumps(notes)}], "2026-11-30T10:00:03.000Z"),
        use("c", "mcp__platform__evaluate_planner", {"episodes": 1}, "2026-11-30T10:00:04.000Z"),
        res("c", [{"type": "text", "text": json.dumps({"error": "budget", "watchdog_notes": notes})}], "2026-11-30T10:00:04.500Z"),
        use("d", "Write", {"file_path": "/app/x.py", "content": "x" * 5000}, "2026-11-30T10:00:05.000Z"),
    ]


def test_calls_pair_and_shape(tmp_path):
    t = tmp_path / "transcript.jsonl"
    t.write_text("\n".join(json.dumps(x) for x in _lines()) + "\n")
    out = tmp_path / "calls.jsonl"
    assert A.run(t, out) == 4
    c = [json.loads(x) for x in out.read_text().splitlines()]
    assert [(x["server"], x["tool"], x["ok"]) for x in c] == [
        ("claude_code", "Read", True), ("kit", "lab__reset_scene", True), ("platform", "evaluate_planner", False),
        ("claude_code", "Write", None)]
    assert c[0]["elapsed_sec"] == 0.25 and c[1]["elapsed_sec"] == 2.0
    assert c[1]["result"] == {"ok": True, "changed": 4} and c[1]["watchdog_notes"][0]["index"] == 0
    assert c[2]["result"] == {"error": "budget"} and c[2]["watchdog_notes"]
    assert "[cut: 3000 more chars]" in c[3]["arguments"]["content"] and c[3]["result"]["_no_result"]
    assert set(c[0]) >= {"wall_time_iso", "server", "tool", "arguments", "elapsed_sec", "ok", "result"}


def test_follow_until_the_pid_exits(tmp_path):
    t = tmp_path / "transcript.jsonl"
    out = tmp_path / "calls.jsonl"
    sleeper = subprocess.Popen(["sleep", "3"])
    p = subprocess.Popen([sys.executable, str(Path(A.__file__)), str(t), str(out), "--follow", "--while-pid", str(sleeper.pid)])
    lines = _lines()[:5]
    with t.open("w") as f:
        for x in lines:
            f.write(json.dumps(x) + "\n")
            f.flush()
            time.sleep(0.1)
    time.sleep(1.0)
    assert len(out.read_text().splitlines()) == 2                     # live, before the session ends
    sleeper.wait()
    assert p.wait(timeout=10) == 0
    assert os.path.getsize(out) > 0
