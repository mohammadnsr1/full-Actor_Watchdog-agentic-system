#!/usr/bin/env python3
"""An agent's tool calls, one line each, from its Claude Code transcript (stream-json), in the
WatchDog's call-log format (mcp_calls_watchdog.jsonl), so the executor agent's session reads
like the WatchDog's:

    {"wall_time_iso": ..., "server": "kit", "tool": "lab__reset_scene", "arguments": {...},
     "elapsed_sec": 0.84, "ok": true, "result": {...}, "tool_use_id": "toolu_..."}

server is the MCP server (kit, platform) or "claude_code" for Claude Code's own tools (Bash,
Read, Write, Edit, ...). ok is false when the tool reported an error (is_error, or a dict result
with "error" or ok: false). Strings over 2000 characters are cut (marked with the cut size);
a result still over 16 KiB is replaced by its shape, as the WatchDog's log does. A result
that carried WatchDog consultations has them under "watchdog_notes". The transcript keeps
everything whole.

    python3 tools/agent_calls.py <transcript.jsonl> <out.jsonl>                  # once, after a run
    python3 tools/agent_calls.py <transcript.jsonl> <out.jsonl> --follow --while-pid PID
        # live: follows the transcript as it grows until PID exits (runner/run_baseline.sh),
        # then writes what is left and stops. SIGTERM does the same.

Watch it:  tail -f <out.jsonl> | jq -c '{t: .wall_time_iso[11:19], server, tool, ok, s: .elapsed_sec}'
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

MAX_STR = 2000
MAX_RESULT_BYTES = 16384
NOTES_MARK = "\n\nwatchdog_notes: "


def _now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def _ts(iso: str | None) -> float | None:
    try:
        return datetime.fromisoformat(str(iso).replace("Z", "+00:00")).timestamp()
    except (TypeError, ValueError):
        return None


def _cut(v: Any, depth: int = 0) -> Any:
    if isinstance(v, str):
        return v if len(v) <= MAX_STR else v[:MAX_STR] + f" …[cut: {len(v) - MAX_STR} more chars]"
    if depth > 8:
        return "<max-depth>"
    if isinstance(v, dict):
        return {str(k): _cut(x, depth + 1) for k, x in v.items()}
    if isinstance(v, list):
        return [_cut(x, depth + 1) for x in v]
    return v


def _split_name(name: str) -> tuple[str, str]:
    if name.startswith("mcp__"):
        server, _, tool = name[5:].partition("__")
        return server, tool
    return "claude_code", name


def _result(content: Any) -> tuple[Any, Any]:
    """(result, watchdog_notes) from a tool_result's content."""
    if isinstance(content, list):
        texts = [c.get("text", "") for c in content if isinstance(c, dict) and c.get("type") == "text"]
        others = [f"<{c.get('type')}>" for c in content if isinstance(c, dict) and c.get("type") != "text"]
        text = "\n".join(texts) + ("\n" + " ".join(others) if others else "")
    else:
        text = "" if content is None else str(content)
    notes = None
    if NOTES_MARK in text:                       # the kit gateway appends notes to its text result
        text, _, tail = text.partition(NOTES_MARK)
        try:
            notes = json.loads(tail)
        except ValueError:
            notes = tail
    try:
        value = json.loads(text)
    except ValueError:
        value = text
    if isinstance(value, dict) and set(value) == {"result"} and isinstance(value["result"], str):
        try:                                     # the kit gateway wraps the bridge's JSON as text
            value = json.loads(value["result"])
        except ValueError:
            value = value["result"]
    if isinstance(value, dict) and "watchdog_notes" in value:   # the platform adds them to its dict
        notes = value.pop("watchdog_notes")
    return value, notes


def _bounded(result: Any) -> Any:
    result = _cut(result)
    encoded = json.dumps(result, default=str)
    if len(encoded) <= MAX_RESULT_BYTES:
        return result
    return {"_result_truncated": True, "_result_bytes": len(encoded),
            "_result_keys": sorted(result)[:40] if isinstance(result, dict) else None,
            "ok": result.get("ok") if isinstance(result, dict) else None}


class Calls:
    """Pairs each tool_use with its tool_result; emit() gets one finished record at a time."""

    def __init__(self, emit) -> None:
        self.emit = emit
        self.pending: dict[str, dict[str, Any]] = {}

    def line(self, raw: str) -> None:
        try:
            m = json.loads(raw)
        except ValueError:
            return
        kind = m.get("type")
        msg = m.get("message") or {}
        content = msg.get("content") if isinstance(msg.get("content"), list) else []
        stamp = m.get("timestamp") or _now_iso()
        if kind == "assistant":
            for c in content:
                if c.get("type") == "tool_use":
                    server, tool = _split_name(str(c.get("name")))
                    rec = {"wall_time_iso": stamp, "server": server, "tool": tool, "arguments": _cut(c.get("input") or {})}
                    if m.get("parent_tool_use_id"):
                        rec["parent_tool_use_id"] = m["parent_tool_use_id"]
                    self.pending[c.get("id")] = rec
        elif kind == "user":
            for c in content:
                if c.get("type") != "tool_result":
                    continue
                rec = self.pending.pop(c.get("tool_use_id"), None)
                if rec is None:
                    continue
                t0, t1 = _ts(rec["wall_time_iso"]), _ts(stamp)
                value, notes = _result(c.get("content"))
                failed = bool(c.get("is_error")) or (isinstance(value, dict) and ("error" in value or value.get("ok") is False))
                out = {**rec, "elapsed_sec": round(t1 - t0, 3) if (t0 is not None and t1 is not None) else None,
                       "ok": not failed, "result": _bounded(value)}
                if notes:
                    out["watchdog_notes"] = notes
                out["tool_use_id"] = c.get("tool_use_id")
                self.emit(out)

    def flush(self) -> None:
        """Calls that never got a result (the session was stopped mid-call)."""
        for tid, rec in list(self.pending.items()):
            self.emit({**rec, "elapsed_sec": None, "ok": None, "result": {"_no_result": "the session ended before the call returned"},
                       "tool_use_id": tid})
        self.pending.clear()


def _alive(pid: int | None) -> bool:
    if not pid:
        return True
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def run(transcript: Path, out: Path, follow: bool = False, while_pid: int | None = None) -> int:
    out.parent.mkdir(parents=True, exist_ok=True)
    n = 0
    with out.open("w" if not follow else "a", encoding="utf-8") as fo:
        def emit(rec: dict[str, Any]) -> None:
            nonlocal n
            fo.write(json.dumps(rec, default=str) + "\n")
            fo.flush()
            n += 1

        calls = Calls(emit)
        if not follow:
            for raw in transcript.read_text(errors="replace").splitlines():
                calls.line(raw)
            calls.flush()
            return n
        stop = {"now": False}
        signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
        signal.signal(signal.SIGINT, signal.SIG_IGN)       # the launcher stops it, not the terminal
        while not transcript.exists() and _alive(while_pid) and not stop["now"]:
            time.sleep(0.5)
        if not transcript.exists():
            return n
        buf = ""
        with transcript.open("r", encoding="utf-8", errors="replace") as fi:
            while True:
                chunk = fi.read()
                if chunk:
                    buf += chunk
                    *lines, buf = buf.split("\n")
                    for raw in lines:
                        calls.line(raw)
                    continue
                if stop["now"] or not _alive(while_pid):
                    if buf.strip():
                        calls.line(buf)
                    calls.flush()
                    return n
                time.sleep(0.5)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("transcript", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--follow", action="store_true")
    ap.add_argument("--while-pid", type=int)
    a = ap.parse_args()
    if not a.follow and not a.transcript.is_file():
        print(f"{a.transcript} missing", file=sys.stderr)
        return 2
    n = run(a.transcript, a.out, a.follow, a.while_pid)
    if not a.follow:
        print(f"{n} calls -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
