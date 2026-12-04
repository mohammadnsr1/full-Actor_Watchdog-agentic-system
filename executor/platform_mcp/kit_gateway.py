"""The `kit` MCP server for the baseline agent (EB7 / EXECUTOR_BASELINE section 5), host side.

It is omni-kit-mcp's own gateway (kit_mcp.server: the bridge's `lab.*` tools as `lab__*`, plus
run_python and the file builtins), served over loopback HTTP from the platform process, with:

    policy     run_python refused when its code names the host's private places or reaches for a
               shell, files only under the lab's own folders (records/lab/, /tmp/lab/). A denylist:
               the record is the real control. Every call is in mcp_calls_executor.jsonl (from the
               transcript, tools/agent_calls.py); refusals and the lab verbs that change the scene
               are also events (events_executor.jsonl: kit_call_refused, lab_action).
    notes      the WatchDog's undelivered consultations appended to every result (consult
               condition), from the same Board as the platform tools, so each arrives once.

Started by executor/platform_mcp/server.py --kit-http HOST:PORT.
"""

from __future__ import annotations

import json
import os
import re
import sys
from pathlib import Path
from typing import Any

REPO = Path(__file__).resolve().parents[2]
LAB_FILE_ROOTS = (str(REPO / "records" / "lab") + "/", "/tmp/lab/")
# Code that names these is refused (case-insensitive substrings or patterns).
DENY_IN_CODE = (
    str(REPO), "/home/", "~/", "records", "requirements", "placements", "watchdog", "agents/",
    "model_registry", "executor/workspace", "cell.lock", "environ", "getenv", "subprocess",
    "os.system", "os.popen", "pty.", "socket", "shutil.rmtree", "save_stage", "saveas", "save(",
)
FILE_TOOLS = ("put_file", "get_file", "stat_file")
# lab verbs that only read: every other lab.* verb changes the scene and is a lab_action event
LAB_READS = ("lab.resolve", "lab.contacts_read", "lab.robot_health", "lab.verify_assembly", "lab.camera_view",
             "lab.events_poll")


def code_refusal(code: str) -> str | None:
    low = code.lower()
    hits = [w for w in DENY_IN_CODE if w.lower() in low]
    if re.search(r"\b__import__\b|\bexec\s*\(|\beval\s*\(", code):
        hits.append("dynamic import / exec / eval")
    if hits:
        return ("Error: refused by the lab policy (run_python may not reach host files, the environment, "
                f"shells or stage saving): {hits[:6]}. Use the lab__* verbs; files under /tmp/lab/ are yours.")
    return None


def path_refusal(path: str) -> str | None:
    p = os.path.normpath(str(path))
    if not any((p + "/").startswith(root) for root in LAB_FILE_ROOTS):
        return f"Error: refused by the lab policy: files only under {list(LAB_FILE_ROOTS)} (got {path!r})"
    return None


def policy():
    """The pre-dispatch hook: refuse or pass; refusals and scene changes are events."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from session_events import EVENTS

    def hook(canonical: str, params: dict[str, Any]) -> str | None:
        refusal = None
        if canonical == "run_python":
            refusal = code_refusal(str(params.get("code", "")))
        elif canonical in FILE_TOOLS:
            refusal = path_refusal(str(params.get("path", "")))
        shown = {k: (v if k != "content_b64" else f"<{len(str(v))} b64 chars>") for k, v in params.items()}
        if refusal:
            EVENTS.emit("kit_call_refused", tool=canonical, reason=refusal, params=shown)
        elif canonical.startswith("lab.") and canonical not in LAB_READS:
            EVENTS.emit("lab_action", verb=canonical, params=shown)
        return refusal

    return hook


def build(board: Any, host: str, port: int) -> Any:
    """kit_mcp.server's FastMCP app, policy and notes installed, set to serve on host:port."""
    kit_path = os.path.expanduser(os.environ.get("KIT_MCP_PATH", "~/omni-kit-mcp"))
    if kit_path not in sys.path:
        sys.path.insert(0, kit_path)
    os.environ.setdefault("KIT_MCP_NAMESPACE", "lab")
    import kit_mcp.server as K

    original = K._tool_implementation

    lab_layout = os.environ.get("KIT_LAB_LAYOUT", "").strip()     # the session task's layout (run_baseline.sh)

    def with_notes(canonical: str, params: dict[str, Any]) -> str:
        if canonical == "lab.reset_scene" and lab_layout and not params.get("layout"):
            params = {**params, "layout": lab_layout}
        out = original(canonical, params)
        notes = board.undelivered("kit." + canonical) if board.enabled else []
        return out + ("\n\nwatchdog_notes: " + json.dumps(notes, indent=2) if notes else "")

    K._tool_implementation = with_notes          # captured by every tool built at discovery
    K.register_pre_dispatch_hook(policy())
    K.mcp.settings.host, K.mcp.settings.port = host, int(port)
    return K.mcp
