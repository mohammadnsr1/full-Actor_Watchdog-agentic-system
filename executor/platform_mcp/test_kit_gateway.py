"""The kit gateway's lab policy (pure)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kit_gateway as G  # noqa: E402


def test_code_policy():
    ok = "import omni.usd\nstage = omni.usd.get_context().get_stage()\nresult = str(stage.GetPrimAtPath('/World/u_brown'))"
    assert G.code_refusal(ok) is None
    for bad in ("open('/home/mohammad/x')", "import os; os.environ['K']", "import subprocess",
                f"open('{G.REPO}/config/requirements/fmb_assembly_2.yaml')", "omni.usd.get_context().save_stage()",
                "exec('x')", "__import__('os')", "open('records/x')"):
        assert G.code_refusal(bad), bad


def test_file_policy():
    assert G.path_refusal("/tmp/lab/a.png") is None
    assert G.path_refusal(str(G.REPO / "records/lab/captures/x.png")) is None
    for bad in ("/tmp/x", str(G.REPO / "config/requirements/fmb_assembly_2.yaml"), "/tmp/lab/../x",
                str(G.REPO / "records/lab/../authoring/s/session.json")):
        assert G.path_refusal(bad), bad


def test_hook_refuses_and_records_events(tmp_path):
    import json

    from session_events import EVENTS

    EVENTS.open(tmp_path / "events_executor.jsonl")
    try:
        hook = G.policy()
        assert hook("run_python", {"code": "import subprocess"})
        assert hook("lab.resolve", {"ref": "tcp"}) is None                 # a read: no event
        assert hook("lab.reset_scene", {"seed": 0}) is None                # a scene change: lab_action
        ev = [json.loads(x) for x in (tmp_path / "events_executor.jsonl").read_text().splitlines()]
    finally:
        EVENTS.path = None
    assert [e["event_type"] for e in ev] == ["kit_call_refused", "lab_action"]
    assert ev[1]["payload"] == {"verb": "lab.reset_scene", "params": {"seed": 0}} and ev[0]["seq"] + 1 == ev[1]["seq"]


def test_bridge_results_carry_notes_once(tmp_path, monkeypatch):
    import os

    import pytest

    if not os.path.isdir(os.path.expanduser("~/omni-kit-mcp/kit_mcp")):
        pytest.skip("omni-kit-mcp checkout not present")
    pytest.importorskip("mcp")
    from consult import Board

    board = Board()
    board.enabled = True
    G.build(board, "127.0.0.1", 59099)
    import kit_mcp.server as K

    class FakeClient:
        def call(self, name, params):
            return {"tool": name, "params": params}

    monkeypatch.setattr(K, "get_client", lambda: FakeClient())
    board.add("u_brown", "play is 1.4 mm", "", "r1", "t")
    first = K._tool_implementation("lab.resolve", {"ref": "tcp"})
    assert '"tool": "lab.resolve"' in first and "watchdog_notes" in first and "play is 1.4 mm" in first
    assert "watchdog_notes" not in K._tool_implementation("lab.resolve", {"ref": "tcp"})
    refused = K._tool_implementation("run_python", {"code": "import subprocess"})
    assert refused.startswith("Error: refused by the lab policy")
