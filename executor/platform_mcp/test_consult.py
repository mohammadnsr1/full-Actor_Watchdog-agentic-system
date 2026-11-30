"""The consultation board's bookkeeping, off ROS."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from consult import Board  # noqa: E402


def test_notes_are_delivered_once_and_only_when_enabled():
    b = Board()
    b.add("u_brown", "slot play is 1.4 mm", '{"play_m": 0.0014}', "r1", "t1")
    assert b.attach_notes({"ok": True}) == {"ok": True}                 # baseline: no notes
    b.enabled = True
    r = b.attach_notes({"ok": True})
    assert r["watchdog_notes"][0]["request_id"] == "r1" and r["watchdog_notes"][0]["measurements"] == {"play_m": 0.0014}
    assert "watchdog_notes" not in b.attach_notes({"ok": True})          # delivered once
    b.add("", "second", "", "", "t2")
    assert [n["text"] for n in b.since(0)] == ["slot play is 1.4 mm", "second"]
    assert b.attach_notes(["not a dict"]) == ["not a dict"]
    assert b.request("t", "d")["error"]                                   # not attached to ROS
