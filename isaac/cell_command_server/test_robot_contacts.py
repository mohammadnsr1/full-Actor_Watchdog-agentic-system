"""The robot-body tracker as server.py builds it: PadContactTracker on robot bodies, no pad face,
fed only the reports that are not robot-on-robot."""
from isaac.cell_command_server import contacts as C

ROOT = "/World/ur5e/"


def _external(reports):
    return [r for r in reports if not (r["body0"].startswith(ROOT) and r["body1"].startswith(ROOT))]


def test_robot_body_hits_are_found_and_lost_self_contacts_ignored():
    t = C.PadContactTracker([C.Pad("/World/ur5e/forearm_link"), C.Pad("/World/ur5e/wrist_3_link")], None, lambda f, p: p)
    reports = [
        {"body0": "/World/ur5e/forearm_link", "body1": "/World/ur5e/wrist_3_link", "collider0": "a", "collider1": "b",
         "event": "found", "points": [[0, 0, 0]], "impulse": 1.0},
        {"body0": "/World/base1", "body1": "/World/ur5e/wrist_3_link", "collider0": "c", "collider1": "d",
         "event": "found", "points": [[0.1, 0, 0]], "impulse": 0.5},
    ]
    ev = t.feed(_external(reports))
    assert [(e["event"], e["pad"], e["body"]) for e in ev] == [("found", "/World/ur5e/wrist_3_link", "/World/base1")]
    ev = t.feed(_external([{"body0": "/World/base1", "body1": "/World/ur5e/wrist_3_link", "collider0": "c",
                            "collider1": "d", "event": "lost", "points": [], "impulse": 0.0}]))
    assert [(e["event"], e["body"]) for e in ev] == [("lost", "/World/base1")]
