"""EB7: lab events and consultation requests reach the WatchDog's waits; a standing lab
session ignores evaluation episodes' episode_end; consultations carry a request_id."""
from types import SimpleNamespace

from robot_backend.watchdog import recorder as R
from robot_backend.watchdog.recorder import EvidenceRecorder


def _rec():
    return EvidenceRecorder(node=None, registry={"objects": {}})


def test_json_events_are_waitable():
    rec = _rec()
    rec._on_json_event(SimpleNamespace(data='{"kind": "set", "objects": ["u_brown"]}'), "lab_event", "lab")
    rec._on_json_event(SimpleNamespace(data='{"request_id": "r1", "topic": "slot play"}'), "consultation_request", "executor_request")
    rec._on_json_event(SimpleNamespace(data='not json'), "lab_event", "lab")
    got = rec.pop_wait_events({"lab_event", "consultation_request"})
    assert [e["event_type"] for e in got] == ["lab_event", "consultation_request"]
    assert got[1]["payload"]["request_id"] == "r1" and got[1]["origin"] == "executor_request"


def _notice(detail):
    return SimpleNamespace(kind="episode_end", detail=detail, halt_id="", wall_time_iso="2026-11-30T00:00:00Z")


def test_lab_session_outlives_evaluation_episodes(monkeypatch):
    monkeypatch.setenv("WATCHDOG_LAB_MODE", "1")
    rec = _rec()
    rec._on_notice_msg(_notice("planner done"))                     # an evaluation episode ended
    assert not rec.episode_ended
    rec._on_notice_msg(_notice(R.AUTHORING_SESSION_END + ": submitted"))
    assert rec.episode_ended
    monkeypatch.delenv("WATCHDOG_LAB_MODE")
    rec2 = _rec()
    rec2._on_notice_msg(_notice("planner done"))                    # a per-episode session ends on any
    assert rec2.episode_ended


def test_consult_switch(monkeypatch):
    monkeypatch.setenv("CELL_WATCHDOG_CONSULT", "1")
    assert R.consult_enabled()
    monkeypatch.setenv("CELL_WATCHDOG_CONSULT", "false")
    assert not R.consult_enabled()


def test_lab_types_are_documented_and_waitable():
    # robot_backend.mcp_servers re-executes into the workspace venv on import, so read the source.
    from pathlib import Path

    src = (Path(__file__).resolve().parents[1] / "robot_backend" / "mcp_servers" / "watchdog_mcp_server.py").read_text()
    assert 'LAB_EVENT_TYPES: tuple[str, ...] = ("lab_event", "consultation_request")' in src
    assert "*LAB_EVENT_TYPES" in src
    assert '"event_type": "lab_event"' in src and '"event_type": "consultation_request"' in src
    assert "request_id: str = \"\"," in src and 'os.environ.get("CELL_WATCHDOG_CONSULT"' in src
    assert src.count("if lab_mode():") >= 2           # signal_ready and halt_execution refuse in lab mode


def test_consultation_payload_and_notice_carry_request_id():
    from robot_backend.events.schema import ConsultationPayload
    from robot_backend.watchdog.rulings import NoticePublisher

    p = ConsultationPayload(part=None, text="t", published_to_planner=True, request_id="r1")
    assert p.model_dump()["request_id"] == "r1"
    sent = []
    pub = NoticePublisher.__new__(NoticePublisher)
    pub._Notice = lambda: SimpleNamespace()
    pub._pub = SimpleNamespace(publish=sent.append)
    pub.publish_consultation("u_brown", "text", {}, "r1")
    assert sent[0].request_id == "r1" and sent[0].kind == "consultation"


def test_wake_queue_counts_what_it_drops_and_reports_backlog():
    rec = _rec()
    n = rec._wait_events.maxlen + 5
    for i in range(n):
        rec._on_json_event(SimpleNamespace(data='{"kind": "set", "i": %d}' % i), "lab_event", "lab")
    b = rec.wait_backlog()
    assert b["queued"] == rec._wait_events.maxlen and b["dropped_total"] == 5 and b["oldest_age_sec"] is not None
    got = rec.pop_wait_events(None)
    assert got[0]["payload"]["i"] == 5                       # the oldest five were the ones dropped
    assert rec.wait_backlog() == {"queued": 0, "oldest_age_sec": None, "dropped_total": 5}


def test_lab_monitors_never_halt():
    from pathlib import Path

    src = (Path(__file__).resolve().parents[1] / "robot_backend" / "mcp_servers" / "watchdog_mcp_server.py").read_text()
    assert src.count("_refuse_lab_halt(halt_on_fire)") == 2      # arm_monitor and arm_custom_monitor
    assert 'if _lab_mode():                    # the standing lab WatchDog never stops the arm (EB7)\n            _mode = "record_only"' in src
    assert '"lag": {"first_event_age_sec"' in src
