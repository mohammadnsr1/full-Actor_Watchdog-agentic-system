from __future__ import annotations

from cell_physical_events.detectors import EffortDetector, MotionDetector, PartDetector, PoseSample, with_interchangeable_seats

S = 1_000_000_000


def test_everything_disabled_with_zero_thresholds():
    cfg = {}
    assert MotionDetector(cfg).disabled_reason()
    assert len(EffortDetector(cfg, "finger_joint", True).disabled_reasons()) == 2
    p = PartDetector(cfg, {"a": {}}, set())
    assert len(p.disabled_reasons()) == 4
    assert MotionDetector(cfg).feed([0, 0], [1, 1], 0) == []
    assert p.feed({"a": PoseSample("a", (0, 0, 1), 1.0, "ground_truth", 0)}, (0, 0, 1), 0) == []


def test_motion_start_stop_with_debounce():
    m = MotionDetector({"motion_speed_threshold_rad_s": 0.1, "motion_debounce_s": 0.2})
    assert m.feed([0.0], [0.5], 0) == []            # candidate starts
    assert m.feed([0.0], [0.5], int(0.1 * S)) == []  # inside debounce
    ev = m.feed([0.0], [0.5], int(0.3 * S))
    assert [e.kind for e in ev] == ["motion_started"] and ev[0].source == "joint_state"
    assert m.feed([0.0], [0.0], int(0.4 * S)) == []
    ev = m.feed([0.0], [0.0], int(0.7 * S))
    assert [e.kind for e in ev] == ["motion_stopped"]


def test_effort_contact_proxy_and_rise():
    cfg = {"effort_contact_threshold": 1.0, "effort_contact_ticks": 2, "effort_proxy_confidence": 0.6,
           "effort_rise_rate_per_s": 5.0, "effort_rise_window_s": 1.0}
    e = EffortDetector(cfg, "finger_joint", True)
    assert e.disabled_reasons() == []
    assert e.feed(0.0, 0) == []
    first = e.feed(2.0, int(0.1 * S))  # one tick above; the 20/s slope fires effort_rising
    assert [x.kind for x in first] == ["effort_rising"] and first[0].source == "joint_state"
    out = e.feed(2.0, int(0.2 * S))
    kinds = [x.kind for x in out]
    assert "contact_made" in kinds and "effort_rising" not in kinds
    made = [x for x in out if x.kind == "contact_made"][0]
    assert made.source == "effort_proxy" and made.confidence == 0.6
    assert e.feed(0.0, int(0.3 * S)) == []
    assert [x.kind for x in e.feed(0.0, int(0.4 * S))] == ["contact_lost"]


def test_effort_proxy_off_when_contact_report_exists():
    cfg = {"effort_contact_threshold": 1.0, "effort_contact_ticks": 1, "effort_proxy_confidence": 0.6}
    e = EffortDetector(cfg, "finger_joint", contact_proxy_allowed=False)
    assert not e.contact_enabled
    assert e.feed(5.0, 0) == [] and e.feed(5.0, 1) == []


def test_part_lift_approach_engage_release_settle():
    cfg = {"lift_threshold_m": 0.02, "hold_distance_m": 0.05, "release_distance_m": 0.10,
           "settle_speed_m_s": 0.01, "settle_window_s": 0.5,
           "approach_distance_m": 0.05, "engage_distance_m": 0.01, "unknown_object_min_confidence": 0.5}
    p = PartDetector(cfg, {"u": {"placement": "u_placement"}}, {"u_placement"})
    assert p.disabled_reasons() == []
    frame = PoseSample("u_placement", (1.0, 0.0, 0.0), 1.0, "ground_truth", 0)

    def tick(pos, tcp, t, extra=None):
        poses = {"u": PoseSample("u", pos, 1.0, "ground_truth", t), "u_placement": frame}
        if extra:
            poses.update(extra)
        return [e.kind for e in p.feed(poses, tcp, t)]

    assert tick((0, 0, 0.0), (0, 0, 0.3), 0) == []
    assert tick((0, 0, 0.05), (0, 0, 0.06), 1 * S) == ["part_lifted"]
    assert p.held_part() == "u"
    assert tick((0.96, 0, 0.0), (0.96, 0, 0.01), 2 * S) == ["part_approaching_feature"]
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.01), 3 * S) == ["part_engaged_feature"]
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.5), 4 * S) == ["part_released"]
    assert p.held_part() is None
    # still since the release tick; the 0.5 s window has passed by 5 s
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.5), 5 * S) == ["part_settled"]
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.5), int(5.6 * S)) == []
    # an unknown detection appears once
    extra = {"mystery": PoseSample("mystery", (0.5, 0.5, 0), 0.9, "ground_truth", 6 * S)}
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.5), 6 * S, extra) == ["workspace_object_appeared"]
    assert tick((1.0, 0, 0.0), (1.0, 0, 0.5), 7 * S, extra) == []


def test_pad_contact_reports_become_contact_events():
    from cell_physical_events.detectors import contact_event, object_id_for_prim

    known = {"u_brown", "base1", "u_brown_placement"}
    assert object_id_for_prim("/World/u_brown/geometry/collider", known) == "u_brown"
    assert object_id_for_prim("/World/ur5e/left_inner_finger", known) == "/World/ur5e/left_inner_finger"
    ev = contact_event("found", "left", "/World/u_brown/mesh", 0.12, True, known, 5)
    assert (ev.kind, ev.scene_ids, ev.source, ev.value) == ("contact_made", ["left", "u_brown"], "contact_report", 0.12)
    assert contact_event("lost", "right", "/World/base1", 0.0, False, known, 6).kind == "contact_lost"
    assert contact_event("persist", "right", "/World/base1", 0.0, False, known, 7) is None


def test_interchangeable_parts_watch_each_others_seats():
    parts = {"u_brown": {"placement": "u_brown_placement"}, "u_orange": {"placement": "u_orange_placement"},
             "line_green": {"placement": "line_green_placement"}}
    out = with_interchangeable_seats(parts, [["u_brown", "u_orange"], ["absent", "line_green"]])
    assert out["u_brown"] == {"placement": "u_brown_placement", "placement@u_orange": "u_orange_placement"}
    assert out["u_orange"] == {"placement": "u_orange_placement", "placement@u_brown": "u_brown_placement"}
    assert out["line_green"] == parts["line_green"] and parts["u_brown"] == {"placement": "u_brown_placement"}


def test_robot_link_names_and_contact_events():
    from cell_physical_events.detectors import robot_contact_event, robot_link_name

    assert robot_link_name("/World/ur5e/wrist_3_link") == "wrist_3_link"
    assert robot_link_name("/World/ur5e/Rg2_mn/onrobot_rg2/left_outer_knuckle") == "onrobot_rg2_left_outer_knuckle"
    assert robot_link_name("/World/ur5e/Rg2_mn/onrobot_rg2/base_link") == "onrobot_rg2_base_link"
    known = {"u_brown", "base1"}
    ev = robot_contact_event("found", "/World/ur5e/forearm_link", "/World/u_brown/mesh/collider", 0.3, known, 5)
    assert ev.kind == "robot_contact" and ev.scene_ids == ["forearm_link", "u_brown"] and ev.source == "contact_report"
    end = robot_contact_event("lost", "/World/ur5e/forearm_link", "/World/u_brown/mesh/collider", 0.3, known, 6)
    assert end.kind == "robot_contact_ended"
    assert robot_contact_event("persist", "/World/ur5e/forearm_link", "/World/x", 0.0, known, 7) is None
