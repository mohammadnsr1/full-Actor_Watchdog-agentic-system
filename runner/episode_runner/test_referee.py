"""The referee's pure parts (no ROS, no Kit): rest wait, held parts, joint-state thinning, self-contact filter."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from runner.episode_runner import referee as R  # noqa: E402

RULE = {**R.DEFAULTS["at_rest"], "max_wait_sim_s": 5.0, "max_wait_wall_s": 30.0}


def _reports(speed_until_s: float, dt: float = 1 / 12):
    """A part sliding at 1 cm/s until speed_until_s (sim), then still; one report per call."""
    state = {"t": 0.0}

    def report():
        t = state["t"]
        x = 0.01 * min(t, speed_until_s)
        state["t"] = t + dt
        return {"sim_time_s": t, "poses": {"u_brown": {"position": [x, 0.0, 0.0], "orientation_xyzw": [0, 0, 0, 1]},
                                           "line_green": {"position": [0.5, 0.0, 0.0], "orientation_xyzw": [0, 0, 0, 1]}}}
    return report


def test_waits_until_the_parts_stop_on_the_sim_clock():
    r = R.wait_until_at_rest(_reports(2.0), ["u_brown", "line_green"], RULE, sleep=lambda s: None)
    assert r["at_rest"] is True
    assert 2.9 <= r["waited_sim_s"] <= 3.3          # 2 s moving, then the 1 s window


def test_gives_up_at_the_sim_cap_with_the_moving_part_named():
    r = R.wait_until_at_rest(_reports(100.0), ["u_brown", "line_green"], RULE, sleep=lambda s: None)
    assert r["at_rest"] is False
    assert r["objects"]["u_brown"]["at_rest"] is False and r["objects"]["line_green"]["at_rest"] is True
    assert r["waited_sim_s"] >= 5.0


def test_held_parts_are_pad_contacts_on_a_part_prim_or_below():
    prims = {"u_brown": "/World/u_brown", "u_orange": "/World/u_orange"}
    active = [{"pad": "left", "body": "/World/u_brown"}, {"pad": "right", "body": "/World/u_orange/fmb1_occurrence_04"},
              {"pad": "left", "body": "/World/u_brownish"}, {"pad": "left", "body": "/World/base1"}]
    held = R.held_parts(active, prims)
    assert [h["part"] for h in held] == ["u_brown", "u_orange"]
    off = R.released(lambda: {"ok": True, "enabled": False}, prims)
    assert off["ok"] is None and "off" in off["reason"]
    assert R.released(lambda: {"ok": True, "enabled": True, "active": []}, prims) == {"ok": True, "held": []}


def test_joint_states_are_kept_every_step_of_motion():
    a = (0.0, ["j1", "j2"], [0.0, 0.0])
    assert not R.keep(a, (0.1, ["j1", "j2"], [0.005, -0.009]), 0.01)
    assert R.keep(a, (0.1, ["j1", "j2"], [0.0, 0.0101]), 0.01)
    assert R.keep(a, (0.1, ["j1", "j3"], [0.0, 0.0]), 0.01)       # different joints: keep


def test_only_robot_robot_contacts_outside_the_gripper_count():
    C = lambda a, b, ta=0, tb=0, d=0.001: SimpleNamespace(contact_body_1=a, contact_body_2=b, body_type_1=ta, body_type_2=tb, depth=d)
    contacts = [C("onrobot_rg2_left_inner_finger", "onrobot_rg2_right_inner_finger"),       # fingers meet: ignored
                C("onrobot_rg2_base_link", "u_brown", 0, 1),                                   # a world object: ignored
                C("forearm_link", "onrobot_rg2_left_outer_knuckle"),                           # counts
                C("upper_arm_link", "wrist_2_link", d=0.004)]                                  # counts
    got = R.self_contacts(contacts, ["onrobot_rg2_"])
    assert [g["pair"] for g in got] == ["forearm_link|onrobot_rg2_left_outer_knuckle", "upper_arm_link|wrist_2_link"]
    assert got[1]["depth_m"] == 0.004


def test_config_merges_the_cell_over_the_defaults():
    c = R.config({"referee": {"at_rest": {"max_wait_sim_s": 3.0}, "released": {"required": False}}})
    assert c["at_rest"]["max_wait_sim_s"] == 3.0 and c["at_rest"]["linear_m_s"] == 0.002
    assert c["released"]["required"] is False and c["self_collision"]["step_rad"] == 0.01
