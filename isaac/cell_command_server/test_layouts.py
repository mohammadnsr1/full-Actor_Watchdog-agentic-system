"""Pure tests for the seeded-layout logic (no Kit)."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from isaac.cell_command_server import layouts as L  # noqa: E402

LAYOUT = {
    "parts": {
        "a": {"prim": "/World/a", "position": [0.1, 0.2, 0.0], "orientation_xyzw": [0, 0, 0, 1], "jitter": {"xy_m": 0.01, "yaw_deg": 10}},
        "b": {"prim": "/World/b", "position": [1.0, 0.0, 0.0]},
    },
    "verify_tolerances": {"position_m": 0.005},
}


def test_seed_zero_is_nominal_and_deterministic():
    p0 = L.seeded_placements(LAYOUT, 0)
    assert p0["a"]["position"] == [0.1, 0.2, 0.0] and not p0["a"]["jittered"]
    p3 = L.seeded_placements(LAYOUT, 3)
    assert p3 == L.seeded_placements(LAYOUT, 3)
    assert p3["a"]["jittered"] and abs(p3["a"]["position"][0] - 0.1) <= 0.01
    assert not p3["b"]["jittered"]  # no jitter block: never moved


def test_validate_reports_todo():
    assert L.validate_layout(LAYOUT) == []
    bad = {"parts": {"a": {"prim": "/World/a"}}, "verify_tolerances": {}}
    problems = L.validate_layout(bad)
    assert any("position" in p for p in problems) and any("TODO" in p for p in problems)


def test_pose_error():
    dp, dq = L.pose_error({"position": [0, 0, 0], "orientation_xyzw": [0, 0, 0, 1]}, {"position": [0.003, 0.004, 0], "orientation_xyzw": [0, 0, 0.0871557, 0.9961947]})
    assert abs(dp - 0.005) < 1e-9 and abs(dq - 10.0) < 1e-3


# -- regime: generated (fmb_assembly_2_flat_gen, 2026-12-04) ------------------------------

import json as _json
import math as _math

import yaml as _yaml

_REPO = Path(__file__).resolve().parents[2]
_FLAT = _yaml.safe_load((_REPO / "config/layouts/fmb_assembly_2/flat_gen.yaml").read_text())


def _corners_world(pid, placement):
    """The part's collider box corners in world, from the drawn PRIM pose (the command server's view)."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("_mk", _REPO / "tools/make_flat_gen_layout.py")
    mk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mk)
    b = _json.loads((_REPO / "assets/usd/fmb1/binding.json").read_text())["parts"][pid]
    graph = _json.loads((mk.ART / f"{b['body']}.part-graph.json").read_text())
    corners = mk.box_corners(_json.loads((mk.ART / f"{b['body']}.collider-policy.json").read_text()),
                             graph["nodes"]["frame:object"]["payload"]["origin_step_m"])
    x, y, z, w = placement["orientation_xyzw"]
    q = [w, x, y, z]
    R, t = b["R_prim_from_object"], b["t_prim_from_object_m"]
    out = []
    for c in corners:                       # object -> prim -> world
        in_prim = [sum(R[i][j] * c[j] for j in range(3)) + t[i] for i in range(3)]
        out.append([a + p for a, p in zip(mk.qrot(q, in_prim), placement["position"])])
    return out


def test_generated_draw_is_deterministic_and_admissible():
    staging = _FLAT["regions"]["staging"]
    clearance = _FLAT["constraints"]["clearance_m"]
    for seed in range(0, 1000):
        a = L.seeded_placements(_FLAT, seed)
        assert a == L.seeded_placements(_FLAT, seed)
        assert a["base1"]["position"] == _FLAT["static"]["base1"]["position"]
        boxes = []
        for pid in _FLAT["free"]:
            fp = a[pid]["drawn"]["footprint_xy_m"]
            assert staging["x_m"][0] - 1e-12 <= fp[0][0] and fp[0][1] <= staging["x_m"][1] + 1e-12
            assert staging["y_m"][0] - 1e-12 <= fp[1][0] and fp[1][1] <= staging["y_m"][1] + 1e-12
            boxes.append(fp)
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                assert L._xy_gap(boxes[i], boxes[j]) >= clearance - 1e-12
    assert L.seeded_placements(_FLAT, 1) != L.seeded_placements(_FLAT, 2)


def test_generated_prim_pose_rests_the_colliders_on_the_table_and_flips_both_ways():
    floor = _FLAT["support_z_m"] + _FLAT["rest_gap_m"]
    flips = {pid: set() for pid in _FLAT["free"]}
    for seed in range(200):
        a = L.seeded_placements(_FLAT, seed)
        for pid in _FLAT["free"]:
            cw = _corners_world(pid, a[pid])
            assert abs(min(c[2] for c in cw) - floor) < 1e-9, (seed, pid)
            xs, ys = [c[0] for c in cw], [c[1] for c in cw]
            fp = a[pid]["drawn"]["footprint_xy_m"]
            assert abs(min(xs) - fp[0][0]) < 1e-9 and abs(max(ys) - fp[1][1]) < 1e-9
            flips[pid].add(a[pid]["drawn"]["flipped"])
            q = a[pid]["orientation_xyzw"]
            assert abs(sum(v * v for v in q) - 1.0) < 1e-9
    assert all(v == {True, False} for v in flips.values())


def test_generated_layout_file_is_current_and_valid():
    import subprocess
    import sys

    assert L.validate_layout(_FLAT) == []
    r = subprocess.run([sys.executable, str(_REPO / "tools/make_flat_gen_layout.py"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
