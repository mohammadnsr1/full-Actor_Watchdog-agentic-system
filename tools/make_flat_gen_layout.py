#!/usr/bin/env python3
"""Write config/layouts/fmb_assembly_2/flat_gen.yaml: the generated layout of fmb_assembly_2_flat_gen.

    python3 tools/make_flat_gen_layout.py [--check]

The labmate's fmb1_assemble_ur5e_rg2_flat_gen draws, for every free part, a stance (the declared
resting orientation; Body2, Body4 and Body5 on their side, Body3 as assembled), a flip (the part's
proved proper half-turn whose axis lies in the table plane, by a coin), a yaw (free) and a place
in the staging region with 25 mm between parts (their layout engine, layout_engine.py). This tool
turns those declarations into what isaac/cell_command_server/layouts.py needs to draw on this cell,
precomputed so the draw stays pure Python:

    per part and flip state: the object frame's orientation in world before yaw, the object
    origin's height over the table (the lowest corner of the part's collider boxes, the ones the
    simulation uses), and the boxes' corners in xy (yaw turns them; their bounding box is fitted
    into the region and kept clear of the others); and prim<-object (assets/usd/fmb1/binding.json)
    so the drawn object pose becomes the prim pose the command server teleports.

Sources: benchmark/tasks/fmb1_assemble_ur5e_rg2_flat_gen/task.yaml (stances, flip and yaw modes,
clearance), benchmark/assemblies/fmb1/artifacts/<Body>.collider-policy.json (boxes, STEP frame),
<Body>.part-graph.json (object frame origin, symmetry certificates), binding.json, the nominal
layout (base1 and the robot block), config/fixtures.yaml (table top). The regions are this cell's:
the staging region is the labmate's 0.32 x 0.32 m, placed left of base1 at 0.29-0.70 m from the
robot base (Mohammad, 2026-12-04).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
ART = REPO / "benchmark/assemblies/fmb1/artifacts"
THEIR_TASK = REPO / "benchmark/tasks/fmb1_assemble_ur5e_rg2_flat_gen/task.yaml"
BINDING = REPO / "assets/usd/fmb1/binding.json"
NOMINAL = REPO / "config/layouts/fmb_assembly_2/nominal.yaml"
FIXTURES = REPO / "config/fixtures.yaml"
OUT = REPO / "config/layouts/fmb_assembly_2/flat_gen.yaml"

# This cell's regions, world frame (x, y on the tabletop). base1 stands at (0.403, -0.199), the robot
# base at (0.227, -0.647). staging: where the free parts start (the labmate's 0.32 x 0.32 m).
# reorient: free table space around the reorientation fixture, for setting parts down and
# re-grasping. assembly: base1's area. Informational except staging, which the draw uses.
REGIONS = {
    "staging": {"x_m": [-0.12, 0.20], "y_m": [-0.36, -0.04]},
    "assembly": {"x_m": [0.253, 0.563], "y_m": [-0.3375, -0.0975]},
    "reorient": {"x_m": [0.58, 0.80], "y_m": [-0.50, -0.26]},
}
REST_GAP_M = 0.0005           # parts are put this far above the table and drop onto it
MAX_ATTEMPTS, MAX_RESTARTS = 64, 32


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw]


def qrot(q, v):
    w, x, y, z = q
    r = qmul(qmul(q, [0.0, *v]), [w, -x, -y, -z])
    return r[1:]


def quat_from_R(R):
    """wxyz of a row-major rotation matrix."""
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return [0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]
    i = max(range(3), key=lambda k: R[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i][i] - R[j][j] - R[k][k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[0] = (R[k][j] - R[j][k]) / s
    q[1 + i] = 0.25 * s
    q[1 + j] = (R[j][i] + R[i][j]) / s
    q[1 + k] = (R[k][i] + R[i][k]) / s
    return q


def box_corners(policy, origin_step):
    """Corners of every collider box, in the part's object frame (STEP frame minus origin_step_m)."""
    out = []
    for c in policy["colliders"]:
        if c.get("kind") != "box":
            raise SystemExit(f"collider kind {c.get('kind')} is not a box")
        axes = [c["x_axis"], c["y_axis"], c["z_axis"]]
        half = [s / 2.0 for s in c["size_m"]]
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    p = [c["center_m"][i] - origin_step[i] + sum(s * h * a[i] for s, h, a in zip((sx, sy, sz), half, axes))
                         for i in range(3)]
                    out.append(p)
    return out


def proven_flip(graph, stance):
    """The labmate's _proven_flip: the first (certificate, generator) by address that is a PROVED proper
    half-turn whose axis, turned by the stance, lies in the table plane. wxyz, body frame."""
    nodes = graph["nodes"]
    for _, cert in sorted((k, v) for k, v in nodes.items() if v.get("node_type") == "symmetry_certificate"):
        for row in sorted(cert.get("refs", {}).get("generators") or [], key=lambda r: str(r.get("ref"))):
            p = (nodes.get(row.get("ref")) or {}).get("payload") or {}
            try:
                axis, angle = [float(v) for v in p.get("direction")], float(p.get("angle_rad"))
            except (TypeError, ValueError):
                continue
            n = math.sqrt(sum(a * a for a in axis))
            axis = [a / n for a in axis]
            if (p.get("kind") == "rotation" and p.get("det") == 1 and (p.get("proof") or {}).get("verdict") == "PROVED"
                    and abs(abs(angle) - math.pi) <= 1e-9 and abs(qrot(stance, axis)[2]) <= 1e-6):
                h = angle / 2.0
                return [math.cos(h), *(a * math.sin(h) for a in axis)], {"generator": row["ref"], "axis_object": axis}
    return None, None


def build():
    theirs = yaml.safe_load(THEIR_TASK.read_text())
    lay = theirs["layouts"]
    binding = json.loads(BINDING.read_text())["parts"]
    nominal = yaml.safe_load(NOMINAL.read_text())
    fixtures = yaml.safe_load(FIXTURES.read_text())
    by_occ = {p["occurrence"]: (name, p) for name, p in binding.items()}
    parts = {}
    for occ in sorted(lay["free"]):
        name, b = by_occ[occ]
        dom = lay["domains"][occ]
        graph = json.loads((ART / f"{b['body']}.part-graph.json").read_text())
        origin = graph["nodes"]["frame:object"]["payload"]["origin_step_m"]
        corners = box_corners(json.loads((ART / f"{b['body']}.collider-policy.json").read_text()), origin)
        stance = [float(v) for v in (dom.get("stance") or {}).get("quat_wxyz", [1.0, 0.0, 0.0, 0.0])]
        states = {}
        flips = ([False, True] if dom.get("flip") == "free" else [bool(dom.get("flipped", False))])
        for flipped in flips:
            q = stance
            gen = None
            if flipped:
                g, gen = proven_flip(graph, stance)
                if g is None:
                    raise SystemExit(f"{name}: flip is free but no proved in-plane half-turn (the labmate's engine refuses too)")
                q = qmul(stance, g)
            world = [qrot(q, c) for c in corners]
            states["flipped" if flipped else "unflipped"] = {
                "object_wxyz": [round(v, 12) for v in q],
                "rest_z_m": round(-min(p[2] for p in world), 9),          # object origin over the table
                "corners_xy_m": [[round(p[0], 9), round(p[1], 9)] for p in world],
                **({"flip": gen} if gen else {}),
            }
        if dom.get("yaw") != "free" or dom.get("rest") != "settled" or dom.get("region") != "staging":
            raise SystemExit(f"{name}: domain {dom} is not the one this tool ports (staging, yaw free, rest settled)")
        R = b["R_prim_from_object"]
        parts[name] = {
            "prim": f"/World/{name}", "occurrence": occ, "region": "staging", "yaw": "free",
            "flip": dom.get("flip", "fixed"), "stance_wxyz": stance,
            "prim_from_object": {"wxyz": [round(v, 12) for v in quat_from_R(R)], "translation_m": b["t_prim_from_object_m"]},
            "states": states,
        }
    static = {k: nominal["parts"][k] for k in ("base1",)}
    for k in static:
        static[k] = {"prim": static[k]["prim"], "position": static[k]["position"], "orientation_xyzw": static[k]["orientation_xyzw"]}
    return {
        "assembly": "fmb_assembly_2",
        "name": "flat_gen",
        "regime": "generated",
        "frame": "world",
        "generated_by": "tools/make_flat_gen_layout.py",
        "ported_from": "prompt-to-assembly tasks/fmb1_assemble_ur5e_rg2_flat_gen (layouts: domains, constraints)",
        "support_z_m": float(fixtures["table_top_z"]),
        "rest_gap_m": REST_GAP_M,
        "verify_tolerances": nominal["verify_tolerances"],
        "constraints": {"no_overlap": bool(lay["constraints"]["no_overlap"]), "clearance_m": float(lay["constraints"]["clearance_m"]),
                        "max_attempts": MAX_ATTEMPTS, "max_restarts": MAX_RESTARTS},
        "regions": REGIONS,
        "static": static,
        "free": parts,
        "robot": nominal["robot"],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="exit 1 if the file on disk differs from what would be written")
    args = ap.parse_args()
    doc = build()
    text = ("# GENERATED by tools/make_flat_gen_layout.py; do not edit by hand. The draw is\n"
            "# isaac/cell_command_server/layouts.py (regime: generated).\n" + yaml.safe_dump(doc, sort_keys=False, width=120))
    if args.check:
        same = OUT.is_file() and OUT.read_text() == text
        print("flat_gen.yaml is current" if same else "flat_gen.yaml is stale: run tools/make_flat_gen_layout.py")
        return 0 if same else 1
    OUT.write_text(text)
    print(f"wrote {OUT.relative_to(REPO)}: {', '.join(f'{k} ({len(v['states'])} states)' for k, v in doc['free'].items())}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
