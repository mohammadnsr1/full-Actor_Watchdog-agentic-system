"""Seeded layouts: pure Python, no Kit, Python 3.10 safe (the episode runner
imports it too).

Layout file (config/layouts/<assembly>/<name>.yaml):

    assembly: fmb_assembly_2
    name: nominal
    frame: world
    verify_tolerances: {position_m: <TODO>, orientation_deg: <TODO>}
    parts:
      u_brown:
        prim: /World/u_brown
        position: [x, y, z]
        orientation_xyzw: [x, y, z, w]
        jitter: {xy_m: 0.0, yaw_deg: 0.0}     # per-part seeded variation ranges (uniform, +/-)
    fixtures: [...]            # placed but never jittered
    robot:
      home_joint_positions: {joint: rad, ...}
      gripper_open_position: <rad>

A seed turns the jitter ranges into deterministic offsets; seed 0 or a
missing jitter block means the nominal placement. Values come from
tools/capture_layout.py (report_poses) or from Mohammad; nothing here
invents a pose.

`regime: generated` (2026-12-04, fmb_assembly_2_flat_gen, the labmate's flat_gen draw): written by
tools/make_flat_gen_layout.py. `static` parts stand at their pose; every `free` part draws, from the
seed, a flip (its proved in-plane half-turn, when `flip: free`) and a yaw (uniform), rests on the
table (support_z_m + its rest height + rest_gap_m), and takes a place drawn uniformly where its
collider footprint fits its region and stays clearance_m from the parts already placed. A part that
finds no place in max_attempts makes the whole arrangement re-drawn (max_restarts), as theirs. Every
seed is a draw (seed 0 too); the same seed gives the same arrangement.
"""

from __future__ import annotations

import math
import random
from typing import Any


def _yaw_quat_xyzw(yaw_rad: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0))


def _quat_mul_xyzw(a: Any, b: Any) -> list[float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def _qmul_wxyz(a: Any, b: Any) -> list[float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw]


def _qrot_wxyz(q: Any, v: Any) -> list[float]:
    w, x, y, z = q
    return _qmul_wxyz(_qmul_wxyz(q, [0.0, *v]), [w, -x, -y, -z])[1:]


class LayoutRefused(ValueError):
    """A generated layout that cannot be drawn (regions too small, constraints too tight)."""


def _xy_gap(a: Any, b: Any) -> float:
    """Distance between two xy boxes ((x0, x1), (y0, y1)); 0 when they overlap."""
    gx = max(0.0, a[0][0] - b[0][1], b[0][0] - a[0][1])
    gy = max(0.0, a[1][0] - b[1][1], b[1][0] - a[1][1])
    return math.hypot(gx, gy)


def generated_placements(layout: dict[str, Any], seed: int) -> dict[str, dict[str, Any]]:
    """part id -> {prim, position, orientation_xyzw, jittered, drawn} for `regime: generated`."""
    rng = random.Random(int(seed))
    out: dict[str, dict[str, Any]] = {}
    for pid, entry in (layout.get("static") or {}).items():
        out[pid] = {"prim": str(entry["prim"]), "position": [float(v) for v in entry["position"]],
                    "orientation_xyzw": [float(v) for v in entry["orientation_xyzw"]], "jittered": False}
    cons = layout.get("constraints") or {}
    clearance = float(cons.get("clearance_m", 0.0) or 0.0) if cons.get("no_overlap", True) else -math.inf
    attempts, restarts = int(cons.get("max_attempts", 64)), int(cons.get("max_restarts", 32))
    z0 = float(layout["support_z_m"]) + float(layout.get("rest_gap_m", 0.0) or 0.0)
    regions = layout.get("regions") or {}
    for restart in range(restarts):
        drawn: dict[str, dict[str, Any]] = {}
        boxes: list[Any] = []
        for pid, entry in (layout.get("free") or {}).items():
            region = regions[entry["region"]]
            placed = None
            for _ in range(attempts):
                yaw = rng.uniform(-math.pi, math.pi)
                flipped = rng.random() >= 0.5 if entry.get("flip") == "free" else bool(entry.get("flipped", False))
                st = entry["states"]["flipped" if flipped else "unflipped"]
                c, s = math.cos(yaw), math.sin(yaw)
                xs = [c * x - s * y for x, y in st["corners_xy_m"]]
                ys = [s * x + c * y for x, y in st["corners_xy_m"]]
                lo_x, hi_x = region["x_m"][0] - min(xs), region["x_m"][1] - max(xs)
                lo_y, hi_y = region["y_m"][0] - min(ys), region["y_m"][1] - max(ys)
                if hi_x < lo_x or hi_y < lo_y:
                    continue
                x, y = rng.uniform(lo_x, hi_x), rng.uniform(lo_y, hi_y)
                box = ((x + min(xs), x + max(xs)), (y + min(ys), y + max(ys)))
                if any(_xy_gap(box, b) < clearance for b in boxes):
                    continue
                placed = (x, y, yaw, flipped, st, box)
                break
            if placed is None:
                break
            x, y, yaw, flipped, st, box = placed
            boxes.append(box)
            q_wo = _qmul_wxyz([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)], st["object_wxyz"])
            p_wo = [x, y, z0 + float(st["rest_z_m"])]
            pfo = entry["prim_from_object"]                       # prim <- object; the prim is object <- prim
            q_po = pfo["wxyz"]
            q_op = [q_po[0], -q_po[1], -q_po[2], -q_po[3]]
            t_op = [-v for v in _qrot_wxyz(q_op, pfo["translation_m"])]
            q_wp = _qmul_wxyz(q_wo, q_op)
            off = _qrot_wxyz(q_wo, t_op)
            drawn[pid] = {"prim": str(entry["prim"]), "position": [p_wo[i] + off[i] for i in range(3)],
                          "orientation_xyzw": [q_wp[1], q_wp[2], q_wp[3], q_wp[0]], "jittered": True,
                          "drawn": {"region": entry["region"], "yaw_deg": round(math.degrees(yaw), 4), "flipped": flipped,
                                    "object_position": p_wo, "footprint_xy_m": [list(box[0]), list(box[1])], "restart": restart}}
        if len(drawn) == len(layout.get("free") or {}):
            out.update(drawn)
            return out
    raise LayoutRefused(f"seed {seed}: no arrangement after {restarts} restarts of {attempts} attempts per part")


def seeded_placements(layout: dict[str, Any], seed: int) -> dict[str, dict[str, Any]]:
    """part id -> {prim, position, orientation_xyzw, jittered: bool}."""
    if layout.get("regime") == "generated":
        return generated_placements(layout, seed)
    rng = random.Random(int(seed))
    out: dict[str, dict[str, Any]] = {}
    for pid, entry in (layout.get("parts") or {}).items():
        pos = [float(v) for v in entry["position"]]
        quat = [float(v) for v in entry.get("orientation_xyzw", [0, 0, 0, 1])]
        jitter = entry.get("jitter") or {}
        xy = float(jitter.get("xy_m", 0.0) or 0.0)
        yaw = float(jitter.get("yaw_deg", 0.0) or 0.0)
        jittered = False
        if seed and (xy > 0 or yaw > 0):
            dx = rng.uniform(-xy, xy) if xy > 0 else 0.0
            dy = rng.uniform(-xy, xy) if xy > 0 else 0.0
            dyaw = math.radians(rng.uniform(-yaw, yaw)) if yaw > 0 else 0.0
            pos = [pos[0] + dx, pos[1] + dy, pos[2]]
            quat = _quat_mul_xyzw(_yaw_quat_xyzw(dyaw), quat)
            jittered = True
        out[pid] = {"prim": str(entry["prim"]), "position": pos, "orientation_xyzw": quat, "jittered": jittered}
    return out


def validate_layout(layout: dict[str, Any]) -> list[str]:
    problems = []
    if layout.get("regime") == "generated":
        free, regions = layout.get("free") or {}, layout.get("regions") or {}
        if not free:
            problems.append("generated layout: no free parts")
        if "support_z_m" not in layout:
            problems.append("generated layout: support_z_m is unset")
        for pid, e in free.items():
            if e.get("region") not in regions:
                problems.append(f"{pid}: region {e.get('region')!r} is not declared")
            states = e.get("states") or {}
            need = ["unflipped", "flipped"] if e.get("flip") == "free" else ["flipped" if e.get("flipped") else "unflipped"]
            for k in need:
                st = states.get(k) or {}
                if not st.get("corners_xy_m") or "rest_z_m" not in st or len(st.get("object_wxyz") or []) != 4:
                    problems.append(f"{pid}: state {k} incomplete")
            if "prim" not in e or "prim_from_object" not in e:
                problems.append(f"{pid}: needs prim and prim_from_object")
        if not (layout.get("verify_tolerances") or {}).get("position_m"):
            problems.append("verify_tolerances.position_m is unset")
        return problems
    parts = layout.get("parts") or {}
    if not parts:
        problems.append("no parts")
    for pid, entry in parts.items():
        if not isinstance(entry, dict) or "prim" not in entry or "position" not in entry:
            problems.append(f"{pid}: needs prim and position")
            continue
        if len(entry["position"]) != 3:
            problems.append(f"{pid}: position must have 3 values")
        if "orientation_xyzw" in entry and len(entry["orientation_xyzw"]) != 4:
            problems.append(f"{pid}: orientation_xyzw must have 4 values")
    tol = layout.get("verify_tolerances") or {}
    if not tol.get("position_m"):
        problems.append("verify_tolerances.position_m is unset (TODO(mohammad))")
    return problems


def pose_error(a: dict[str, Any], b: dict[str, Any]) -> tuple[float, float]:
    """(position error m, orientation error deg) between two {position, orientation_xyzw}."""
    pa, pb = a["position"], b["position"]
    dp = math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(pa, pb)))
    qa, qb = a.get("orientation_xyzw", [0, 0, 0, 1]), b.get("orientation_xyzw", [0, 0, 0, 1])
    dot = abs(sum(float(x) * float(y) for x, y in zip(qa, qb)))
    return dp, math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))
