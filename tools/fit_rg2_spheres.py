#!/usr/bin/env python3
"""Fit the RG2 collision spheres for the cuRobo backend (config/robot/rg2_collision_spheres.yaml).

    ros2_ws/.venv/bin/python tools/fit_rg2_spheres.py            # writes the file, prints a report
    ros2_ws/.venv/bin/python tools/fit_rg2_spheres.py --check    # report only

For each RG2 link, from its collision mesh (ros2_ws/src/onrobot_rg_description/meshes/rg2/collision/,
in the link frame: every collision origin in robot_description/urdf/ur5e_ros.urdf is zero):

    centres   k-means over points sampled inside the mesh
    radius    the farthest surface sample of the centre's cell, plus MARGIN_M, so the spheres
              together cover every surface sample (the gripper is never smaller than its spheres)
    k         grows until every radius is under the link's cap (MAX_RADIUS_M), keeping the
              fingers' spheres tight enough to approach a part

The report gives, per link, the spheres, the coverage of 20000 fresh surface samples, and the
overshoot (how far the spheres reach beyond the mesh, at the 95th percentile). Deterministic
(fixed seed). Needs trimesh and numpy (ros2_ws/.venv).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh

REPO = Path(__file__).resolve().parents[1]
MESHES = REPO / "ros2_ws/src/onrobot_rg_description/meshes/rg2/collision"
OUT = REPO / "config/robot/rg2_collision_spheres.yaml"
LINKS = {   # link -> collision mesh (both sides share the meshes)
    "onrobot_rg2_base_link": "base_link.stl",
    "onrobot_rg2_left_outer_knuckle": "outer_knuckle.stl",
    "onrobot_rg2_left_inner_knuckle": "inner_knuckle.stl",
    "onrobot_rg2_left_inner_finger": "inner_finger.stl",
    "onrobot_rg2_right_outer_knuckle": "outer_knuckle.stl",
    "onrobot_rg2_right_inner_knuckle": "inner_knuckle.stl",
    "onrobot_rg2_right_inner_finger": "inner_finger.stl",
}
MAX_RADIUS_M = {"base_link.stl": 0.03, "outer_knuckle.stl": 0.012, "inner_knuckle.stl": 0.012, "inner_finger.stl": 0.009}
MARGIN_M = 0.001
SEED = 7


def _inside(mesh: trimesh.Trimesh, pts: np.ndarray, chunk: int = 2000) -> np.ndarray:
    """Generalised winding number > 0.5 (watertight mesh): inside, without trimesh's rtree."""
    tri = mesh.triangles
    out = np.zeros(len(pts), dtype=bool)
    for i in range(0, len(pts), chunk):
        a, b, c = (tri[None, :, k, :] - pts[i:i + chunk, None, :] for k in range(3))
        la, lb, lc = (np.linalg.norm(v, axis=2) for v in (a, b, c))
        det = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        den = la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, c) * la \
            + np.einsum("ijk,ijk->ij", c, a) * lb
        out[i:i + chunk] = np.abs(np.arctan2(det, den).sum(1) / (2 * np.pi)) > 0.5
    return out


def _volume_samples(mesh: trimesh.Trimesh, n: int, rng: np.random.Generator) -> np.ndarray:
    lo, hi = mesh.bounds
    got = []
    while sum(len(g) for g in got) < n:
        cand = rng.uniform(lo, hi, size=(n, 3))
        got.append(cand[_inside(mesh, cand)])
    return np.vstack(got)[:n]


def _kmeans(x: np.ndarray, k: int, rng: np.random.Generator, iters: int = 60) -> np.ndarray:
    c = x[rng.choice(len(x), size=1)]
    for _ in range(1, k):                                       # k-means++ seeding
        d = np.min(((x[:, None, :] - c[None]) ** 2).sum(-1), axis=1)
        c = np.vstack([c, x[rng.choice(len(x), p=d / d.sum())]])
    for _ in range(iters):
        lab = np.argmin(((x[:, None, :] - c[None]) ** 2).sum(-1), axis=1)
        new = np.array([x[lab == j].mean(0) if np.any(lab == j) else c[j] for j in range(k)])
        if np.allclose(new, c, atol=1e-7):
            break
        c = new
    return c


def fit(mesh: trimesh.Trimesh, cap: float, rng: np.random.Generator) -> list[dict]:
    inside = _volume_samples(mesh, 20000, rng)
    surface = np.asarray(trimesh.sample.sample_surface(mesh, 8000, seed=SEED)[0])
    for k in range(2, 33):
        c = _kmeans(inside, k, rng)
        lab = np.argmin(((surface[:, None, :] - c[None]) ** 2).sum(-1), axis=1)
        r = np.array([np.linalg.norm(surface[lab == j] - c[j], axis=1).max() if np.any(lab == j) else 0.0
                      for j in range(k)]) + MARGIN_M
        keep = r > MARGIN_M
        if r.max() <= cap or k == 32:
            return [{"center": [round(float(v), 5) for v in cc], "radius": round(float(rr), 5)} for cc, rr in zip(c[keep], r[keep])]
    raise AssertionError


def report(mesh: trimesh.Trimesh, spheres: list[dict], rng: np.random.Generator) -> dict:
    c = np.array([s["center"] for s in spheres])
    r = np.array([s["radius"] for s in spheres])
    pts = np.asarray(trimesh.sample.sample_surface(mesh, 20000, seed=SEED + 2)[0])
    covered = (np.linalg.norm(pts[:, None, :] - c[None], axis=2) <= r[None] + 1e-9).any(1).mean()
    dirs = rng.normal(size=(4000, 3))
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    j = rng.integers(len(c), size=len(dirs))
    shell = c[j] + dirs * r[j, None]                             # points on the spheres' surfaces
    outside = shell[~_inside(mesh, shell)]
    dense = np.asarray(trimesh.sample.sample_surface(mesh, 30000, seed=SEED + 3)[0])
    over = np.array([np.linalg.norm(dense - q, axis=1).min() for q in outside]) if len(outside) else np.zeros(1)
    return {"spheres": len(spheres), "max_radius_m": float(r.max()), "surface_covered": float(covered),
            "overshoot_p95_mm": float(np.percentile(over, 95) * 1000)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="report only, do not write")
    a = ap.parse_args()
    fitted: dict[str, list[dict]] = {}
    for mesh_name in sorted(set(LINKS.values())):
        rng = np.random.default_rng(SEED)
        mesh = trimesh.load(MESHES / mesh_name)
        fitted[mesh_name] = fit(mesh, MAX_RADIUS_M[mesh_name], rng)
        rep = report(mesh, fitted[mesh_name], np.random.default_rng(SEED + 1))
        print(f"{mesh_name:20s} {rep['spheres']:2d} spheres, max r {rep['max_radius_m'] * 1000:.1f} mm, "
              f"surface covered {rep['surface_covered']:.4f}, overshoot p95 {rep['overshoot_p95_mm']:.1f} mm")
        if rep["surface_covered"] < 0.999:
            print(f"  {mesh_name}: coverage below 0.999", file=sys.stderr)
            return 1
    if a.check:
        return 0
    lines = [
        "# RG2 collision spheres for the cuRobo backend, merged on top of the UR5e arm",
        "# spheres in ur5e.xrdf (which stops at the `tcp` link).",
        "#",
        "# Written by tools/fit_rg2_spheres.py from the RG2 collision meshes",
        "# (ros2_ws/src/onrobot_rg_description/meshes/rg2/collision/, link frame = mesh frame:",
        "# every collision origin in ur5e_ros.urdf is zero). The spheres cover every surface",
        f"# sample of the mesh with a {MARGIN_M * 1000:.0f} mm margin; rerun the tool rather than editing.",
        "#",
        "# Format: link name -> list of {center: [x, y, z] (m, in the link frame), radius: m}",
        "spheres:",
    ]
    for link, mesh_name in LINKS.items():
        lines.append(f"  {link}:")
        lines += [f"    - {{center: [{s['center'][0]}, {s['center'][1]}, {s['center'][2]}], radius: {s['radius']}}}"
                  for s in fitted[mesh_name]]
    OUT.write_text("\n".join(lines) + "\n")
    print(f"wrote {OUT.relative_to(REPO)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
