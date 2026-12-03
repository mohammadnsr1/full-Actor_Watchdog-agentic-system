#!/usr/bin/env python3
"""Check that the planning world's fixed structure matches Isaac's stage.

    python3 tools/check_static_world.py [--kit-port 9009] [--voxel 0.005] [--no-ros]

Reads every collision mesh under /World/vention from the running Isaac (Kit bridge,
run_python), voxelizes the parts above the table top, and compares them with
config/cell.yaml planner.world_tracking.static_objects:

    coverage   mesh voxels above the table that lie in no box (the planner would not see them)
    slack      per box and face, how far the face is from the mesh inside it (phantom volume)
    floor      the table top (the Vention panel) against the workspace_floor slab top

With ROS (sourced, ROS_DOMAIN_ID set) it also reads the boxes cuRobo actually holds
(<planning ns>/curobo/world markers, base_link frame), puts them back in world with
base_link's pose on the stage, and compares them with the config.

Prints one JSON report; exit 1 when coverage or the cuRobo comparison fails.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
TABLE_PANEL = "imported_PANEL"          # the Vention table panel mesh (its top is the table)
ALLOWED_UNCOVERED = {"robot_mount": 0.0075}   # mount plate rim and bolt heads under the base (m above the box)

EXPORT = r'''
import omni.usd
from pxr import Usd, UsdGeom, Gf
st = omni.usd.get_context().get_stage()
meshes = {}
for p in Usd.PrimRange(st.GetPrimAtPath("/World/vention")):
    if not p.IsA(UsdGeom.Mesh): continue
    m = UsdGeom.Mesh(p)
    pts, cnt, idx = m.GetPointsAttr().Get(), m.GetFaceVertexCountsAttr().Get(), m.GetFaceVertexIndicesAttr().Get()
    if not pts or not cnt: continue
    xf = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    w = [list(xf.Transform(Gf.Vec3d(*v))) for v in pts]
    if max(v[2] for v in w) < -0.01: continue
    tris, k = [], 0
    for c in cnt:
        for j in range(1, c - 1): tris.append([idx[k], idx[k + j], idx[k + j + 1]])
        k += c
    meshes[str(p.GetPath())] = {"v": w, "f": tris}
b = UsdGeom.Xformable(st.GetPrimAtPath("/World/ur5e/base_link")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
q = b.ExtractRotationQuat()
result = {"meshes": meshes, "base_link": [list(b.ExtractTranslation()), [q.GetReal(), *q.GetImaginary()]]}
'''


def kit_export(port: int) -> dict:
    sys.path.insert(0, str(Path.home() / "omni-kit-mcp"))
    from kit_mcp.client import call

    return call("run_python", {"code": EXPORT}, port=port, timeout=180)["result"]


def surface_voxels(v: list, f: list, vs: float, above: float = -np.inf) -> np.ndarray:
    """Voxel indices touched by a triangle mesh's surface (triangles reaching above `above`):
    triangles split along their longest edge until every edge is under vs / 2, then each
    piece's corners and centroid."""
    tri = np.asarray(v, float)[np.asarray(f)]
    tri = tri[tri[:, :, 2].max(1) > above]
    done = []
    while len(tri):
        e = np.stack([np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1), np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1),
                      np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)], axis=1)
        small = e.max(1) <= vs / 2
        done.append(tri[small])
        big = tri[~small]
        k = e[~small].argmax(1)                       # split edge k: corners k, k+1
        r = np.arange(len(big))
        a, b, c = big[r, k], big[r, (k + 1) % 3], big[r, (k + 2) % 3]
        m = (a + b) / 2
        tri = np.concatenate([np.stack([a, m, c], 1), np.stack([m, b, c], 1)])
    keys = []
    for t in done:
        for pts in (t[:, 0], t[:, 1], t[:, 2], t.mean(1)):
            i = np.floor(pts / vs).astype(np.int64) + (1 << 20)
            keys.append(np.unique((i[:, 0] << 42) | (i[:, 1] << 21) | i[:, 2]))
    k = np.unique(np.concatenate(keys))
    mask = (1 << 21) - 1
    return np.stack([(k >> 42) & mask, (k >> 21) & mask, k & mask], 1) - (1 << 20)


def curobo_boxes(ns: str, timeout_s: float = 8.0) -> dict:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = rclpy.create_node("check_static_world")
    got: dict = {}

    def cb(msg):
        for m in msg.markers:
            if m.type == Marker.CUBE and m.ns not in got:
                got[m.ns] = {"frame": m.header.frame_id, "center": [m.pose.position.x, m.pose.position.y, m.pose.position.z],
                             "quat_wxyz": [m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z],
                             "size": [m.scale.x, m.scale.y, m.scale.z]}

    for dur in (DurabilityPolicy.TRANSIENT_LOCAL, DurabilityPolicy.VOLATILE):
        node.create_subscription(MarkerArray, f"{ns}/curobo/world", cb, QoSProfile(depth=5, durability=dur))
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not got:
        rclpy.spin_once(node, timeout_sec=0.2)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return got


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--kit-port", type=int, default=9009)
    ap.add_argument("--voxel", type=float, default=0.005)
    ap.add_argument("--no-ros", action="store_true", help="skip reading cuRobo's world")
    args = ap.parse_args()
    vs = args.voxel

    cell = yaml.safe_load((REPO / "config/cell.yaml").read_text())
    planner = cell["planner"]
    boxes = {b["id"]: (np.array(b["min"], float), np.array(b["max"], float)) for b in planner["world_tracking"]["static_objects"]}
    stage = kit_export(args.kit_port)
    meshes = stage["meshes"]

    panel = [k for k in meshes if TABLE_PANEL in k]
    table_top = max(max(p[2] for p in meshes[k]["v"]) for k in panel) if panel else None
    top = table_top if table_top is not None else 0.0

    report: dict = {"voxel_m": vs, "table_top_z": table_top, "boxes": {}, "uncovered": [], "ok": True}
    inside_all: dict[str, list] = {b: [] for b in boxes}
    for path, m in meshes.items():
        if TABLE_PANEL in path or max(p[2] for p in m["v"]) <= top + vs / 2:
            continue
        c = (surface_voxels(m["v"], m["f"], vs, top + vs / 2) + 0.5) * vs
        c = c[c[:, 2] > top + vs / 2]
        if not len(c):
            continue
        covered = np.zeros(len(c), bool)
        for bid, (lo, hi) in boxes.items():
            hit = np.all((c >= lo - vs / 2) & (c <= hi + vs / 2), axis=1)
            covered |= hit
            if hit.any():
                inside_all[bid].append(c[hit])
        left = c[~covered]
        if len(left):
            entry = {"mesh": path.split("/")[-3] + "/" + path.split("/")[-1], "voxels": int(len(left)),
                     "min": np.round(left.min(0), 3).tolist(), "max": np.round(left.max(0), 3).tolist()}
            allowed = [b for b, h in ALLOWED_UNCOVERED.items()
                       if np.all(left[:, 2] <= boxes[b][1][2] + h + vs) and np.all(left[:, :2] >= boxes[b][0][:2] - vs)
                       and np.all(left[:, :2] <= boxes[b][1][:2] + vs)]
            entry["accepted"] = f"above {allowed[0]} (documented)" if allowed else False
            report["uncovered"].append(entry)
            report["ok"] = report["ok"] and bool(allowed)
    for bid, (lo, hi) in boxes.items():
        pts = np.concatenate(inside_all[bid]) if inside_all[bid] else np.zeros((0, 3))
        if not len(pts):
            report["boxes"][bid] = {"empty": True}
            report["ok"] = False
            continue
        tlo, thi = pts.min(0) - vs / 2, pts.max(0) + vs / 2
        report["boxes"][bid] = {"slack_min_mm": np.round(np.maximum(tlo - lo, 0) * 1000).astype(int).tolist(),
                                "slack_max_mm": np.round(np.maximum(hi - thi, 0) * 1000).astype(int).tolist()}

    origin, quat = stage["base_link"]
    report["base_link_world"] = {"xyz": np.round(origin, 5).tolist(), "quat_wxyz": np.round(quat, 6).tolist()}
    if not args.no_ros:
        ns = planner.get("namespace", "/cell/planning")
        got = curobo_boxes(ns)
        if not got:
            report["curobo"] = "no world markers (is the cuRobo planning node up?)"
            report["ok"] = False
        else:
            rot_ok = abs(abs(quat[0]) - 1.0) < 1e-6
            cur = {}
            for bid, (lo, hi) in boxes.items():
                g = got.get(bid)
                if g is None:
                    cur[bid] = "missing"
                    report["ok"] = False
                    continue
                center = np.array(g["center"]) + (np.array(origin) if g["frame"] != "world" and rot_ok else 0)
                err = max(np.abs(center - (lo + hi) / 2).max(), np.abs(np.array(g["size"]) - (hi - lo)).max())
                cur[bid] = {"error_mm": round(float(err) * 1000, 2)}
                report["ok"] = report["ok"] and bool(err < 0.001)
            floor = got.get("workspace_floor")
            if floor:
                ftop = floor["center"][2] + (origin[2] if floor["frame"] != "world" else 0) + floor["size"][2] / 2
                cur["workspace_floor_top_z"] = round(float(ftop), 4)
                if table_top is not None:
                    cur["floor_below_table_mm"] = round(float(table_top - ftop) * 1000, 1)
                    report["ok"] = report["ok"] and bool(0 <= table_top - ftop <= 0.005)
            if not rot_ok:
                cur["note"] = "base_link is rotated on the stage: centres compared in base_link without rotation"
            report["curobo"] = cur
    print(json.dumps(report, indent=1))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
