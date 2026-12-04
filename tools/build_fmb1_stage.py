#!/usr/bin/env python3
"""Put the labmate's fmb1 parts (FMB Board 1 at 0.7) on assets/usd/assembly_room.usd
and take the Board 2 (1.4x) parts off. docs/EXECUTOR_BASELINE.md, EB2.

Run with Isaac Sim's own USD (0.24.5), so the stage is written by the library that
reads it, not by a newer usd-core:

    L=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*)
    PYTHONPATH=$L LD_LIBRARY_PATH=$L/bin ~/isaacsim/python.sh tools/build_fmb1_stage.py [--check-only | --cell-physics | --placements | --fixtures]

Prim names and prim frames stay as they are, so every pose, placement, grasp offset
and mesh in the configs keeps its meaning. For each Board 1 prim in
assets/usd/fmb1/binding.json it:
  1. writes assets/usd/fmb1/<name>.usda: /<name>/<frame_prim> is an Xform at fmb1's
     object frame (t, R from the binding) holding a copy of the fmb1 bundle's visual
     mesh, box colliders and physics material (printed_plastic, bound there);
  2. on the stage: payload -> that file; drops the overs on the old asset's internals
     and the old `physics:mass = 0`; authors the bundle's mass, centre of mass and
     inertia rotated into the prim frame, and its rigid-body solver settings; binds
     the prim's colour from /World/Looks.
Then it deletes the Board 2 prims and their reorient frames, and sets the TF publisher's
targets: Board 2 targets out, the five fmb1 frames in (published as fmb1_occurrence_NN).
Last it authors CELL_PHYSICS and the placement frames derived from fmb1's assembled state
(below), and writes the same placements to config/placements/fmb_assembly_2.yaml;
--cell-physics and --placements do only that, on a stage that already carries the fmb1 parts;
--fixtures authors config/fixtures.yaml's cell fixtures (2026-12-04: the FMB reorientation fixture)
and writes each one's collider as the object registry's OBJ.
tools/clean_stage_render.py strips render products Isaac saved into the stage.

Checks (always, and alone with --check-only): every part's visual mesh lands in world
where the old mesh was (max vertex distance), collider boxes cover the mesh box, mass
props equal the bundle's, no rigid body is nested, no Board 2 prim or target is left,
every TF target resolves, CELL_PHYSICS is in place, every placement frame is fmb1's seat.
Writes the measured numbers into binding.json.
"""
import argparse
import hashlib
import json
import math
import os
import shutil
import sys

from pxr import Gf, Sdf, Usd, UsdGeom

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STAGE = os.environ.get("FMB1_STAGE", os.path.join(REPO, "assets/usd/assembly_room.usd"))
OUT_DIR = os.path.join(REPO, "assets/usd/fmb1")
BINDING = os.path.join(OUT_DIR, "binding.json")
TF_NODE = "/Graph/Objects_TF/PublisherTF"
BOARD2 = ["u_green", "base2", "hex_blue", "hex_red", "inverted_u_brown",
          "u_green_reorient", "inverted_u_brown_reorient"]
MASS_ATTRS = ("physics:mass", "physics:centerOfMass", "physics:diagonalInertia", "physics:principalAxes")
SOLVER_ATTRS = ("physxRigidBody:sleepThreshold", "physxRigidBody:solverPositionIterationCount",
                "physxRigidBody:solverVelocityIterationCount")
# This cell's settings on top of the bundles' (2026-11-24, after records/fmb1-given-s0, where
# an insert pressed into a jammed pile and box-collider overlap was resolved by throwing
# line_green 4.9 m, and base1 slid and turned at every insert):
#   maxDepenetrationVelocity  PhysX's default is unlimited for practical purposes (the labmate's
#                             launcher records 3 m/s from the schema); 0.5 m/s, as PhysX's SDF
#                             troubleshooting advises and the labmate's launcher does for threads
#   enableSpeculativeCCD      the labmate's fmb1 regime plans speculative CCD for moving parts
#   base1 kinematic           the fixture is held: in fmb1 the base is the fixed reference
CELL_PHYSICS = {
    "*": {"physxRigidBody:maxDepenetrationVelocity": (Sdf.ValueTypeNames.Float, 0.5),
          "physxRigidBody:enableSpeculativeCCD": (Sdf.ValueTypeNames.Bool, True)},
    "base1": {"physics:kinematicEnabled": (Sdf.ValueTypeNames.Bool, True)},
}


# Placement frames (2026-11-25, Mohammad: "derive them again"): /World/<FIXTURE>/<part>_placement is
# the part prim's pose, in the fixture prim's frame, with the part seated as in fmb1's assembled
# state (fmb1.assembly-graph.json occurrence assembled_pose, through the binding's prim<-object
# transforms). The earlier frames were measured on the old stage and sat 1-6.55 mm above these
# seats, with line_green and inverted_u_yellow overlapping 5.55 mm. The same numbers go to the
# WatchDog's config/placements/fmb_assembly_2.yaml.
GRAPH = os.path.join(REPO, "benchmark/assemblies/fmb1/artifacts/fmb1.assembly-graph.json")
PLACEMENTS_YAML = os.path.join(REPO, "config/placements/fmb_assembly_2.yaml")
FIXTURE = "base1"


def _rigid(R, t):
    return [list(R[0]) + [t[0]], list(R[1]) + [t[1]], list(R[2]) + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _inv(M):
    Rt = [[M[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(Rt[i][k] * M[k][3] for k in range(3)) for i in range(3)]
    return _rigid(Rt, t)


def derive_placements(binding):
    """{part: (t, (w, x, y, z))}: the seated part prim in the fixture prim's frame, from fmb1."""
    nodes = json.load(open(GRAPH))["nodes"]

    def asm(occ):
        p = nodes[occ]["payload"]["assembled_pose"]
        return _rigid(p["rotation_row_major"], p["translation_m"])

    def prim_from_object(name):
        p = binding["parts"][name]
        return _rigid(p["R_prim_from_object"], p["t_prim_from_object_m"])

    fixture_from_assembly = _mul(prim_from_object(FIXTURE), _inv(asm(binding["parts"][FIXTURE]["occurrence"])))
    out = {}
    for name, p in binding["parts"].items():
        if name == FIXTURE:
            continue
        M = _mul(_mul(fixture_from_assembly, asm(p["occurrence"])), _inv(prim_from_object(name)))
        q = quat_from_R([row[:3] for row in M[:3]])
        w, (x, y, z) = q.GetReal(), q.GetImaginary()
        if w < 0:
            w, x, y, z = -w, -x, -y, -z
        clean = lambda v: 0.0 if abs(v) < 1e-12 else v
        out[name] = ([clean(M[i][3]) for i in range(3)], tuple(clean(v) for v in (w, x, y, z)))
    return out


def derive_symmetries(binding):
    """{part: [(t, (w, x, y, z)), ...]}: the part's proper symmetries other than the identity, as
    prim-frame transforms S (a part at F (x) S occupies exactly what it occupies at F). The group is
    closed from the PROVED rotation generators of fmb1's part graph (BodyN.part-graph.json, about axes
    through the centroid, in the STEP frame), and its order is checked against the certificate."""
    import itertools

    def rot(axis, angle):
        n = math.sqrt(sum(a * a for a in axis)); x, y, z = (a / n for a in axis)
        c, s_, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
        return [[c + x * x * C, x * y * C - z * s_, x * z * C + y * s_],
                [y * x * C + z * s_, c + y * y * C, y * z * C - x * s_],
                [z * x * C - y * s_, z * y * C + x * s_, c + z * z * C]]

    def close(A, B):
        return all(abs(A[i][j] - B[i][j]) < 1e-9 for i in range(4) for j in range(4))

    out = {}
    for name, p in binding["parts"].items():
        if name == FIXTURE:
            continue
        nodes = json.load(open(os.path.join(os.path.dirname(GRAPH), f"{p['body']}.part-graph.json")))["nodes"]
        origin = nodes["frame:object"]["payload"]["origin_step_m"]
        gens = []
        for key, node in nodes.items():
            g = node.get("payload") or {}
            if key.startswith("gen:") and g.get("kind") == "rotation" and g["proof"]["verdict"] == "PROVED":
                Rg = rot(g["direction"], g["angle_rad"])
                c = [g["point_m"][i] - origin[i] for i in range(3)]
                gens.append(_rigid(Rg, [c[i] - sum(Rg[i][k] * c[k] for k in range(3)) for i in range(3)]))
        identity = _rigid([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0])
        group, grew = [identity], True
        while grew:
            grew = False
            for A, G in itertools.product(list(group), gens):
                C = _mul(A, G)
                if not any(close(C, X) for X in group):
                    group.append(C); grew = True
        order = nodes["cert:00"]["payload"]["proper_rotation_order"]
        if len(group) != order:
            sys.exit(f"{name}: closed {len(group)} proper symmetries, certificate says {order}")
        P = _rigid(p["R_prim_from_object"], p["t_prim_from_object_m"])
        syms = []
        for S in group[1:]:
            M = _mul(_mul(P, S), _inv(P))
            q = quat_from_R([row[:3] for row in M[:3]])
            clean = lambda v: 0.0 if abs(v) < 1e-9 else v
            w, x, y, z = (clean(v) for v in (q.GetReal(), *q.GetImaginary()))
            if next(v for v in (w, x, y, z) if v != 0.0) < 0:       # one sign per rotation
                w, x, y, z = -w, -x, -y, -z
            syms.append(([clean(M[i][3]) for i in range(3)], (w, x, y, z)))
        out[name] = syms
    return out


def apply_placements(lay, placements):
    for name, (t, q) in placements.items():
        spec = lay.GetPrimAtPath(f"/World/{FIXTURE}/{name}_placement")
        if spec is None:
            sys.exit(f"/World/{FIXTURE}/{name}_placement not in the stage root layer")
        set_attr(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3, Gf.Vec3d(*t))
        set_attr(spec, "xformOp:orient", Sdf.ValueTypeNames.Quatd, Gf.Quatd(q[0], q[1], q[2], q[3]))


def write_placements_yaml(placements, symmetries):
    lines = [
        f"# Placements of fmb_assembly_2 relative to its fixture ({FIXTURE}): WATCHDOG SIDE ONLY.",
        "# Read by cell_platform_interfaces.placements. The executor's settings deny this file.",
        "# Since 2026-11-25 derived, not measured: fmb1's assembled poses through assets/usd/fmb1/binding.json,",
        "# written with the stage's /World/base1/*_placement frames by tools/build_fmb1_stage.py --placements.",
        "# tools/measure_placements.py on the running sim reproduces them (it reads those frames).",
        "assembly: fmb_assembly_2",
        f"fixture: {FIXTURE}",
        "derived:",
        "  tool: tools/build_fmb1_stage.py --placements",
        "  source: benchmark/assemblies/fmb1/artifacts/fmb1.assembly-graph.json (occurrence assembled_pose)",
        "  binding: assets/usd/fmb1/binding.json",
        "placements:",
    ]
    for name, (t, (w, x, y, z)) in placements.items():
        lines += [f"  {name}_placement:", "    position:"] + [f"    - {round(v, 9)!r}" for v in t]
        lines += ["    orientation_xyzw:"] + [f"    - {round(v, 9)!r}" for v in (x, y, z, w)]
    lines += [
        "# Each part's proper symmetries other than the identity, from fmb1's proved symmetry",
        "# certificates (BodyN.part-graph.json), as transforms S in the part's own prim frame: a part",
        "# at frame (x) S occupies exactly what it occupies at the frame, so it is seated there too.",
        "symmetries:",
    ]
    for name, syms in symmetries.items():
        lines.append(f"  {name}:")
        for t, (w, x, y, z) in syms:
            lines.append(f"  - position: [{', '.join(repr(round(v, 9)) for v in t)}]")
            lines.append(f"    orientation_xyzw: [{', '.join(repr(round(v, 9)) for v in (x, y, z, w))}]")
    with open(PLACEMENTS_YAML, "w") as f:
        f.write("\n".join(lines) + "\n")


def cell_physics_for(name):
    out = dict(CELL_PHYSICS["*"])
    out.update(CELL_PHYSICS.get(name, {}))
    return out


def quat_from_R(R):
    """Unit quaternion (w, x, y, z) of a proper rotation matrix (column-vector convention)."""
    m = R
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return Gf.Quatd(w / n, x / n, y / n, z / n)


def world_mesh(stage, mesh_path):
    """World-space points and triangles (fan-triangulated) of one mesh."""
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(mesh_path))
    xf = UsdGeom.Xformable(mesh.GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    pts = [xf.Transform(Gf.Vec3d(p)) for p in mesh.GetPointsAttr().Get()]
    tris, k = [], 0
    idx = mesh.GetFaceVertexIndicesAttr().Get()
    for n in mesh.GetFaceVertexCountsAttr().Get():
        f = idx[k:k + n]; k += n
        tris += [(f[0], f[i], f[i + 1]) for i in range(1, n - 1)]
    return pts, tris


def _point_triangle(p, a, b, c):
    """Distance from p to triangle abc (Ericson, Real-Time Collision Detection 5.1.5)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = ab * ap, ac * ap
    if d1 <= 0 and d2 <= 0: return (p - a).GetLength()
    bp = p - b; d3, d4 = ab * bp, ac * bp
    if d3 >= 0 and d4 <= d3: return (p - b).GetLength()
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0: return (p - (a + ab * (d1 / (d1 - d3)))).GetLength()
    cp = p - c; d5, d6 = ab * cp, ac * cp
    if d6 >= 0 and d5 <= d6: return (p - c).GetLength()
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0: return (p - (a + ac * (d2 / (d2 - d6)))).GetLength()
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return (p - (b + (c - b) * w)).GetLength()
    den = 1.0 / (va + vb + vc); v, w = vb * den, vc * den
    return (p - (a + ab * v + ac * w)).GetLength()


def surface_distance(m1, m2):
    """Max distance from either mesh's vertices to the other mesh's surface (symmetric)."""
    def one(src, dst):
        pts, (dpts, dtris) = src[0], dst
        return max(min(_point_triangle(q, dpts[i], dpts[j], dpts[k]) for i, j, k in dtris) for q in pts)
    return max(one(m1, m2), one(m2, m1))


def open_parts_stage(path, parts):
    st = Usd.Stage.Open(path, load=Usd.Stage.LoadNone)       # the room and table payloads stay unloaded
    for name in parts:
        st.Load(f"/World/{name}")
    return st


def write_part_asset(name, p):
    src = Sdf.Layer.FindOrOpen(os.path.join(REPO, p["bundle"]))
    body = src.defaultPrim
    path = os.path.join(OUT_DIR, f"{name}.usda")
    if os.path.exists(path):
        os.remove(path)
    lay = Sdf.Layer.CreateNew(path)
    lay.defaultPrim = name
    lay.pseudoRoot.SetInfo("metersPerUnit", 1.0)
    lay.pseudoRoot.SetInfo("kilogramsPerUnit", 1.0)
    lay.pseudoRoot.SetInfo("upAxis", "Z")
    lay.documentation = (f"{name}: the labmate's fmb1 {p['body']} ({p['occurrence']}), FMB Board 1 at 0.7. "
                         "Written by tools/build_fmb1_stage.py from the bundle named in customData; "
                         "the root is this cell's prim frame, the child is fmb1's object frame.")
    root = Sdf.CreatePrimInLayer(lay, f"/{name}")
    root.specifier, root.typeName = Sdf.SpecifierDef, "Xform"
    root.customData = {"fmb1": {"body": p["body"], "occurrence": p["occurrence"], "bundle": p["bundle"],
                                "bundle_sha256": p["bundle_sha256"]}}
    frame = Sdf.CreatePrimInLayer(lay, f"/{name}/{p['frame_prim']}")
    frame.specifier, frame.typeName = Sdf.SpecifierDef, "Xform"
    frame.SetInfo("apiSchemas", Sdf.TokenListOp.CreateExplicit(["MaterialBindingAPI"]))
    t = Sdf.AttributeSpec(frame, "xformOp:translate", Sdf.ValueTypeNames.Double3)
    t.default = Gf.Vec3d(*p["t_prim_from_object_m"])
    o = Sdf.AttributeSpec(frame, "xformOp:orient", Sdf.ValueTypeNames.Quatd)
    o.default = quat_from_R(p["R_prim_from_object"])
    order = Sdf.AttributeSpec(frame, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform)
    order.default = ["xformOp:translate", "xformOp:orient"]
    for child in ("visual", "colliders", "PhysicsMaterials"):
        if not Sdf.CopySpec(src, f"/{body}/{child}", lay, f"/{name}/{p['frame_prim']}/{child}"):
            sys.exit(f"{name}: could not copy {body}/{child}")
    rel = Sdf.RelationshipSpec(frame, "material:binding:physics", custom=False)
    rel.targetPathList.explicitItems = [Sdf.Path(f"/{name}/{p['frame_prim']}/PhysicsMaterials/printed_plastic")]
    rel.SetInfo("bindMaterialAs", "strongerThanDescendants")
    vis = lay.GetPrimAtPath(f"/{name}/{p['frame_prim']}/visual")
    sub = Sdf.AttributeSpec(vis, "subdivisionScheme", Sdf.ValueTypeNames.Token, variability=Sdf.VariabilityUniform)
    sub.default = "none"
    pts = vis.attributes["points"].default
    lo = Gf.Vec3f(*(min(q[i] for q in pts) for i in range(3)))
    hi = Gf.Vec3f(*(max(q[i] for q in pts) for i in range(3)))
    ext = Sdf.AttributeSpec(vis, "extent", Sdf.ValueTypeNames.Float3Array)
    ext.default = [lo, hi]
    lay.Save()
    # what the body root carried in the bundle, to move onto the stage prim
    b = src.GetPrimAtPath(f"/{body}")
    return {k: b.attributes[k].default for k in MASS_ATTRS + SOLVER_ATTRS if k in b.attributes}


def remove_spec(lay, path):
    edit = Sdf.BatchNamespaceEdit()
    edit.Add(path, Sdf.Path.emptyPath)
    if not lay.Apply(edit):
        sys.exit(f"could not remove {path}")


def set_attr(spec, name, type_name, value):
    a = spec.attributes.get(name) if name in spec.attributes else Sdf.AttributeSpec(spec, name, type_name)
    a.default = value


def edit_stage(lay, binding, bundle_root_attrs):
    world = lay.GetPrimAtPath("/World")
    for name, p in binding["parts"].items():
        spec = lay.GetPrimAtPath(f"/World/{name}")
        if spec is None:
            sys.exit(f"/World/{name} not in the stage root layer")
        spec.payloadList.ClearEdits()
        spec.payloadList.prependedItems = [Sdf.Payload(f"./fmb1/{name}.usda")]
        if name in spec.nameChildren:                       # overs on the old asset's internals
            remove_spec(lay, spec.path.AppendChild(name))
        schemas = spec.GetInfo("apiSchemas") if spec.HasInfo("apiSchemas") else Sdf.TokenListOp()
        prepend = list(schemas.prependedItems)
        for s in ("PhysicsRigidBodyAPI", "PhysxRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"):
            if s not in prepend:
                prepend.append(s)
        schemas.prependedItems = prepend
        schemas.deletedItems = [s for s in schemas.deletedItems if s not in prepend]
        spec.SetInfo("apiSchemas", schemas)
        R = Gf.Matrix3d(*[x for row in p["R_prim_from_object"] for x in row])   # row-major = column-vector R
        a = bundle_root_attrs[name]
        q_pa = a["physics:principalAxes"]
        q_R = quat_from_R(p["R_prim_from_object"])
        pa = q_R * Gf.Quatd(q_pa.GetReal(), *q_pa.GetImaginary())
        pa.Normalize()
        t = Gf.Vec3d(*p["t_prim_from_object_m"])
        com = R * Gf.Vec3d(a["physics:centerOfMass"]) + t
        set_attr(spec, "physics:mass", Sdf.ValueTypeNames.Float, float(a["physics:mass"]))
        set_attr(spec, "physics:centerOfMass", Sdf.ValueTypeNames.Point3f, Gf.Vec3f(com))
        set_attr(spec, "physics:diagonalInertia", Sdf.ValueTypeNames.Float3, Gf.Vec3f(a["physics:diagonalInertia"]))
        set_attr(spec, "physics:principalAxes", Sdf.ValueTypeNames.Quatf, Gf.Quatf(pa))
        set_attr(spec, "physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float, float(a["physxRigidBody:sleepThreshold"]))
        set_attr(spec, "physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int,
                 int(a["physxRigidBody:solverPositionIterationCount"]))
        set_attr(spec, "physxRigidBody:solverVelocityIterationCount", Sdf.ValueTypeNames.Int,
                 int(a["physxRigidBody:solverVelocityIterationCount"]))
        rel = spec.relationships.get("material:binding") if "material:binding" in spec.relationships else \
            Sdf.RelationshipSpec(spec, "material:binding", custom=False)
        rel.targetPathList.explicitItems = [Sdf.Path(p["visual_look"])]
        rel.SetInfo("bindMaterialAs", "weakerThanDescendants")
    for name in BOARD2:
        if name in world.nameChildren:
            remove_spec(lay, world.path.AppendChild(name))
    # Kit's metrics-assembler bookkeeping: drop entries for prims that are no longer on the stage
    data = dict(lay.customLayerData)
    ma = dict(data.get("metricsAssembler", {}))
    for key in [k for k in ma if k.startswith("/World/") and k.split("/")[2] not in world.nameChildren]:
        del ma[key]
    data["metricsAssembler"] = ma
    lay.customLayerData = data
    node = lay.GetPrimAtPath(TF_NODE)
    rel = node.relationships["inputs:targetPrims"]
    old = list(rel.targetPathList.explicitItems)
    keep = [t for t in old if not any(str(t) == f"/World/{b}" or str(t).startswith(f"/World/{b}/") for b in BOARD2)]
    add = [Sdf.Path(f"/World/{n}/{p['frame_prim']}") for n, p in binding["parts"].items()]
    rel.targetPathList.explicitItems = keep + [a for a in add if a not in keep]
    return len(old), len(rel.targetPathList.explicitItems)


# The tabletop the parts rest on (the Vention table's panel; its top is at z = 4.9 mm) had no
# physics material, so PhysX's default 0.5/0.5 met the parts' printed_plastic 0.8/0.6 and the
# average combine gave 0.65 static. The labmate's fmb1 regime gives the table 0.8/0.6 (loose end
# closed 2026-11-30): part-on-table friction becomes 0.8/0.6.
TABLE_TOP = "/World/vention/VentionAssembly_393251_v88_0/imported_PANEL_B2F52AEB2A0D_804849_271/Mesh_91"
TABLE_MATERIAL = "/World/Physics_Materials/table_material"
TABLE_FRICTION = {"static": 0.8, "dynamic": 0.6, "restitution": 0.0}


def apply_table_material(lay):
    """A physics material on the tabletop collider, bound for the physics purpose (idempotent)."""
    from pxr import UsdPhysics, UsdShade

    st = Usd.Stage.Open(lay, load=Usd.Stage.LoadNone)
    st.SetEditTarget(lay)
    mat = UsdShade.Material.Define(st, TABLE_MATERIAL)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr().Set(TABLE_FRICTION["static"])
    api.CreateDynamicFrictionAttr().Set(TABLE_FRICTION["dynamic"])
    api.CreateRestitutionAttr().Set(TABLE_FRICTION["restitution"])
    top = st.OverridePrim(TABLE_TOP)
    UsdShade.MaterialBindingAPI.Apply(top).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    return {"table_top": TABLE_TOP, "material": TABLE_MATERIAL, **TABLE_FRICTION}


# base1 on the table (2026-11-30). The nominal layout (captured 2026-11-17, when base1 was still
# dynamic and had settled) has base1 at z = 22.38 mm, its bottom plate on the tabletop. The stage
# kept the pre-settling 24.09 mm, and since base1 became kinematic (2026-11-24) nothing lowered it:
# the USD pose that report_poses, the seats and the checker read floated 1.71 mm above the table,
# and every placed part, resting through its slot on the table, read 1.71 mm below its seat.
LAYOUT = os.path.join(REPO, "config", "layouts", "fmb_assembly_2", "nominal.yaml")


def layout_pose(name):
    import yaml

    entry = (yaml.safe_load(open(LAYOUT)) or {})["parts"][name]
    return [float(v) for v in entry["position"]], [float(v) for v in entry["orientation_xyzw"]]


def apply_fixture_pose(lay, name="base1"):
    """Author the fixture's translate and orient from the nominal layout (idempotent)."""
    spec = lay.GetPrimAtPath(f"/World/{name}")
    pos, (x, y, z, w) = layout_pose(name)
    set_attr(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3, Gf.Vec3d(*pos))
    old = spec.attributes.get("xformOp:orient")
    quat = Gf.Quatd(w, x, y, z) if old is None or old.typeName == Sdf.ValueTypeNames.Quatd else Gf.Quatf(w, x, y, z)
    set_attr(spec, "xformOp:orient", old.typeName if old is not None else Sdf.ValueTypeNames.Quatd, quat)
    return {"prim": f"/World/{name}", "position": pos, "orientation_xyzw": [x, y, z, w]}


# The seat frames on their own TF publisher (2026-11-30). They stay in the stage for plan-given
# runs, and plan-free / executor-baseline runs must not see them. The ROS2PublishTransformTree
# node reads its targets once, when it initialises, so editing targetPrims at runtime never takes
# them off /tf; a node of their own can be switched off and on at runtime with set_disabled (the
# command server's placement_frames), with no USD edit at all.
SEATS_NODE = TF_NODE + "_seats"


def apply_seat_publisher(lay):
    """PublisherTF keeps every target but the seat frames; PublisherTF_seats (a copy: same tick,
    context, sim time and /tf) publishes only those (idempotent)."""
    node = lay.GetPrimAtPath(TF_NODE)
    targets = [Sdf.Path(str(t)) for t in node.relationships["inputs:targetPrims"].targetPathList.explicitItems]
    if lay.GetPrimAtPath(SEATS_NODE) is not None:
        targets += [Sdf.Path(str(t)) for t in lay.GetPrimAtPath(SEATS_NODE).relationships["inputs:targetPrims"].targetPathList.explicitItems]
        lay.GetPrimAtPath(TF_NODE).nameParent.RemoveNameChild(lay.GetPrimAtPath(SEATS_NODE))
    seats = [t for t in targets if str(t).endswith("_placement")]
    rest = [t for t in targets if not str(t).endswith("_placement")]
    if not Sdf.CopySpec(lay, Sdf.Path(TF_NODE), lay, Sdf.Path(SEATS_NODE)):
        sys.exit(f"could not copy {TF_NODE} to {SEATS_NODE}")
    node.relationships["inputs:targetPrims"].targetPathList.explicitItems = list(dict.fromkeys(rest))
    lay.GetPrimAtPath(SEATS_NODE).relationships["inputs:targetPrims"].targetPathList.explicitItems = list(dict.fromkeys(seats))
    return {"tf_targets": len(rest), "seat_targets": [str(t) for t in seats]}


def apply_cell_physics(lay, binding):
    """Author CELL_PHYSICS on the stage root layer's part prims and the table material (idempotent)."""
    for name in binding["parts"]:
        spec = lay.GetPrimAtPath(f"/World/{name}")
        if spec is None:
            sys.exit(f"/World/{name} not in the stage root layer")
        for attr, (type_name, value) in cell_physics_for(name).items():
            set_attr(spec, attr, type_name, value)
    out = {name: {a: v for a, (_, v) in cell_physics_for(name).items()} for name in binding["parts"]}
    out["table"] = apply_table_material(lay)
    out["base1_pose"] = apply_fixture_pose(lay, "base1")
    out["seat_publisher"] = apply_seat_publisher(lay)
    return out


# Cell fixtures (2026-12-04, Mohammad: bring the FMB fixtures for reorienting parts): each entry of
# config/fixtures.yaml becomes /World/<id>, a reference to its bundle (static: a collider and no
# rigid body, so contact never moves it) at its configured pose on the tabletop, its collider bound
# to the table's physics material, its frame on Isaac's TF (PublisherTF, so report_poses, the pose
# channels and the planning world see it). Its collider is also written as the registry's OBJ.
FIXTURES = os.path.join(REPO, "config", "fixtures.yaml")


def load_fixtures():
    import yaml

    return yaml.safe_load(open(FIXTURES)) or {}


def fixture_quat(yaw_deg):
    h = math.radians(float(yaw_deg)) / 2.0
    return Gf.Quatd(math.cos(h), 0.0, 0.0, math.sin(h))


def apply_fixtures(lay):
    """Author every config/fixtures.yaml fixture on the stage root layer (idempotent)."""
    cfg = load_fixtures()
    world = lay.GetPrimAtPath("/World")
    out = {}
    for fid, f in (cfg.get("fixtures") or {}).items():
        path = Sdf.Path(f["prim"])
        spec = lay.GetPrimAtPath(path) or Sdf.PrimSpec(world, path.name, Sdf.SpecifierDef, "Xform")
        rel_asset = "./" + os.path.relpath(os.path.join(REPO, f["asset"]), os.path.dirname(STAGE))
        spec.referenceList.ClearEdits()
        spec.referenceList.prependedItems = [Sdf.Reference(rel_asset)]
        set_attr(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3, Gf.Vec3d(*[float(v) for v in f["position"]]))
        set_attr(spec, "xformOp:orient", Sdf.ValueTypeNames.Quatd, fixture_quat(f.get("yaw_deg", 0.0)))
        set_attr(spec, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, ["xformOp:translate", "xformOp:orient"])
        col = lay.GetPrimAtPath(path.AppendChild("collider")) or Sdf.PrimSpec(spec, "collider", Sdf.SpecifierOver)
        schemas = col.GetInfo("apiSchemas") if col.HasInfo("apiSchemas") else Sdf.TokenListOp()
        if "MaterialBindingAPI" not in schemas.prependedItems:
            schemas.prependedItems = list(schemas.prependedItems) + ["MaterialBindingAPI"]
        col.SetInfo("apiSchemas", schemas)
        rel = col.relationships.get("material:binding:physics") if "material:binding:physics" in col.relationships else \
            Sdf.RelationshipSpec(col, "material:binding:physics", custom=False)
        rel.targetPathList.explicitItems = [Sdf.Path(TABLE_MATERIAL)]
        rel.SetInfo("bindMaterialAs", "weakerThanDescendants")
        if f.get("display_color"):
            vis = lay.GetPrimAtPath(path.AppendChild("visual")) or Sdf.PrimSpec(spec, "visual", Sdf.SpecifierOver)
            set_attr(vis, "primvars:displayColor", Sdf.ValueTypeNames.Color3fArray, [Gf.Vec3f(*f["display_color"])])
        node = lay.GetPrimAtPath(TF_NODE)
        trel = node.relationships["inputs:targetPrims"]
        targets = list(trel.targetPathList.explicitItems)
        if path not in targets:
            trel.targetPathList.explicitItems = targets + [path]
        out[fid] = {"prim": str(path), "reference": rel_asset, "position": f["position"], "yaw_deg": f.get("yaw_deg", 0.0),
                    "obj": write_fixture_obj(f)}
    return out


def fixture_collider(f):
    """(points, triangles) of the fixture bundle's collider mesh, in its prim frame."""
    st = Usd.Stage.Open(os.path.join(REPO, f["asset"]))
    m = UsdGeom.Mesh(st.GetDefaultPrim().GetChild("collider"))
    pts = [tuple(float(c) for c in p) for p in m.GetPointsAttr().Get()]
    cnt, idx = list(m.GetFaceVertexCountsAttr().Get()), list(m.GetFaceVertexIndicesAttr().Get())
    tris, k = [], 0
    for c in cnt:
        tris += [(idx[k], idx[k + j], idx[k + j + 1]) for j in range(1, c - 1)]
        k += c
    return pts, tris


def write_fixture_obj(f):
    pts, tris = fixture_collider(f)
    out = os.path.join(REPO, f["mesh_obj"])
    with open(out, "w") as fh:
        fh.write(f"# {os.path.basename(f['asset'])} collider, prim frame (tools/build_fmb1_stage.py --fixtures)\n")
        fh.writelines(f"v {x:.9f} {y:.9f} {z:.9f}\n" for x, y, z in pts)
        fh.writelines(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in tris)
    return {"path": f["mesh_obj"], "vertices": len(pts), "triangles": len(tris)}


def check_fixtures(stage_path):
    """Every configured fixture on the stage where the config puts it: static (collider, no rigid
    body), its bottom on the tabletop, on the TF publisher, and its registry OBJ equal to its collider."""
    from pxr import UsdPhysics

    cfg = load_fixtures()
    st = Usd.Stage.Open(stage_path, load=Usd.Stage.LoadNone)
    problems, report = [], {}
    targets = [str(t) for t in st.GetPrimAtPath(TF_NODE).GetRelationship("inputs:targetPrims").GetTargets()]
    for fid, f in (cfg.get("fixtures") or {}).items():
        p = st.GetPrimAtPath(f["prim"])
        if not p.IsValid():
            problems.append(f"{fid}: {f['prim']} not on the stage (run --fixtures)")
            continue
        xf = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        t, q = xf.ExtractTranslation(), xf.ExtractRotationQuat()
        want_q = fixture_quat(f.get("yaw_deg", 0.0))
        dpos = max(abs(a - b) for a, b in zip(t, f["position"]))
        dang = math.degrees(2 * math.acos(min(1.0, abs(Gf.Dot(Gf.Quatd(q.GetReal(), *q.GetImaginary()).GetNormalized(), want_q)))))
        col = p.GetChild("collider")
        rigid = [str(r.GetPath()) for r in Usd.PrimRange(p) if r.HasAPI(UsdPhysics.RigidBodyAPI)]
        low = None
        if col.IsValid():
            pts = UsdGeom.Mesh(col).GetPointsAttr().Get() or []
            cxf = UsdGeom.Xformable(col).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            low = min(cxf.Transform(Gf.Vec3d(*v))[2] for v in pts) if pts else None
        obj_pts, _ = fixture_collider(f)
        obj_ok = os.path.isfile(os.path.join(REPO, f["mesh_obj"])) and sum(
            1 for line in open(os.path.join(REPO, f["mesh_obj"])) if line.startswith("v ")) == len(obj_pts)
        report[fid] = {"position_err_m": round(dpos, 9), "yaw_err_deg": round(dang, 6), "collider": col.IsValid() and col.HasAPI(UsdPhysics.CollisionAPI),
                       "rigid_bodies": rigid, "bottom_z": low, "tf_target": f["prim"] in targets, "obj_matches": obj_ok}
        if dpos > 1e-6 or dang > 1e-4:
            problems.append(f"{fid}: pose off the config by {dpos} m / {dang} deg")
        if not report[fid]["collider"]:
            problems.append(f"{fid}: no collider with CollisionAPI")
        if rigid:
            problems.append(f"{fid}: rigid bodies {rigid} (a fixture must be static)")
        if low is None or abs(low - float(cfg["table_top_z"])) > 1e-5:
            problems.append(f"{fid}: collider bottom at z {low}, table top {cfg['table_top_z']}")
        if not report[fid]["tf_target"]:
            problems.append(f"{fid}: not a PublisherTF target")
        if not obj_ok:
            problems.append(f"{fid}: {f['mesh_obj']} missing or not the collider (run --fixtures)")
    return problems, report


def check(stage_path, binding, old_world=None, bundle_root_attrs=None):
    names = list(binding["parts"])
    st = open_parts_stage(stage_path, names)
    problems, report = [], {}
    for name, p in binding["parts"].items():
        root = st.GetPrimAtPath(f"/World/{name}")
        frame = root.GetPrimAtPath(p["frame_prim"]) if root else None
        if not frame or not frame.IsValid():
            problems.append(f"{name}: {p['frame_prim']} missing"); continue
        r = {}
        new = world_mesh(st, frame.GetPath().AppendChild("visual"))
        if old_world is not None:
            r["world_vertex_dev_mm"] = surface_distance(old_world[name], new) * 1000.0
            if r["world_vertex_dev_mm"] > 1e-3:
                problems.append(f"{name}: moved {r['world_vertex_dev_mm']:.6f} mm")
        # colliders: union of the box bounds equals the visual mesh box (in the frame)
        cache = UsdGeom.XformCache()
        to_frame = cache.GetLocalToWorldTransform(frame).GetInverse()
        lo, hi = [1e9] * 3, [-1e9] * 3
        for c in Usd.PrimRange(frame.GetChild("colliders")):
            if c.GetTypeName() != "Cube":
                continue
            m = cache.GetLocalToWorldTransform(c) * to_frame
            for corner in [Gf.Vec3d(x, y, z) for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]:
                q = m.Transform(corner)
                lo = [min(lo[i], q[i]) for i in range(3)]; hi = [max(hi[i], q[i]) for i in range(3)]
        mlo, mhi = frame.GetChild("visual").GetAttribute("extent").Get()
        r["collider_box_vs_mesh_box_mm"] = max(max(abs(lo[i] - mlo[i]), abs(hi[i] - mhi[i])) for i in range(3)) * 1000
        if r["collider_box_vs_mesh_box_mm"] > 1e-3:
            problems.append(f"{name}: collider box differs from mesh box by {r['collider_box_vs_mesh_box_mm']:.4f} mm")
        # mass properties: inertia tensor in the prim frame equals R I_bundle R^T
        mass = root.GetAttribute("physics:mass").Get()
        r["mass_kg"] = mass
        if bundle_root_attrs is not None:
            a = bundle_root_attrs[name]
            if abs(mass - a["physics:mass"]) > 1e-9:
                problems.append(f"{name}: mass {mass} != bundle {a['physics:mass']}")

            def tensor(q, d):
                M = Gf.Matrix3d().SetRotate(q)         # Gf row-vector form: v' = v * M
                D = Gf.Matrix3d(d[0], 0, 0, 0, d[1], 0, 0, 0, d[2])
                return M.GetTranspose() * D * M        # = Rc D Rc^T with Rc = M^T
            pa_new = root.GetAttribute("physics:principalAxes").Get()
            d = root.GetAttribute("physics:diagonalInertia").Get()
            I_new = tensor(Gf.Quatd(pa_new.GetReal(), *pa_new.GetImaginary()), d)
            qb = a["physics:principalAxes"]
            I_b = tensor(Gf.Quatd(qb.GetReal(), *qb.GetImaginary()), a["physics:diagonalInertia"])
            Rrow = Gf.Matrix3d(*[x for row in p["R_prim_from_object"] for x in row]).GetTranspose()  # row-vector form
            I_expect = Rrow.GetTranspose() * I_b * Rrow
            r["inertia_max_abs_diff"] = max(abs(I_new[i][j] - I_expect[i][j]) for i in range(3) for j in range(3))
            scale = max(abs(I_expect[i][j]) for i in range(3) for j in range(3))
            if r["inertia_max_abs_diff"] > 1e-6 * scale:            # float32 storage of the quaternion
                problems.append(f"{name}: inertia off by {r['inertia_max_abs_diff']:.3e}")
        for attr, (_, value) in cell_physics_for(name).items():
            got = root.GetAttribute(attr).Get() if root.GetAttribute(attr) else None
            if got is None or (abs(got - value) > 1e-6 if isinstance(value, float) else got != value):
                problems.append(f"{name}: {attr} = {got}, want {value}")
        r["cell_physics"] = {a: root.GetAttribute(a).Get() for a in cell_physics_for(name)}
        nested = [str(d.GetPath()) for d in Usd.PrimRange(root)
                  if d != root and "PhysicsRigidBodyAPI" in d.GetAppliedSchemas()]
        if nested:
            problems.append(f"{name}: nested rigid bodies {nested}")
        report[name] = r
    for name, (t, q) in derive_placements(binding).items():
        pl = st.GetPrimAtPath(f"/World/{FIXTURE}/{name}_placement")
        if not pl.IsValid():
            problems.append(f"{name}_placement missing"); continue
        gt, gq = pl.GetAttribute("xformOp:translate").Get(), pl.GetAttribute("xformOp:orient").Get()
        dt = max(abs(gt[i] - t[i]) for i in range(3)) * 1000.0
        dq = Gf.Quatd(q[0], q[1], q[2], q[3]).GetInverse() * Gf.Quatd(gq.GetReal(), *gq.GetImaginary())
        da = math.degrees(2 * math.acos(min(1.0, abs(dq.GetReal()))))
        report.setdefault(name, {})["placement_vs_fmb1_seat"] = {"mm": dt, "deg": da}
        if dt > 1e-6 or da > 1e-6:
            problems.append(f"{name}_placement is {dt:.4f} mm / {da:.4f} deg from fmb1's seat (run --placements)")
    for b in BOARD2:
        if st.GetPrimAtPath(f"/World/{b}").IsValid():
            problems.append(f"Board 2 prim /World/{b} still on the stage")
    from pxr import UsdPhysics, UsdShade

    top = st.GetPrimAtPath(TABLE_TOP)
    bound = str(UsdShade.MaterialBindingAPI(top).GetDirectBinding(materialPurpose="physics").GetMaterialPath()) if top else ""
    mat = st.GetPrimAtPath(TABLE_MATERIAL)
    fr = UsdPhysics.MaterialAPI(mat).GetStaticFrictionAttr().Get() if mat and mat.HasAPI(UsdPhysics.MaterialAPI) else None
    report["table_material"] = {"bound": bound, "static_friction": fr}
    b1 = UsdGeom.Xformable(st.GetPrimAtPath("/World/base1")).ComputeLocalToWorldTransform(0).ExtractTranslation()
    want, _ = layout_pose("base1")
    off = max(abs(b1[i] - want[i]) for i in range(3))
    report["base1_vs_layout_mm"] = round(off * 1000, 4)
    seats_prim = st.GetPrimAtPath(SEATS_NODE)
    seat_targets = [str(t) for t in seats_prim.GetRelationship("inputs:targetPrims").GetTargets()] if seats_prim else []
    main_targets = [str(t) for t in st.GetPrimAtPath(TF_NODE).GetRelationship("inputs:targetPrims").GetTargets()]
    report["seat_publisher"] = seat_targets
    if len(seat_targets) != 4 or any(t.endswith("_placement") for t in main_targets):
        problems.append(f"the seat frames must be on {SEATS_NODE} alone (run --cell-physics)")
    if off > 1e-5:
        problems.append(f"base1 is {off * 1000:.3f} mm from its nominal-layout pose (run --cell-physics)")
    if bound != TABLE_MATERIAL or fr is None or abs(fr - TABLE_FRICTION["static"]) > 1e-6:
        problems.append(f"tabletop {TABLE_TOP} has no {TABLE_MATERIAL} physics binding (run --cell-physics)")
    targets = st.GetPrimAtPath(TF_NODE).GetRelationship("inputs:targetPrims").GetTargets()
    for t in targets:
        if any(str(t).startswith(f"/World/{b}") for b in BOARD2):
            problems.append(f"TF target {t} is Board 2")
        top = str(t).split("/")[2]
        if top in binding["parts"] and not st.GetPrimAtPath(t).IsValid():
            problems.append(f"TF target {t} does not resolve")
    return problems, report, [str(t) for t in targets]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--cell-physics", action="store_true", help="author CELL_PHYSICS on a stage that already has fmb1")
    ap.add_argument("--placements", action="store_true",
                    help="author the fmb1-derived placement frames (and the WatchDog's placements file) "
                         "on a stage that already has fmb1")
    ap.add_argument("--fixtures", action="store_true",
                    help="author config/fixtures.yaml's cell fixtures (and their registry OBJ) on a stage that already has fmb1")
    args = ap.parse_args()
    binding = json.load(open(BINDING))
    print("USD", Usd.GetVersion())
    if args.cell_physics or args.placements or args.fixtures:
        lay = Sdf.Layer.FindOrOpen(STAGE)
        if not any(str(pl.assetPath).startswith("./fmb1/") for pl in lay.GetPrimAtPath("/World/base1").payloadList.prependedItems):
            sys.exit("the stage does not carry the fmb1 parts yet; run without flags first")
        if args.cell_physics:
            print("authored:", json.dumps(apply_cell_physics(lay, binding)))
        if args.placements:
            placements = derive_placements(binding)
            apply_placements(lay, placements)
            write_placements_yaml(placements, derive_symmetries(binding))
            print("placements:", json.dumps(placements))
        if args.fixtures:
            print("fixtures:", json.dumps(apply_fixtures(lay)))
        lay.Save()
        args.check_only = True
    if args.check_only:
        attrs = {}
        for n, p in binding["parts"].items():
            src = Sdf.Layer.FindOrOpen(os.path.join(REPO, p["bundle"]))     # keep the layer alive while reading
            attrs[n] = {k: v.default for k, v in src.GetPrimAtPath("/" + p["body"]).attributes.items()}
        problems, report, targets = check(STAGE, binding, bundle_root_attrs=attrs)
        fixture_problems, report["fixtures"] = check_fixtures(STAGE)
        problems += fixture_problems
        print(json.dumps(report, indent=1)); print("TF targets:", targets)
        print("PROBLEMS:" if problems else "all checks passed", *problems, sep="\n  ")
        return 1 if problems else 0
    lay = Sdf.Layer.FindOrOpen(STAGE)
    if any(str(pl.assetPath).startswith("./fmb1/") for pl in lay.GetPrimAtPath("/World/base1").payloadList.prependedItems):
        sys.exit("the stage already carries the fmb1 parts; run with --check-only")
    backup = os.path.join(os.environ.get("FMB1_BACKUP_DIR", "/tmp"), "assembly_room.before_fmb1.usd")
    shutil.copy2(STAGE, backup)
    st_old = open_parts_stage(STAGE, binding["parts"])
    old_world = {}
    for name in binding["parts"]:
        meshes = [p for p in Usd.PrimRange(st_old.GetPrimAtPath(f"/World/{name}")) if p.IsA(UsdGeom.Mesh)]
        if len(meshes) != 1:
            sys.exit(f"{name}: expected one mesh in the old asset, found {len(meshes)}")
        old_world[name] = world_mesh(st_old, meshes[0].GetPath())
    del st_old
    os.makedirs(OUT_DIR, exist_ok=True)
    attrs = {name: write_part_asset(name, p) for name, p in binding["parts"].items()}
    lay = Sdf.Layer.FindOrOpen(STAGE)
    lay.Reload(force=True)
    before, after = edit_stage(lay, binding, attrs)
    apply_cell_physics(lay, binding)
    placements = derive_placements(binding)
    apply_placements(lay, placements)
    lay.Save()
    write_placements_yaml(placements, derive_symmetries(binding))
    print(f"TF targets {before} -> {after}")
    problems, report, targets = check(STAGE, binding, old_world, attrs)
    binding["built"] = {"by": "tools/build_fmb1_stage.py", "usd": list(Usd.GetVersion()),
                        "checks": report, "tf_targets": targets,
                        "stage_sha256": hashlib.sha256(open(STAGE, "rb").read()).hexdigest(),
                        "previous_stage": "git (the committed assets/usd/assembly_room.usd); a copy was left at " + backup}
    json.dump(binding, open(BINDING, "w"), indent=2)
    print(json.dumps(report, indent=1))
    if problems:
        print("PROBLEMS (stage written; previous stage kept at", backup + "):", *problems, sep="\n  ")
        return 1
    print("all checks passed; previous stage kept at", backup)
    return 0


if __name__ == "__main__":
    sys.exit(main())
