"""Probe P1/P2: what does the (deprecated) PhysX lidar (isaacsim.sensors.physx) do with geometry near / around it?

Answers the questions the CAD scan-band design depends on (docs/CAD_MODE.md):
  * are triangle-mesh back faces culled (single-sided) for the lidar raycast?
  * is geometry closer than min_range skipped (ray continues) or does it block the ray?
  * does a kinematic body in a fully filtered collision group (no contacts) still block lidar rays?
  * does an SDF triangle mesh on a DYNAMIC body work as an exact (not convex) raycast target?
  * does a triangle mesh with approximation none on a dynamic body become a convex hull?
  * does a kinematic body moved with the tensor API (set_kinematic_targets / set_transforms) move for the lidar?

One lane per case at y = 3*i: lidar at (0, y, 0.5) looking +x (11 rays, 10 deg fov, static = all rays each frame),
min range 0.10, max 20, a wall whose front face is at x = 2.0. The centre ray distance is reported.
Run (inside isaac-sim-620, no ROS needed):  /isaac-sim/python.sh tools/probe_selfhit.py --out logs/cad/probe_selfhit.json
"""
import argparse
import json
import math
import os
import time

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=None)
ap.add_argument("--steps", type=int, default=30)
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "limit_cpu_threads": 4})
import carb  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, Vt  # noqa: E402

app_utils.enable_extension("isaacsim.sensors.physx")
app.update()
from isaacsim.sensors.physx import _range_sensor  # noqa: E402

LI = _range_sensor.acquire_lidar_sensor_interface()
stage = omni.usd.get_context().get_stage()
stage_utils.set_stage_units(meters_per_unit=1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.Xform.Define(stage, "/World")


def cube(path, pos, size, collide=True):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def mesh(path, tris, approx="none", double_sided=False, pos=(0, 0, 0)):
    """tris: list of (a,b,c) points, CCW seen from the side the normal points to (rightHanded)."""
    m = UsdGeom.Mesh.Define(stage, path)
    pts = [p for t in tris for p in t]
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(tris)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(list(range(len(pts)))))
    m.CreateDoubleSidedAttr(double_sided)
    m.CreateSubdivisionSchemeAttr("none")
    UsdGeom.Xformable(m).AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    mc = UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim())
    mc.CreateApproximationAttr(approx)
    if approx == "sdf":
        PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(m.GetPrim()).CreateSdfResolutionAttr(64)
    return m


def quad_x(x0, half, facing):
    """square in the plane x = x0 (local), normal -x if facing == 'lidar' (towards the origin) else +x."""
    a, b, c, d = (x0, -half, -half), (x0, half, -half), (x0, half, half), (x0, -half, half)
    if facing == "lidar":  # normal -x: order a, d, c / a, c, b  (CCW seen from -x)
        return [(a, d, c), (a, c, b)]
    return [(a, b, c), (a, c, d)]


def box_shell(h, outward=True):
    """closed cube shell |x|,|y|,|z| <= h, triangles with outward (or inward) normals."""
    tris = []
    for ax in range(3):
        for s in (-1, 1):
            u, v = [k for k in range(3) if k != ax]
            corners = []
            for cu, cv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = [0.0, 0.0, 0.0]
                p[ax], p[u], p[v] = s * h, cu * h, cv * h
                corners.append(tuple(p))
            a, b, c, d = corners
            n = np.cross(np.subtract(b, a), np.subtract(c, a))
            want = np.zeros(3)
            want[ax] = s if outward else -s
            if np.dot(n, want) > 0:
                tris += [(a, b, c), (a, c, d)]
            else:
                tris += [(a, c, b), (a, d, c)]
    return tris


cube("/World/Ground", (0, 0, -0.05), (400, 400, 0.1))
# a group that collides with nothing (invertFilteredGroups + empty filter list)
grp = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/noncontact")
grp.CreateInvertFilteredGroupsAttr(True)
grp_col = grp.GetCollidersCollectionAPI()

CASES = []


def lane(name, note):
    i = len(CASES)
    y = 3.0 * i
    root = f"/World/L{i}"
    UsdGeom.Xform.Define(stage, root)
    cube(f"{root}/wall", (2.05, y, 0.5), (0.1, 2.0, 1.0))
    CASES.append({"name": name, "note": note, "y": y, "root": root, "lidar": f"{root}/lidar"})
    return root, y


def make_body(path, pos, kinematic, gravity=False):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    rb = UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    rb.CreateKinematicEnabledAttr(kinematic)
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(1.0)
    if not gravity:
        PhysxSchema.PhysxRigidBodyAPI.Apply(x.GetPrim()).CreateDisableGravityAttr(True)
    return x


r, y = lane("baseline", "nothing but the wall -> 2.0")
r, y = lane("shell_out_0.08", "closed cube shell half 0.08 around the lidar, OUTWARD normals (lidar sees back faces)")
mesh(f"{r}/shell", box_shell(0.08, True), pos=(0, y, 0.5))
r, y = lane("shell_in_0.08", "same shell, INWARD normals (front faces at 0.08 < min 0.10)")
mesh(f"{r}/shell", box_shell(0.08, False), pos=(0, y, 0.5))
r, y = lane("shell_out_0.20", "outward shell half 0.20 (back faces beyond min range)")
mesh(f"{r}/shell", box_shell(0.20, True), pos=(0, y, 0.5))
r, y = lane("shell_in_0.20", "inward shell half 0.20 (front faces at 0.20 beyond min range) -> expect 0.20")
mesh(f"{r}/shell", box_shell(0.20, False), pos=(0, y, 0.5))
r, y = lane("quad_face_0.05", "triangle quad at 0.05 facing the lidar (inside min range)")
mesh(f"{r}/q", quad_x(0.05, 0.3, "lidar"), pos=(0, y, 0.5))
r, y = lane("quad_away_0.05", "quad at 0.05 facing away")
mesh(f"{r}/q", quad_x(0.05, 0.3, "away"), pos=(0, y, 0.5))
r, y = lane("quad_face_0.5", "quad at 0.5 facing the lidar -> expect 0.5")
mesh(f"{r}/q", quad_x(0.5, 0.3, "lidar"), pos=(0, y, 0.5))
r, y = lane("quad_away_0.5", "quad at 0.5 facing away -> 2.0 if single sided")
mesh(f"{r}/q", quad_x(0.5, 0.3, "away"), pos=(0, y, 0.5))
r, y = lane("quad_away_0.5_doubleSided", "quad at 0.5 facing away, UsdGeom doubleSided=true")
mesh(f"{r}/q", quad_x(0.5, 0.3, "away"), double_sided=True, pos=(0, y, 0.5))
r, y = lane("box_cube_0.08_around", "UsdGeom.Cube collider (analytic box) half 0.08 around the lidar")
cube(f"{r}/c", (0, y, 0.5), (0.16, 0.16, 0.16))
r, y = lane("kin_quad_face_0.5_nocontact", "quad facing at 0.5 on a KINEMATIC body in a no-contact collision group -> expect 0.5")
b = make_body(f"{r}/kin", (0, y, 0.5), kinematic=True)
q = mesh(f"{r}/kin/q", quad_x(0.5, 0.3, "lidar"))
grp_col.GetIncludesRel().AddTarget(q.GetPath())
CASES[-1]["kin"] = f"{r}/kin"
r, y = lane("kin_moved_tensor", "kinematic no-contact quad body spawned 3 m below; moved by tensor API set_transforms to x 0.7 -> expect 0.7")
b = make_body(f"{r}/kin", (0, y, -3.0), kinematic=True)
q = mesh(f"{r}/kin/q", quad_x(0.7, 0.3, "lidar"))
grp_col.GetIncludesRel().AddTarget(q.GetPath())
CASES[-1]["kin_move"] = f"{r}/kin"
r, y = lane("kin_target_tensor", "kinematic no-contact quad body spawned 3 m below; driven by set_kinematic_targets to x 0.9 -> expect 0.9")
b = make_body(f"{r}/kin", (0, y, -3.0), kinematic=True)
q = mesh(f"{r}/kin/q", quad_x(0.9, 0.3, "lidar"))
grp_col.GetIncludesRel().AddTarget(q.GetPath())
CASES[-1]["kin_target"] = f"{r}/kin"
r, y = lane("sdf_dyn_quadbox_face_0.5", "SDF mesh (thin closed slab, front face at 0.5) on a DYNAMIC no-gravity no-contact body -> 0.5 if exact")
b = make_body(f"{r}/dyn", (0, y, 0.5), kinematic=False)
slab = [t for t in box_shell(0.5, True)]
# slab x 0.5..0.52, y,z +-0.3: scale a unit shell
sl = []
for t in box_shell(1.0, True):
    sl.append(tuple((0.51 + 0.01 * p[0], 0.3 * p[1], 0.3 * p[2]) for p in t))
q = mesh(f"{r}/dyn/q", sl, approx="sdf")
grp_col.GetIncludesRel().AddTarget(q.GetPath())
r, y = lane("sdf_dyn_shell_out_0.20", "SDF outward shell half 0.20 around the lidar on a dynamic no-contact body")
b = make_body(f"{r}/dyn", (0, y, 0.5), kinematic=False)
q = mesh(f"{r}/dyn/q", box_shell(0.20, True), approx="sdf")
grp_col.GetIncludesRel().AddTarget(q.GetPath())
r, y = lane("none_dyn_L", "approximation none on a DYNAMIC body: L-shaped (concave) quads; convex-hull fallback would hit at 0.3")
b = make_body(f"{r}/dyn", (0, y, 0.5), kinematic=False)
# concave: a quad facing the lidar at 0.8 plus one off to the side at x 0.3 (y 0.5..1.0): hull would cover 0.3 on axis
tl = quad_x(0.8, 0.3, "lidar") + [tuple((0.3, p[1] + 0.8, p[2]) for p in t) for t in quad_x(0.0, 0.2, "lidar")]
q = mesh(f"{r}/dyn/q", tl, approx="none")
grp_col.GetIncludesRel().AddTarget(q.GetPath())
r, y = lane("lidar_on_kin_body_with_quad", "lidar is a CHILD of a kinematic body that owns a quad facing it at 0.5 (self-ignore?)")
b = make_body(f"{r}/kinp", (0, y, 0.5), kinematic=True)
q = mesh(f"{r}/kinp/q", quad_x(0.5, 0.3, "lidar"))
CASES[-1]["lidar_parent"] = f"{r}/kinp"

for c in CASES:
    parent = c.get("lidar_parent")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/lidar" if parent else "/lidar", parent=parent or c["root"],
        translation=Gf.Vec3d(0, 0, 0) if parent else Gf.Vec3d(0, c["y"], 0.5), orientation=Gf.Quatd(1, 0, 0, 0),
        min_range=0.10, max_range=20.0, draw_points=False, draw_lines=False, horizontal_fov=10.0, vertical_fov=1.0,
        horizontal_resolution=1.0, vertical_resolution=1.0, rotation_rate=0.0, high_lod=False, yaw_offset=0.0,
        enable_semantics=False)
    if parent:
        c["lidar"] = f"{parent}/lidar"
app.update()

SimulationManager.setup_simulation(dt=0.01, device="cpu")
for pr in stage.Traverse():
    if pr.GetTypeName() == "PhysicsScene":
        sc = UsdPhysics.Scene(pr)
        sc.GetGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
        sc.GetGravityMagnitudeAttr().Set(9.81)
SimulationManager.enable_fabric(True)
app_utils.play()
app.update()

import warp as wp  # noqa: E402

sv = SimulationManager.get_physics_simulation_view()
moves = [c for c in CASES if "kin_move" in c or "kin_target" in c]
views = {}
for c in moves:
    p = c.get("kin_move") or c.get("kin_target")
    views[c["name"]] = sv.create_rigid_body_view(p)
log = []
for k in range(args.steps):
    for c in moves:
        v = views[c["name"]]
        tf = np.array([[0.0, c["y"], 0.5, 0, 0, 0, 1]], dtype=np.float32)
        idx = wp.from_numpy(np.array([0], dtype=np.int32), dtype=wp.int32, device="cpu")
        if "kin_move" in c:
            v.set_transforms(wp.from_numpy(tf, dtype=wp.float32, device="cpu"), idx)
        else:
            v.set_kinematic_targets(wp.from_numpy(tf, dtype=wp.float32, device="cpu"), idx)
    app.update()

res = {}
for c in CASES:
    d = np.array(LI.get_linear_depth_data(c["lidar"]))
    flat = d.reshape(-1) if d.size else d
    centre = float(flat[len(flat) // 2]) if flat.size else None
    res[c["name"]] = {"note": c["note"], "centre": None if centre is None else round(centre, 4),
                      "all": [round(float(v), 3) for v in flat.tolist()]}
    print(f"[probe] {c['name']:32s} centre {centre}  ({c['note']})", flush=True)
for c in moves:
    tf = views[c["name"]].get_transforms().numpy()
    res[c["name"]]["body_pose"] = [round(float(v), 3) for v in tf[0][:3]]
    print(f"[probe] {c['name']} body pose {tf[0][:3]}", flush=True)
if args.out:
    json.dump(res, open(args.out, "w"), indent=1)
app_utils.stop()
app.close()
