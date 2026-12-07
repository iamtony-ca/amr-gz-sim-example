"""Build the fleet-optimised CAD robot USD from the copied prev_sim asset (assets/amr_cad, read as input only).

Input : assets/amr_cad/usd/amr_cad.usda (19 active rigid bodies, CAD masses/inertias, joints, arm in carry pose fixed),
        assets/amr_cad/usd/meshes/*_{gz,hires}.usdc (CAD visual LODs, referenced as payloads, not copied),
        isaac/assets/robot_cad/scanband_gz.usda (extract_scanband.py: exact CAD triangles of z 0.10-0.30).
Output: isaac/assets/robot_cad/amr_cad_fleet_{fixed,passive}.usda + build_report.json

Structure (fixed):   /amr (Xform, defaultPrim; variantSet 'visual' = gz (default) | hires | none)
                       base_link   RigidBody + ArticulationRoot; every fixed link merged (arm 7 + gripper 3, casters 4,
                                   bogies 2); CAD mass/COM/inertia combined (parallel axis theorem)
                         collisions/ hull_lower (prism of the CAD section hull z 0.035-0.10), hull_upper (z 0.30-0.642),
                                     6 upper boxes of the CAD URDF (chassis_lower 0.63 box NOT used: it encloses the
                                     lidars), caster_{fl,fr,bl,br} spheres r 0.0375 at (+-0.187, +-0.187, 0.0375)
                                     -> nothing between z 0.10 and 0.30 except the scan band below
                         scanband   the exact CAD band mesh (reference to scanband_gz.usda), approximation 'sdf' so it
                                    may sit on a dynamic body; run_fleet puts it in a collision group that collides with
                                    nothing (lidar raycasts only, probe P1/P2)
                         imu_link   Xform at the base origin (same as the RSP URDF imu_link)
                       left/right_wheel_link  sphere collider r 0.0675 (sphere wheels gave exact kinematics before)
                       joints/left_wheel_joint, right_wheel_joint (Revolute Y, body0 base_link, CAD drive damping 1000,
                                   maxForce 50, maxJointVelocity 1800 deg/s)
          (passive): + left/right_bogie_link (rocker + its front caster), Revolute Y +-2.005 deg, damping 1 N m s/rad;
                       wheels hang on the bogies like the CAD asset.
Run   : source tools/pxr_env.sh; $PXR_PY tools/build_cad_fleet_robot.py
"""
import argparse
import hashlib
import json
import math
import os

import numpy as np
import pxr

if os.environ.get("ISF_PXR_EXTRA"):  # plain python (tools/pxr_env.sh): PhysxSchema lives in another extension
    pxr.__path__.append(os.path.join(os.environ["ISF_PXR_EXTRA"], "pxr"))
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(WS, "isaac/assets/robot_cad")
ap = argparse.ArgumentParser()
ap.add_argument("--src", default=os.path.join(WS, "assets/amr_cad/usd/amr_cad.usda"))
ap.add_argument("--hull-vertex-limit", type=int, default=32, help="max polygon vertices of the contact prisms")
ap.add_argument("--sdf-resolution", type=int, default=32)
ap.add_argument("--vel-iters", type=int, default=1, help="articulation solver velocity iterations, fixed variant (legacy 1)")
ap.add_argument("--passive-vel-iters", type=int, default=4, help="same for the passive variant (CAD asset value 4)")
args = ap.parse_args()

MESH_DIR_REL = os.path.relpath(os.path.join(WS, "assets/amr_cad/usd/meshes"), OUT)
SRC = Usd.Stage.Open(args.src)


# ------------------------------------------------------------------ math helpers (column vectors)
def q2m(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def m2q(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    return q


def gq(q):  # Gf quat -> (w,x,y,z)
    return (q.GetReal(), *q.GetImaginary())


# ------------------------------------------------------------------ read the CAD links (flat under /amr)
LINKS = {}
for p in SRC.GetPrimAtPath("/amr").GetChildren():
    if not p.HasAPI(UsdPhysics.RigidBodyAPI) or not p.IsActive():
        continue
    x = UsdGeom.Xformable(p)
    t = p.GetAttribute("xformOp:translate").Get()
    o = p.GetAttribute("xformOp:orient").Get()
    m = UsdPhysics.MassAPI(p)
    LINKS[p.GetName()] = {
        "pos": np.array(t, dtype=np.float64), "R": q2m(*gq(o)), "orient": gq(o),
        "mass": float(m.GetMassAttr().Get()), "com": np.array(m.GetCenterOfMassAttr().Get(), dtype=np.float64),
        "I": np.array(m.GetDiagonalInertiaAttr().Get(), dtype=np.float64), "pax": gq(m.GetPrincipalAxesAttr().Get())}
TOTAL = sum(v["mass"] for v in LINKS.values())
JOINTS = {}
for j in SRC.GetPrimAtPath("/amr/joints").GetChildren():
    if j.IsActive():
        JOINTS[j.GetName()] = j


def inertia_world(lk):
    """(mass, com in /amr frame, 3x3 inertia about the link COM in /amr axes)."""
    Rp = q2m(*lk["pax"])
    I_link = Rp @ np.diag(lk["I"]) @ Rp.T
    I = lk["R"] @ I_link @ lk["R"].T
    return lk["mass"], lk["pos"] + lk["R"] @ lk["com"], I


def merge(names, body_pos):
    """combined mass properties of `names`, expressed in a body frame at body_pos with /amr axes (identity orient)."""
    M = 0.0
    S = np.zeros(3)
    parts = [inertia_world(LINKS[n]) for n in names]
    for m, c, _ in parts:
        M += m
        S += m * c
    C = S / M
    Itot = np.zeros((3, 3))
    for m, c, I in parts:
        d = c - C
        Itot += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    lam, V = np.linalg.eigh(Itot)
    if np.linalg.det(V) < 0:
        V[:, 0] *= -1
    return {"mass": M, "com": C - body_pos, "diag": lam, "pax": m2q(V), "Itensor": Itot}


# ------------------------------------------------------------------ CAD base_link mesh -> contact prisms
def load_tris(path):
    st = Usd.Stage.Open(path)
    out = []
    for p in st.Traverse():
        if not p.IsA(UsdGeom.Mesh):
            continue
        m = UsdGeom.Mesh(p)
        pts = np.array(m.GetPointsAttr().Get(), dtype=np.float64)
        cnt = np.array(m.GetFaceVertexCountsAttr().Get())
        idx = np.array(m.GetFaceVertexIndicesAttr().Get())
        assert np.all(cnt == 3), p.GetPath()
        out.append(pts[idx.reshape(-1, 3)])
    return np.concatenate(out)


def section_points(tris, z0, z1):
    """xy of the CAD solid clipped to z0..z1: vertices inside + triangle-edge crossings of both planes."""
    pts = tris.reshape(-1, 3)
    inside = pts[(pts[:, 2] >= z0) & (pts[:, 2] <= z1)][:, :2]
    extra = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        A, B = tris[:, a], tris[:, b]
        for zp in (z0, z1):
            s = (A[:, 2] - zp) * (B[:, 2] - zp) < 0
            t = (zp - A[s, 2]) / (B[s, 2] - A[s, 2])
            extra.append(A[s, :2] + t[:, None] * (B[s, :2] - A[s, :2]))
    return np.concatenate([inside] + extra)


def hull2d(P):
    P = np.unique(np.round(P, 6), axis=0)
    P = P[np.lexsort((P[:, 1], P[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(tuple(p))
    for p in P[::-1]:
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(tuple(p))
    return np.array(lo[:-1] + up[:-1])  # CCW


def simplify(poly, nmax):
    """Visvalingam: drop the vertex with the smallest triangle area until <= nmax (stays inside the hull)."""
    poly = [tuple(p) for p in poly]
    while len(poly) > nmax:
        n = len(poly)
        areas = [abs((poly[i][0] - poly[i - 1][0]) * (poly[(i + 1) % n][1] - poly[i - 1][1])
                     - (poly[(i + 1) % n][0] - poly[i - 1][0]) * (poly[i][1] - poly[i - 1][1])) / 2 for i in range(n)]
        poly.pop(int(np.argmin(areas)))
    return np.array(poly)


def prism(stage, path, poly, z0, z1):
    n = len(poly)
    pts = [Gf.Vec3f(float(x), float(y), z0) for x, y in poly] + [Gf.Vec3f(float(x), float(y), z1) for x, y in poly]
    counts, idx = [], []
    counts.append(n)
    idx += list(range(n - 1, -1, -1))  # bottom (normal -z)
    counts.append(n)
    idx += list(range(n, 2 * n))  # top
    for i in range(n):
        j = (i + 1) % n
        counts.append(4)
        idx += [i, j, n + j, n + i]
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray(pts))
    m.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
    m.CreateSubdivisionSchemeAttr("none")
    guide(m.GetPrim())
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
    PhysxSchema.PhysxConvexHullCollisionAPI.Apply(m.GetPrim()).CreateHullVertexLimitAttr(64)
    return m


def guide(prim):
    UsdGeom.Imageable(prim).CreatePurposeAttr("guide")
    UsdGeom.Imageable(prim).CreateVisibilityAttr("invisible")


BASE_TRIS = load_tris(os.path.join(WS, "assets/amr_cad/usd/meshes/base_link_gz.usdc"))
HULLS = {}
for name, z0, z1 in (("hull_lower", 0.035, 0.10), ("hull_upper", 0.30, 0.642)):
    full = hull2d(section_points(BASE_TRIS, z0, z1))
    HULLS[name] = (simplify(full, args.hull_vertex_limit), z0, z1, len(full))

# upper boxes of the CAD asset (everything except chassis_lower, which encloses both lidars)
BOXES = []
for c in SRC.GetPrimAtPath("/amr/base_link/collisions").GetChildren():
    if c.GetName() == "chassis_lower":
        continue
    BOXES.append((c.GetName(), c.GetAttribute("xformOp:translate").Get(), c.GetAttribute("xformOp:scale").Get(),
                  c.GetAttribute("xformOp:orient").Get()))

WHEEL_R = 0.0675
CASTER_R = 0.0375
CASTERS = {"fl": (0.187, 0.187), "fr": (0.187, -0.187), "bl": (-0.187, 0.187), "br": (-0.187, -0.187)}
ARM = [n for n in LINKS if n.startswith("tm_link") or n.startswith("gripper")]


def set_mass(prim, mp):
    m = UsdPhysics.MassAPI.Apply(prim)
    m.CreateMassAttr(float(mp["mass"]))
    m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in mp["com"]]))
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in mp["diag"]]))
    w, x, y, z = mp["pax"]
    m.CreatePrincipalAxesAttr(Gf.Quatf(float(w), float(x), float(y), float(z)))


def body(stage, path, pos):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
    x.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    return x.GetPrim()


def sphere(stage, path, pos, r):
    s = UsdGeom.Sphere.Define(stage, path)
    s.CreateRadiusAttr(r)
    UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(*pos))
    guide(s.GetPrim())
    UsdPhysics.CollisionAPI.Apply(s.GetPrim())
    return s


def revolute(stage, path, b0, b1, pos0, lim=None, damping=None, max_force=None, max_vel=None):
    j = UsdPhysics.RevoluteJoint.Define(stage, path)
    j.CreateAxisAttr("Y")
    j.CreateBody0Rel().SetTargets([b0])
    j.CreateBody1Rel().SetTargets([b1])
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos0]))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    if lim is not None:
        j.CreateLowerLimitAttr(-lim)
        j.CreateUpperLimitAttr(lim)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(damping)
    d.CreateTargetVelocityAttr(0.0)
    if max_force is not None:
        d.CreateMaxForceAttr(max_force)
    pj = PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    pj.CreateJointFrictionAttr(0.0)
    if max_vel is not None:
        pj.CreateMaxJointVelocityAttr(max_vel)
    return j


def add_visuals(stage, root, bodies_links):
    """variantSet 'visual' on /amr: gz | hires | none. Each CAD link mesh payload goes under the body that carries it,
    at the link pose relative to that body (bodies have identity orientation, so pose = link pose - body origin)."""
    vs = stage.GetPrimAtPath(root).GetVariantSets().AddVariantSet("visual")
    for lod in ("gz", "hires", "none"):
        vs.AddVariant(lod)
        vs.SetVariantSelection(lod)
        if lod == "none":
            continue
        with vs.GetVariantEditContext():
            for bpath, (bpos, links) in bodies_links.items():
                UsdGeom.Xform.Define(stage, f"{bpath}/visuals")
                for ln in links:
                    lk = LINKS[ln]
                    v = UsdGeom.Xform.Define(stage, f"{bpath}/visuals/{ln}")
                    v.AddTranslateOp().Set(Gf.Vec3d(*[float(a) for a in (lk["pos"] - bpos)]))
                    v.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*lk["orient"]))
                    v.GetPrim().GetPayloads().AddPayload(f"{MESH_DIR_REL}/{ln}_{lod}.usdc")
                    v.GetPrim().SetInstanceable(True)  # robots share one prototype per link mesh (4+ robots hang without)
    vs.SetVariantSelection("gz")


def build(variant):
    path = os.path.join(OUT, f"amr_cad_fleet_{variant}.usda")
    if os.path.exists(path):
        os.remove(path)
    st = Usd.Stage.CreateNew(path)
    st.SetMetadata("metersPerUnit", 1.0)
    st.SetMetadata("kilogramsPerUnit", 1.0)
    st.SetMetadata("upAxis", "Z")
    st.SetMetadata("comment", f"GENERATED by isaac/tools/build_cad_fleet_robot.py ({variant} rockers) from "
                   "assets/amr_cad/usd/amr_cad.usda (prev_sim CAD asset). Do not edit by hand.")
    root = UsdGeom.Xform.Define(st, "/amr")
    st.SetDefaultPrim(root.GetPrim())
    passive = variant == "passive"
    bogie_links = {"left": ["left_bogie_link", "fl_caster_link"], "right": ["right_bogie_link", "fr_caster_link"]}
    base_names = [n for n in LINKS if not n.endswith("wheel_link")]
    if passive:
        base_names = [n for n in base_names if n not in sum(bogie_links.values(), [])]
    base = body(st, "/amr/base_link", (0, 0, 0))
    UsdPhysics.ArticulationRootAPI.Apply(base)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(base)
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32)
    pa.CreateSolverVelocityIterationCountAttr(args.passive_vel_iters if variant == "passive" else args.vel_iters)
    pa.CreateSleepThresholdAttr(0.0)
    pa.CreateStabilizationThresholdAttr(0.0)
    mp_base = merge(base_names, np.zeros(3))
    set_mass(base, mp_base)
    UsdGeom.Scope.Define(st, "/amr/base_link/collisions")
    for name, (poly, z0, z1, _) in HULLS.items():
        prism(st, f"/amr/base_link/collisions/{name}", poly, z0, z1)
    for name, t, s, o in BOXES:
        c = UsdGeom.Cube.Define(st, f"/amr/base_link/collisions/{name}")
        c.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(c)
        xf.AddTranslateOp().Set(Gf.Vec3d(t))
        xf.AddOrientOp().Set(Gf.Quatf(o))
        xf.AddScaleOp().Set(Gf.Vec3f(s))
        guide(c.GetPrim())
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    report_bodies = {"base_link": {"links": base_names, "mass": mp_base["mass"], "com": mp_base["com"].round(5).tolist(),
                                   "diag_inertia": mp_base["diag"].round(5).tolist()}}
    bodies_links = {"/amr/base_link": (np.zeros(3), base_names)}
    # casters: on the base (fixed: all four; passive: rear two)
    for cn, (cx, cy) in CASTERS.items():
        if passive and cn in ("fl", "fr"):
            continue
        sphere(st, f"/amr/base_link/collisions/caster_{cn}", (cx, cy, CASTER_R), CASTER_R)
    # scan band: exact CAD triangles, lidar-only (run_fleet puts it in a no-contact collision group)
    sb = UsdGeom.Mesh.Define(st, "/amr/base_link/scanband")
    sb.GetPrim().GetReferences().AddReference("./scanband_gz.usda")
    guide(sb.GetPrim())
    UsdPhysics.CollisionAPI.Apply(sb.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(sb.GetPrim()).CreateApproximationAttr("sdf")
    PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(sb.GetPrim()).CreateSdfResolutionAttr(args.sdf_resolution)
    imu = UsdGeom.Xform.Define(st, "/amr/base_link/imu_link")
    UsdGeom.Scope.Define(st, "/amr/joints")
    wheel_parent = {"left": "/amr/base_link", "right": "/amr/base_link"}
    if passive:
        for side, names in bogie_links.items():
            j = JOINTS[f"{side}_bogie_joint"]
            piv = np.array(j.GetAttribute("physics:localPos0").Get(), dtype=np.float64)
            bp = body(st, f"/amr/{side}_bogie_link", piv)
            mp = merge(names, piv)
            set_mass(bp, mp)
            UsdGeom.Scope.Define(st, f"/amr/{side}_bogie_link/collisions")
            cn = "fl" if side == "left" else "fr"
            cx, cy = CASTERS[cn]
            sphere(st, f"/amr/{side}_bogie_link/collisions/caster_{cn}", (cx - piv[0], cy - piv[1], CASTER_R - piv[2]), CASTER_R)
            lim = float(j.GetAttribute("physics:upperLimit").Get())
            dmp = float(j.GetAttribute("drive:angular:physics:damping").Get())
            revolute(st, f"/amr/joints/{side}_bogie_joint", "/amr/base_link", f"/amr/{side}_bogie_link", piv, lim=lim, damping=dmp)
            wheel_parent[side] = (f"/amr/{side}_bogie_link", piv)
            report_bodies[f"{side}_bogie_link"] = {"links": names, "mass": mp["mass"], "com": mp["com"].round(5).tolist(),
                                                   "pivot": piv.tolist(), "limit_deg": lim, "damping_deg_units": dmp}
            bodies_links[f"/amr/{side}_bogie_link"] = (piv, names)
    for side in ("left", "right"):
        wl = LINKS[f"{side}_wheel_link"]
        wp_ = body(st, f"/amr/{side}_wheel_link", wl["pos"])
        set_mass(wp_, merge([f"{side}_wheel_link"], wl["pos"]))
        UsdGeom.Scope.Define(st, f"/amr/{side}_wheel_link/collisions")
        sphere(st, f"/amr/{side}_wheel_link/collisions/wheel", (0, 0, 0), WHEEL_R)
        cj = JOINTS[f"{side}_wheel_joint"]
        dmp = float(cj.GetAttribute("drive:angular:physics:damping").Get())
        mf = float(cj.GetAttribute("drive:angular:physics:maxForce").Get())
        mv = float(cj.GetAttribute("physxJoint:maxJointVelocity").Get())
        if passive:
            parent, piv = wheel_parent[side]
            pos0 = wl["pos"] - piv
        else:
            parent, pos0 = "/amr/base_link", wl["pos"]
        revolute(st, f"/amr/joints/{side}_wheel_joint", parent, f"/amr/{side}_wheel_link", pos0, damping=dmp, max_force=mf, max_vel=mv)
        bodies_links[f"/amr/{side}_wheel_link"] = (wl["pos"], [f"{side}_wheel_link"])
        report_bodies[f"{side}_wheel_link"] = {"mass": wl["mass"], "pos": wl["pos"].round(6).tolist(), "joint_parent": parent,
                                               "drive_damping_deg_units": dmp, "max_force": mf, "max_joint_velocity_deg_s": mv}
    add_visuals(st, "/amr", bodies_links)
    st.GetRootLayer().Save()
    return path, report_bodies


rep = {"source": os.path.relpath(args.src, WS), "source_sha256": hashlib.sha256(open(args.src, "rb").read()).hexdigest(),
       "generator_sha256": hashlib.sha256(open(__file__, "rb").read()).hexdigest(),
       "cad_total_mass_kg": round(TOTAL, 4), "links": sorted(LINKS), "wheel_r": WHEEL_R, "caster_r": CASTER_R,
       "casters_xy": CASTERS, "wheel_sep": 2 * abs(LINKS["left_wheel_link"]["pos"][1]),
       "contact_prisms": {k: {"z": [z0, z1], "hull_vertices": nfull, "prism_vertices": len(p),
                              "xy_min": p.min(0).round(4).tolist(), "xy_max": p.max(0).round(4).tolist()}
                          for k, (p, z0, z1, nfull) in HULLS.items()},
       "upper_boxes": [b[0] for b in BOXES], "dropped": "chassis_lower (0.63 box encloses both lidars); arm/gripper "
       "convex hulls (z > 0.98, above every fleet contact)", "variants": {}}
for v in ("fixed", "passive"):
    p, b = build(v)
    tot = sum(x["mass"] for x in b.values())
    rep["variants"][v] = {"file": os.path.relpath(p, WS), "sha256": hashlib.sha256(open(p, "rb").read()).hexdigest(),
                          "bodies": b, "mass_sum_kg": round(tot, 4)}
    print(f"[build] {v}: {p}  bodies {list(b)}  mass {tot:.4f} kg (CAD {TOTAL:.4f})", flush=True)
    assert abs(tot - TOTAL) < 0.01
json.dump(rep, open(os.path.join(OUT, "build_report.json"), "w"), indent=1, default=float)
print(json.dumps(rep["contact_prisms"]), flush=True)
print("[build] base COM", rep["variants"]["fixed"]["bodies"]["base_link"]["com"], flush=True)
