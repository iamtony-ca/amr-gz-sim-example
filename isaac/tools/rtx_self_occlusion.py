#!/usr/bin/env python3
"""Self-occlusion check of the RTX lidars against the CAD fleet robot's own VISUAL meshes (what the RTX lidar sees).

Adapted from prev_sim isaac/tools/self_occlusion.py (sha256 09b737a4c40e7c3c5b306c0ee0c32d6431aa839f5c4987de04677d7e2423c5d8,
read-only source; copied functions slice_segments / ray_segments_2d / summarize, simplified). Changes:
  * robot = isaac/assets/robot_cad/amr_cad_fleet_<rockers>.usda with variant visual = gz | hires (instanceable payloads
    are traversed through instance proxies); collision prims (guide / invisible) are excluded like the renderer does
  * lidar mounts = run_fleet.py LIDARS (= field v5 / CAD): front (0.218, -0.218, 0.190) rpy (pi, 0, -pi/4),
    back (-0.218, 0.218, 0.190) rpy (pi, 0, 3pi/4)
  * beams = the azimuth arrays of the profiles in isaac/assets/sensors (scan a: nanoScan3_a541 for both lidars,
    scan b: nanoScan3_front / nanoScan3_back), near range = --near (run_fleet uses --lidar-min 0.10)
  * no camera part (ZED is not simulated here)
For each lidar and each sensor-plane offset dz the robot meshes are sliced by the sensor x-y plane and every beam is
intersected with the 2-D section: 'inside_near' = first hit closer than near (not reported by the sensor),
'self_hit' = first hit at/after near (would be a return of the own body). Both triangle sides count.
usage (inside isaac-sim-620):  source tools/pxr_env.sh; $PXR_PY tools/rtx_self_occlusion.py [--lod gz|hires|both] [--json out]
exit 0 = no self hit at/after the near range, 1 = self hits.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ISAAC = os.path.dirname(HERE)
LIDARS = {"front": ((0.218, -0.218, 0.190), (math.pi, 0.0, -0.25 * math.pi)),
          "back": ((-0.218, 0.218, 0.190), (math.pi, 0.0, 0.75 * math.pi))}
PROFILES = {"a": {"front": "nanoScan3_a541.usda", "back": "nanoScan3_a541.usda"},
            "b": {"front": "nanoScan3_front.usda", "back": "nanoScan3_back.usda"}}


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def load_robot_triangles(usd_path, lod):
    from pxr import Usd, UsdGeom, UsdPhysics
    st = Usd.Stage.Open(usd_path, Usd.Stage.LoadAll)
    root = st.GetDefaultPrim()
    root.GetVariantSets().GetVariantSet("visual").SetVariantSelection(lod)
    xc = UsdGeom.XformCache()
    tris, owner = [], []
    for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not p.IsA(UsdGeom.Mesh) or not p.IsActive():
            continue
        im = UsdGeom.Imageable(p)
        if p.HasAPI(UsdPhysics.CollisionAPI) or im.ComputePurpose() == UsdGeom.Tokens.guide:
            continue
        if im.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        T = np.array(xc.GetLocalToWorldTransform(p))  # row-vector convention, file frame = base_link frame
        m = UsdGeom.Mesh(p)
        V = np.asarray(m.GetPointsAttr().Get(), float)
        cnt = np.asarray(m.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(m.GetFaceVertexIndicesAttr().Get(), int)
        if len(V) == 0 or len(cnt) == 0:
            continue
        if np.all(cnt == 3):
            F = idx.reshape(-1, 3)
        else:
            F, o = [], 0
            for n in cnt:
                for k in range(1, n - 1):
                    F.append((idx[o], idx[o + k], idx[o + k + 1]))
                o += n
            F = np.asarray(F, int)
        Vw = np.c_[V, np.ones(len(V))] @ T
        tris.append(Vw[:, :3][F])
        parts = p.GetPath().pathString.split("/")
        owner.append(np.full(len(F), parts[4] if len(parts) > 4 else "?", dtype=object))  # /amr/<body>/visuals/<link>
    if not tris:
        raise RuntimeError(f"no visual meshes in {usd_path} (lod {lod})")
    return np.concatenate(tris), np.concatenate(owner)


def slice_segments(tris, o, R, dz):
    """(prev_sim) section of the triangles by the sensor plane z_s = dz: 2-D segments in sensor x-y."""
    L = (tris - o) @ R
    L[..., 2] -= dz
    z = L[..., 2]
    s = np.sign(z)
    keep = ~((s[:, 0] == s[:, 1]) & (s[:, 1] == s[:, 2]) & (s[:, 0] != 0))
    L, z, idx = L[keep], z[keep], np.nonzero(keep)[0]
    segs = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        za, zb = z[:, a], z[:, b]
        cross = (za * zb) < 0
        t = np.where(cross, za / np.where(cross, za - zb, 1.0), 0.0)
        P_ = L[:, a, :2] + t[:, None] * (L[:, b, :2] - L[:, a, :2])
        segs.append(np.where(cross[:, None], P_, np.nan))
        on = (za == 0)
        segs[-1] = np.where(on[:, None] & ~cross[:, None], L[:, a, :2], segs[-1])
    pts = np.stack(segs, 1)
    out_a, out_b, out_i = [], [], []
    for k in range(len(pts)):
        q = pts[k][np.isfinite(pts[k][:, 0])]
        if len(q) >= 2:
            out_a.append(q[0])
            out_b.append(q[1] if len(q) == 2 else q[np.argmax(np.linalg.norm(q - q[0], axis=1))])
            out_i.append(idx[k])
    if not out_a:
        return np.zeros((0, 2)), np.zeros((0, 2)), np.zeros(0, int)
    return np.asarray(out_a), np.asarray(out_b), np.asarray(out_i)


def ray_segments_2d(az, A, B, chunk=256, tmin=1e-9):
    """(prev_sim) first hit distance of rays (cos az, sin az) from the origin against segments A-B."""
    d = np.full(len(az), np.inf)
    hi = np.full(len(az), -1)
    if len(A) == 0:
        return d, hi
    E = B - A
    for s in range(0, len(az), chunk):
        D = np.stack([np.cos(az[s:s + chunk]), np.sin(az[s:s + chunk])], 1)
        den = D[:, None, 0] * E[None, :, 1] - D[:, None, 1] * E[None, :, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (A[None, :, 0] * E[None, :, 1] - A[None, :, 1] * E[None, :, 0]) / den
            u = (A[None, :, 0] * D[:, None, 1] - A[None, :, 1] * D[:, None, 0]) / den
        ok = (np.abs(den) > 1e-15) & (t > tmin) & (u >= 0) & (u <= 1)
        t = np.where(ok, t, np.inf)
        j = np.argmin(t, 1)
        d[s:s + chunk] = t[np.arange(len(j)), j]
        hi[s:s + chunk] = np.where(np.isfinite(d[s:s + chunk]), j, -1)
    return d, hi


def profile_azimuths(path):
    from pxr import Usd
    st = Usd.Stage.Open(path)
    p = st.GetDefaultPrim()
    az = np.radians(np.asarray(p.GetAttribute("omni:sensor:Core:emitterState:s001:azimuthDeg").Get(), float))
    el = np.asarray(p.GetAttribute("omni:sensor:Core:emitterState:s001:elevationDeg").Get(), float)
    return az, el


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-usd", default=os.path.join(ISAAC, "assets", "robot_cad", "amr_cad_fleet_fixed.usda"))
    ap.add_argument("--lod", default="both", choices=("gz", "hires", "both"))
    ap.add_argument("--scan", default="ab", help="a, b or ab")
    ap.add_argument("--near", type=float, default=0.10)
    ap.add_argument("--dz", default="0,0.002,-0.002,0.005,-0.005")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    dzs = [float(v) for v in a.dz.split(",")]
    out = {"robot_usd": os.path.relpath(a.robot_usd, ISAAC), "near_m": a.near, "lods": {}}
    bad = 0
    for lod in (("gz", "hires") if a.lod == "both" else (a.lod,)):
        tris, owner = load_robot_triangles(a.robot_usd, lod)
        print(f"[rtx_self_occlusion] {os.path.basename(a.robot_usd)} visual={lod}: {len(tris)} triangles")
        L = {"triangles": int(len(tris)), "checks": {}}
        for sc in a.scan:
            for name, (xyz, rpy) in LIDARS.items():
                prof = PROFILES[sc][name]
                az, el = profile_azimuths(os.path.join(ISAAC, "assets", "sensors", prof))
                o, R = np.asarray(xyz, float), rpy_matrix(*rpy)
                near_tris = np.linalg.norm(tris.mean(1) - o, axis=1) < 1.2
                T, Ow = tris[near_tris], owner[near_tris]
                for dz in dzs:
                    A, B, si = slice_segments(T, o, R, dz)
                    d0, h0 = ray_segments_2d(az, A, B)
                    d, hi = ray_segments_2d(az, A, B, tmin=a.near)
                    inside = np.isfinite(d0) & (d0 < a.near)
                    selfh = np.isfinite(d)
                    r = {"profile": prof, "rays": int(len(az)), "segments": int(len(A)), "inside_near": int(inside.sum()),
                         "inside_near_dist_m": [round(float(d0[inside].min()), 4), round(float(d0[inside].max()), 4)] if inside.any() else None,
                         "self_hit": int(selfh.sum()),
                         "self_hit_dist_m": [round(float(d[selfh].min()), 4), round(float(d[selfh].max()), 4)] if selfh.any() else None}
                    if selfh.any():
                        links = {}
                        for k in np.nonzero(selfh)[0]:
                            lk = Ow[si[hi[k]]]
                            links[lk] = links.get(lk, 0) + 1
                        r["self_hit_links"] = links
                    if inside.any():
                        links = {}
                        for k in np.nonzero(inside)[0]:
                            lk = Ow[si[h0[k]]]
                            links[lk] = links.get(lk, 0) + 1
                        r["inside_near_links"] = links
                    L["checks"][f"scan_{sc}/{name}/dz{dz:+.3f}"] = r
                    bad += r["self_hit"]
                    print(f"  scan {sc} {name:5s} dz {dz:+.3f}: rays {r['rays']}, inside near(<{a.near}) {r['inside_near']} "
                          f"{r['inside_near_dist_m']}, SELF HITS {r['self_hit']} {r.get('self_hit_links', '')}")
        out["lods"][lod] = L
    out["self_hits_total"] = int(bad)
    out["verdict"] = "PASS" if bad == 0 else "FAIL"
    print(f"[rtx_self_occlusion] {out['verdict']} (self hits at/after {a.near} m: {bad})")
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
