"""Extract the lidar scan band of the CAD body (exact CAD triangles, no geometry edits) for the PhysX lidar.

Input : assets/amr_cad/usd/meshes/base_link_gz.usdc (the CAD 'gz' LOD of base_link, base_link frame = floor centre,
        +x forward; the same mesh the CAD visual shows). Lower links (bogies, wheels, casters) end below z 0.142 and
        are not part of the band (see report).
Steps :
  1. band  = every base_link triangle whose z-extent overlaps [z0, z1] (default 0.10-0.30). Triangles are kept whole
             (not clipped): vertex coordinates are copied bit-exact from the CAD LOD.
  2. skin  = the band triangles that are the FIRST hit of at least one exterior ray (cylinder r 1.0 around the robot,
             azimuth step 0.05 deg, yaw offsets -75..75 deg step 15, elevation 0/+-1/+-3/+-6 deg, z step 1 mm). Hidden interior triangles
             are dropped; what any outside ray hits first is unchanged (checked in step 3).
  3. checks (warp BVH ray casts):
     * silhouette: first-hit distance band vs skin on rays offset from the extraction samples (z 0.1655 ... 0.2145,
       azimuth step 0.05 deg shifted by 0.0125 deg, yaw offsets 0/+-20/+-45 deg, elevation 0/+-2 deg) -> max diff;
     * reference radii at z 0.19 (core 0.210, plain corners ~0.295, lidar-corner housings ~0.346);
     * hires LOD (base_link_hires.usdc) vs gz skin, radial rays at the same heights -> CAD LOD difference;
     * self hits: rays of the robot's OWN two lidars (scan A 541 +-2.31, scan B 1551 +-2.30 / 1571 +-2.33,
       elevation 0/+-0.5/+-1 deg, z 0.19 +-0/2/5 mm), started at min range 0.10 (probe P1: the PhysX lidar ignores
       geometry closer than min range and hits triangles from both sides) -> number of hits (must be 0).
Output: isaac/assets/robot_cad/scanband_gz.usda (Mesh /scanband = ALL band triangles, the default lidar target),
        scanband_gz_skin.usda (skin only; in-plane silhouette identical, oblique rays may differ, see report),
        *_tris.npy (same triangles for CPU checkers), scanband_report.json
Run   : source tools/pxr_env.sh; $PXR_PY tools/extract_scanband.py   (inside isaac-sim-620; plain python, no Kit)
"""
import argparse
import hashlib
import json
import math
import os
import time

import numpy as np
import warp as wp
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.normpath(os.path.join(HERE, "..", ".."))
ap = argparse.ArgumentParser()
ap.add_argument("--src", default=os.path.join(WS, "assets/amr_cad/usd/meshes/base_link_gz.usdc"))
ap.add_argument("--hires", default=os.path.join(WS, "assets/amr_cad/usd/meshes/base_link_hires.usdc"))
ap.add_argument("--z0", type=float, default=0.10)
ap.add_argument("--z1", type=float, default=0.30)
ap.add_argument("--out-dir", default=os.path.join(WS, "isaac/assets/robot_cad"))
ap.add_argument("--device", default=None)
args = ap.parse_args()

wp.init()
DEV = args.device or ("cuda:0" if wp.is_cuda_available() else "cpu")
LIDARS = {"front": ((0.218, -0.218, 0.190), -0.25 * math.pi), "back": ((-0.218, 0.218, 0.190), 0.75 * math.pi)}
SCANS = {"a": {"front": (541, 2.31), "back": (541, 2.31)}, "b": {"front": (1551, 2.30), "back": (1571, 2.33)}}


def load_tris(path):
    st = Usd.Stage.Open(path)
    xc = UsdGeom.XformCache()
    out = []
    for p in st.Traverse():
        if not p.IsA(UsdGeom.Mesh):
            continue
        m = UsdGeom.Mesh(p)
        pts = np.array(m.GetPointsAttr().Get(), dtype=np.float64)
        M = np.array(xc.GetLocalToWorldTransform(p), dtype=np.float64)  # row-vector convention
        pts = pts @ M[:3, :3] + M[3, :3]
        cnt = np.array(m.GetFaceVertexCountsAttr().Get())
        idx = np.array(m.GetFaceVertexIndicesAttr().Get())
        orient = m.GetOrientationAttr().Get()
        off = 0
        tri_idx = []
        if np.all(cnt == 3):
            tri_idx = idx.reshape(-1, 3)
        else:
            for c in cnt:
                f = idx[off:off + c]
                for k in range(1, c - 1):
                    tri_idx.append((f[0], f[k], f[k + 1]))
                off += c
            tri_idx = np.array(tri_idx)
        if orient == UsdGeom.Tokens.leftHanded:
            tri_idx = tri_idx[:, [0, 2, 1]]
        out.append(pts[tri_idx])
    return np.concatenate(out, axis=0)  # (T,3,3) float64 (values of float32 points)


@wp.kernel
def k_cast(mesh: wp.uint64, org: wp.array(dtype=wp.vec3), dirs: wp.array(dtype=wp.vec3), max_t: float,
           face: wp.array(dtype=wp.int32), dist: wp.array(dtype=wp.float32), sgn: wp.array(dtype=wp.float32)):
    i = wp.tid()
    q = wp.mesh_query_ray(mesh, org[i], dirs[i], max_t)
    if q.result:
        face[i] = q.face
        dist[i] = q.t
        sgn[i] = q.sign
    else:
        face[i] = -1
        dist[i] = 1.0e9
        sgn[i] = 0.0


class Caster:
    def __init__(self, tris):
        v = tris.reshape(-1, 3).astype(np.float32)
        self.mesh = wp.Mesh(points=wp.array(v, dtype=wp.vec3, device=DEV),
                            indices=wp.array(np.arange(len(v), dtype=np.int32), dtype=wp.int32, device=DEV))

    def cast(self, org, dirs, max_t=10.0, chunk=4_000_000):
        n = len(org)
        F, D, S = np.empty(n, np.int32), np.empty(n, np.float32), np.empty(n, np.float32)
        for s in range(0, n, chunk):
            e = min(n, s + chunk)
            o = wp.array(org[s:e].astype(np.float32), dtype=wp.vec3, device=DEV)
            d = wp.array(dirs[s:e].astype(np.float32), dtype=wp.vec3, device=DEV)
            f = wp.empty(e - s, dtype=wp.int32, device=DEV)
            dd = wp.empty(e - s, dtype=wp.float32, device=DEV)
            sg = wp.empty(e - s, dtype=wp.float32, device=DEV)
            wp.launch(k_cast, dim=e - s, inputs=[self.mesh.id, o, d, max_t, f, dd, sg], device=DEV)
            F[s:e], D[s:e], S[s:e] = f.numpy(), dd.numpy(), sg.numpy()
        return F, D, S


def exterior_rays(az_deg, yaw_off_deg, elev_deg, zs, R=1.0):
    A, Y, E, Z = np.meshgrid(np.radians(az_deg), np.radians(yaw_off_deg), np.radians(elev_deg), zs, indexing="ij")
    A, Y, E, Z = A.ravel(), Y.ravel(), E.ravel(), Z.ravel()
    org = np.stack([R * np.cos(A), R * np.sin(A), Z], 1)
    h = A + math.pi + Y  # towards the centre, rotated by the yaw offset
    dirs = np.stack([np.cos(E) * np.cos(h), np.cos(E) * np.sin(h), np.sin(E)], 1)
    return org, dirs


t0 = time.time()
src_tris = load_tris(args.src)
zmin, zmax = src_tris[:, :, 2].min(1), src_tris[:, :, 2].max(1)
band_mask = (zmax >= args.z0) & (zmin <= args.z1)
band = src_tris[band_mask]
print(f"[band] {args.src}: {len(src_tris)} triangles, band z {args.z0}-{args.z1}: {len(band)}", flush=True)
cb = Caster(band)

# ---- 2. skin = first-hit triangles of exterior rays
used = np.zeros(len(band), bool)
zs = np.arange(args.z0, args.z1 + 1e-9, 0.001)
nrays = 0
for el in ([-6, -3, -1], [0], [1, 3, 6]):
    org, dirs = exterior_rays(np.arange(0, 360, 0.05), list(range(-75, 76, 15)), el, zs)
    F, D, S = cb.cast(org, dirs)
    used[F[F >= 0]] = True
    nrays += len(org)
skin = band[used]
print(f"[skin] {used.sum()} of {len(band)} band triangles are first hits of {nrays} exterior rays", flush=True)
cs = Caster(skin)

report = {"source": os.path.relpath(args.src, WS), "source_sha256": hashlib.sha256(open(args.src, "rb").read()).hexdigest(),
          "z_band": [args.z0, args.z1], "triangles_source": int(len(src_tris)), "triangles_band": int(len(band)),
          "triangles_skin": int(len(skin)),
          "skin_bbox": {"min": skin.reshape(-1, 3).min(0).round(4).tolist(), "max": skin.reshape(-1, 3).max(0).round(4).tolist()}}

# ---- 3a. silhouette check on offset samples
sil = {}
for z in (0.1655, 0.1805, 0.1885, 0.1895, 0.1905, 0.1915, 0.2005, 0.2145, 0.2505):
    org, dirs = exterior_rays(np.arange(0.0125, 360, 0.05), [-45, -20, 0, 20, 45], [-2, 0, 2], [z])
    _, Db, _ = cb.cast(org, dirs)
    _, Ds, _ = cs.cast(org, dirs)
    hit = Db < 1e8
    d = np.abs(Db - Ds)[hit]
    sil[f"{z:.4f}"] = {"rays": int(len(org)), "hits": int(hit.sum()), "max_diff_m": float(d.max()) if d.size else 0.0,
                       "n_diff_gt_1mm": int((d > 1e-3).sum()), "p_diff_gt_1mm": float((d > 1e-3).mean()) if d.size else 0.0, "hit_mismatch": int((hit != (Ds < 1e8)).sum())}
report["silhouette_band_vs_skin"] = sil
print("[check] silhouette band vs skin:", json.dumps(sil), flush=True)

# ---- 3b. reference radii at z 0.19 (radial rays from outside)
ref = {}
for z in (0.165, 0.190, 0.215, 0.160, 0.220):
    az = np.arange(0, 360, 1.0)
    org, dirs = exterior_rays(az, [0], [0], [z])
    _, Ds, _ = cs.cast(org, dirs)
    r = 1.0 - Ds
    ref[f"{z:.3f}"] = {f"{a:.0f}": round(float(r[i]), 4) for i, a in enumerate(az) if a % 45 == 0}
    ref[f"{z:.3f}"]["max_r"] = round(float(r.max()), 4)
    ref[f"{z:.3f}"]["min_r"] = round(float(r.min()), 4)
report["radius_at_azimuth_deg"] = ref
print("[check] radius (z 0.19):", ref["0.190"], flush=True)

# ---- 3c. hires LOD vs gz skin
if args.hires and os.path.exists(args.hires):
    hi = load_tris(args.hires)
    hz0, hz1 = hi[:, :, 2].min(1), hi[:, :, 2].max(1)
    hb = hi[(hz1 >= args.z0) & (hz0 <= args.z1)]
    ch = Caster(hb)
    hr = {}
    for z in (0.165, 0.175, 0.190, 0.205, 0.215, 0.25):
        org, dirs = exterior_rays(np.arange(0.025, 360, 0.05), [0, -30, 30], [0], [z])
        _, Dh, _ = ch.cast(org, dirs)
        _, Ds, _ = cs.cast(org, dirs)
        both = (Dh < 1e8) & (Ds < 1e8)
        d = np.abs(Dh - Ds)[both]
        hr[f"{z:.3f}"] = {"rays": int(len(org)), "p50_mm": round(float(np.median(d)) * 1e3, 3),
                          "p95_mm": round(float(np.percentile(d, 95)) * 1e3, 3), "p99_mm": round(float(np.percentile(d, 99)) * 1e3, 3),
                          "max_mm": round(float(d.max()) * 1e3, 2), "hit_mismatch": int(((Dh < 1e8) != (Ds < 1e8)).sum())}
    report["hires_vs_gz_skin"] = {"hires_triangles_band": int(len(hb)), "by_z": hr}
    print("[check] hires vs gz skin:", json.dumps(hr), flush=True)

# ---- 3d. own-lidar self hits beyond min range
sh = {}
for scan, cfg in SCANS.items():
    for name, (pos, yaw) in LIDARS.items():
        n, half = cfg[name]
        th = np.linspace(-half, half, n)
        res = {}
        for mesh_name, c in (("band", cb), ("skin", cs)):
            tot = 0
            dmin = 1e9
            nr = 0
            for dz in (0.0, 0.002, -0.002, 0.005, -0.005):
                for el in (0.0, 0.5, -0.5, 1.0, -1.0):
                    e = math.radians(el)
                    h = yaw + th
                    dirs = np.stack([math.cos(e) * np.cos(h), math.cos(e) * np.sin(h), np.full_like(h, math.sin(e))], 1)
                    o = np.array([pos[0], pos[1], pos[2] + dz]) + 0.10 * dirs
                    F, D, S = c.cast(o, dirs, max_t=20.0)
                    hit = F >= 0
                    tot += int(hit.sum())
                    nr += len(o)
                    if hit.any():
                        dmin = min(dmin, float(D[hit].min()) + 0.10)
            res[mesh_name] = {"rays": nr, "hits_beyond_min_range": tot, "closest_hit_m": None if dmin > 1e8 else round(dmin, 4)}
        # rays from the lidar origin (no min range) -> what the window ring / pocket looks like
        h = yaw + th
        dirs = np.stack([np.cos(h), np.sin(h), np.zeros_like(h)], 1)
        F, D, S = cb.cast(np.tile(np.array(pos), (len(h), 1)), dirs, max_t=20.0)
        hit = F >= 0
        res["from_origin_in_plane"] = {"hits": int(hit.sum()), "dist_min": round(float(D[hit].min()), 4) if hit.any() else None,
                                       "dist_max": round(float(D[hit].max()), 4) if hit.any() else None,
                                       "n_beyond_0.10": int((D[hit] >= 0.10).sum())}
        sh[f"{scan}_{name}"] = res
report["own_lidar_self_hits"] = sh
print("[check] self hits:", json.dumps(sh), flush=True)

# ---- write USD: scanband_gz.usda = full band (default, every CAD triangle of the band), scanband_gz_skin.usda = skin
os.makedirs(args.out_dir, exist_ok=True)


def write_mesh(tris, name, what):
    v = tris.reshape(-1, 3)
    uniq, inv = np.unique(v.astype(np.float32), axis=0, return_inverse=True)
    out = os.path.join(args.out_dir, name + ".usda")
    if os.path.exists(out):
        os.remove(out)
    st = Usd.Stage.CreateNew(out)
    st.SetMetadata("metersPerUnit", 1.0)
    st.SetMetadata("upAxis", "Z")
    st.SetMetadata("comment", "GENERATED by isaac/tools/extract_scanband.py: base_link CAD gz-LOD triangles overlapping "
                   f"z {args.z0}-{args.z1} ({what}); exact CAD vertex values, base_link frame")
    m = UsdGeom.Mesh.Define(st, "/scanband")
    st.SetDefaultPrim(m.GetPrim())
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(uniq.astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(tris)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(inv.reshape(-1).astype(np.int32)))
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    m.CreatePurposeAttr("guide")
    st.GetRootLayer().Save()
    np.save(os.path.join(args.out_dir, name + "_tris.npy"), tris.astype(np.float32))  # raw triangles for CPU checkers
    return {"file": os.path.relpath(out, WS), "sha256": hashlib.sha256(open(out, "rb").read()).hexdigest(),
            "triangles": int(len(tris)), "vertices": int(len(uniq))}


report["outputs"] = {"band": write_mesh(band, "scanband_gz", "all band triangles"),
                     "skin": write_mesh(skin, "scanband_gz_skin", "only first hits of exterior rays")}
report["seconds"] = round(time.time() - t0, 1)
report["device"] = DEV
json.dump(report, open(os.path.join(args.out_dir, "scanband_report.json"), "w"), indent=1)
print(f"[done] {json.dumps(report['outputs'])} {report['seconds']} s", flush=True)
