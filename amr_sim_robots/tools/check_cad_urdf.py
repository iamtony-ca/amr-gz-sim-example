#!/usr/bin/env python3
"""[S7] 펼친 gz A URDF (cad.urdf.xacro) 정적 검사. B (simple.urdf.xacro) 와 base_link visual·collision 밖이 글자 그대로 같은지,
CAD 메시가 캐시 (git 밖) 에서만 오는지, visibility flag·mask 가 없는지, 스캔면 구간 (z 0.10–0.30) 에 접촉체가 없는지 본다.

  python3 -I check_cad_urdf.py --cad A.urdf --simple B.urdf --cache <캐시 폴더> [--collision hull|box] [--scanband skin|band]
                              [--section --spec spec/simple.yaml] [--json OUT]
  (두 URDF 는 같은 gz_prefix·lidar_noise·lidar_res·spec_file 로 펼친다.)  줄마다 PASS/FAIL, rc 0 = FAIL 0.
  --section: 캐시 메시 skin·band 의 스캔면 (z 0.190) 단면을 robot_b_geom 으로 비교 (skin = band = Isaac A 가 보는 CAD 단면),
             자기 라이다에서 자기 몸이 보이는 조준선 각 > FOV 반각 (gz 자기 hit 0 의 기하 조건), B 단면과 차이 (참고).
"""
import argparse
import hashlib
import json
import os
import sys
import xml.etree.ElementTree as ET

import yaml

SCAN_FREE_Z = (0.10, 0.30)
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--cad", required=True)
ap.add_argument("--simple", required=True)
ap.add_argument("--cache", required=True)
ap.add_argument("--collision", default="hull", choices=("hull", "box"))
ap.add_argument("--scanband", default="skin", choices=("skin", "band"))
ap.add_argument("--section", action="store_true")
ap.add_argument("--spec", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "spec", "simple.yaml"))
ap.add_argument("--json")
a = ap.parse_args()
RES = []


def ok(cond, name, msg=""):
    RES.append({"r": "PASS" if cond else "FAIL", "name": name, "msg": msg})
    print(f"{'PASS' if cond else 'FAIL'} {name}{(' — ' + msg) if msg else ''}")


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest()


def in_git(p):
    p = os.path.realpath(p)
    while p != os.path.dirname(p):
        if os.path.exists(os.path.join(p, ".git")):
            return p
        p = os.path.dirname(p)
    return None


A, B = ET.parse(a.cad).getroot(), ET.parse(a.simple).getroot()
man = yaml.safe_load(open(os.path.join(a.cache, "cad_gz.yaml")))


def base(root):
    return [l for l in root.findall("link") if l.get("name") == "base_link"][0]


def strip_body(root):
    r = ET.fromstring(ET.tostring(root))
    bl = base(r)
    for e in list(bl):
        if e.tag in ("visual", "collision"):
            bl.remove(e)
    return ET.canonicalize(ET.tostring(r, encoding="unicode"), strip_text=True)


ca, cb = strip_body(A), strip_body(B)
ok(ca == cb, "base_link visual·collision 밖 = B (센서·플러그인·바퀴·캐스터·질량·관성·링크·관절·gazebo 블록)",
   f"{len(ca)} 대 {len(cb)} 글자")
ok(ET.canonicalize(ET.tostring(base(A).find("inertial"), encoding="unicode"), strip_text=True)
   == ET.canonicalize(ET.tostring(base(B).find("inertial"), encoding="unicode"), strip_text=True),
   "base_link inertial = B (= A 측정 spec)")

# 메시
meshes = [m.get("filename") for m in A.iter("mesh")]
ok(all(m.startswith("file://") for m in meshes), "메시는 file:// 만 (package://·model:// 없음)", f"{len(meshes)} 개")
cache_real = os.path.realpath(a.cache)
ok(all(os.path.realpath(m[7:]).startswith(cache_real + os.sep) for m in meshes), "메시는 모두 캐시 폴더 안")
ok(in_git(a.cache) is None, "캐시는 git 작업 트리 밖", a.cache)
ok(not any(m.get("filename") for l in A.findall("link") if l.get("name") != "base_link" for m in l.iter("mesh")),
   "base_link 밖 링크에 메시 없음")
vtags = sorted({e.tag for e in A.iter() if "visibility" in str(e.tag).lower()})
ok(not vtags, "visibility flag·mask 요소 없음 (계획서 4.7절 1번)", " ".join(vtags))

bl = base(A)
vis = bl.findall("visual")
want = man["meshes"][f"scanband_{a.scanband}"]
ok(len(vis) == 1 and vis[0].find("geometry/mesh") is not None and vis[0].find("geometry/mesh").get("filename").endswith("/" + want["file"]),
   f"visual = scanband_{a.scanband} 메시 하나", f"{want['triangles']} 삼각형 ({want['sides']} 면)")
for nm, m in man["meshes"].items():
    p = os.path.join(a.cache, m["file"])
    ok(os.path.isfile(p) and sha(p) == m["sha256"], f"캐시 메시 sha = manifest: {nm}")

col = bl.findall("collision")
z_bad = []


def zrange(c):
    g = c.find("geometry")
    o = [float(v) for v in (c.find("origin").get("xyz") if c.find("origin") is not None else "0 0 0").split()]
    if g.find("box") is not None:
        s = [float(v) for v in g.find("box").get("size").split()]
        return o[2] - s[2] / 2, o[2] + s[2] / 2
    if g.find("mesh") is not None:
        f = g.find("mesh").get("filename")
        nm = [k for k, m in man["meshes"].items() if f.endswith("/" + m["file"])][0]
        bb = man["meshes"][nm]["bbox"]
        return o[2] + bb["min"][2], o[2] + bb["max"][2]
    return None


for c in col:
    zr = zrange(c)
    if zr is None or (zr[1] > SCAN_FREE_Z[0] + 1e-9 and zr[0] < SCAN_FREE_Z[1] - 1e-9):
        z_bad.append(f"{c.get('name')} {zr}")
ok(not z_bad, f"스캔면 구간 z {SCAN_FREE_Z} 에 접촉체 없음", "; ".join(z_bad))
if a.collision == "hull":
    names = [str(c.get("name")) for c in col]
    exp = ["cad_hull_lower", "cad_hull_upper"] + [f"cad_{b['name']}" for b in man["upper_boxes"]]
    ok(names == exp, "collision = hull_lower·hull_upper + 윗 상자 (Isaac A 와 같은 구성)", " ".join(names))
    good = True
    for b, c in zip(man["upper_boxes"], col[2:]):
        xyz = [float(v) for v in c.find("origin").get("xyz").split()]
        sz = [float(v) for v in c.find("geometry/box").get("size").split()]
        good &= max(abs(p - q) for p, q in zip(xyz + sz, b["xyz"] + b["size"])) < 1e-9
    ok(good, "윗 상자 숫자 = cad_gz.yaml (fixed usda)")
else:
    cbo = base(B).findall("collision")
    ok([ET.canonicalize(ET.tostring(c, encoding="unicode"), strip_text=True) for c in col]
       == [ET.canonicalize(ET.tostring(c, encoding="unicode"), strip_text=True) for c in cbo], "collision = B 의 상자 둘 (box)")

SECTION = None
if a.section:
    import math
    import numpy as np
    HERE = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, HERE)
    sys.path.insert(0, os.path.join(HERE, "..", "gz"))
    sys.dont_write_bytecode = True   # python3 -I 는 PYTHONPYCACHEPREFIX 를 안 본다 — 소스 트리 (SW 스냅샷·worktree) 에 __pycache__ 를 남기지 않는다
    import cad_gz_assets as CG  # noqa: E402
    import robot_b_geom as G  # noqa: E402
    spec = yaml.safe_load(open(a.spec))
    th_deg = np.arange(0.0, 360.0, 0.25)
    th = np.radians(th_deg)
    z0 = spec["lidars"]["front"]["xyz"][2]
    segs = {k: G.section_from_tris(CG.read_stl(os.path.join(a.cache, man["meshes"][f"scanband_{k}"]["file"])), z0) for k in ("skin", "band")}
    prof = {k: G.radial_profile(v, th) for k, v in segs.items()}
    bsegs = G.shapes_segs(G.b_shapes(spec, z0))
    prof["b"] = G.radial_profile(bsegs, th)
    sb = G.profile_compare(prof["band"], prof["skin"], th_deg)
    SECTION = {"z": z0, "skin_vs_band": sb, "b_vs_band": G.profile_compare(prof["band"], prof["b"], th_deg)}
    d = np.abs(prof["band"] - prof["skin"])
    ok(bool(np.nanmax(d) < 1e-6) and int(np.isnan(prof["band"]).sum()) == int(np.isnan(prof["skin"]).sum()),
       f"단면 z {z0}: skin = band (Isaac A scanband)", f"최대 {np.nanmax(d) * 1e3:.4f} mm, 방위 {len(th)}")
    half = spec["lidars"]["half_fov"]
    rmin = spec["lidars"]["range"][0]
    for side in ("front", "back"):
        L = spec["lidars"][side]
        bore = L["rpy"][2]   # roll π 는 스캔면을 뒤집을 뿐 조준선 (라이다 x 축) 은 yaw 방향
        sv = G.self_visible_deg(segs[a.scanband], L["xyz"][:2], bore, rmin=rmin)
        SECTION[f"self_visible_{side}"] = sv
        ok(sv["min"] is not None and sv["min"] > math.degrees(half),
           f"자기 몸 가시각 {side} > FOV 반각 (gz 자기 hit 0 조건)", f"{sv['min']}° 대 {math.degrees(half):.2f}°, min range {rmin}")
    print(f"INFO A(band) 대 B 단면: {SECTION['b_vs_band'].get('cont')} (S6 2.1절과 같은 비교)")

nf = sum(r["r"] == "FAIL" for r in RES)
print(f"check_cad_urdf {len(RES) - nf}/{len(RES)} PASS")
if a.json:
    json.dump({"cad": a.cad, "simple": a.simple, "cache": a.cache, "collision": a.collision, "scanband": a.scanband,
               "key": man["key"], "checks": RES, "section": SECTION}, open(a.json, "w"), indent=1, ensure_ascii=False)
sys.exit(1 if nf else 0)
