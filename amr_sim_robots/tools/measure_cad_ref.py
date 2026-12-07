#!/usr/bin/env python3
"""[S6 c1] A (CAD fleet 로봇) 에서 B (simple) spec 의 숫자를 잰다. CAD 파일은 읽기만 하고, 메시 내용은 저장하지 않는다.

  python3 -I measure_cad_ref.py [--out-root DIR] [--tag 이름]       (호스트·컨테이너 어디서나; numpy 필요)
  source isaac/tools/pxr_env.sh; $PXR_PY measure_cad_ref.py ...    (pxr 가 있으면 바퀴 visual 폭도 잰다)

입력 (읽기만)
  CAD = SIM_CAD_DIR → SIM_PRIV_DIR → <W>/v2_ws/src/amr_sim_private (isaac/ws/sync_src.sh 와 같은 규칙)
    isaac/assets/robot_cad/build_report.json, amr_cad_fleet_fixed.usda (MassAPI·관절·솔버·충돌 구), scanband_gz_tris.npy (단면)
    assets/amr_cad/urdf/amr_cad.urdf (바퀴 관성 텐서), assets/amr_cad/usd/meshes/left_wheel_link_gz.usdc (pxr 일 때 폭만)
  AMHS_DIR (기본 <W>/v2_ws/src/amhs): mobile_robot_v5.urdf.xacro (라이다 자세), nav2_params.yaml·path_validator.params.yaml (footprint)
  SR (이 파일의 저장소): mobile_robot_gz_sim/urdf/mobile_robot_gz.urdf.xacro (legacy 라이다·IMU·구동 한계), isaac/run_fleet.py (LIDARS)
출력: <out-root>/<tag>/ robot_b_measure.json (요약 숫자·출처), section_profile.npz (z 0.190 r(θ) 0.25° 와 높이별 r(0°)),
      inputs.sha256. 기본 out-root = <PRIV>/history/measure_layout/s6/measure, tag = 시각. 폴더가 이미 있거나 SR 안이면 거부.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robot_b_geom as G  # noqa: E402

SR = os.path.normpath(os.path.join(HERE, "..", ".."))
_W = SR.split("/v2_ws/src/")[0] if "/v2_ws/src/" in SR else (SR.split("/sim_ws/")[0] if "/sim_ws/" in SR else None)
PRIV = os.environ.get("SIM_PRIV_DIR") or (os.path.join(_W, "v2_ws/src/amr_sim_private") if _W else None)
CAD = os.environ.get("SIM_CAD_DIR") or PRIV
AMHS = os.environ.get("AMHS_DIR") or (os.path.join(_W, "v2_ws/src/amhs") if _W else None)

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--out-root", default=os.path.join(PRIV, "history/measure_layout/s6/measure") if PRIV else None)
ap.add_argument("--tag", default=datetime.datetime.now().strftime("%y%m%d_%H%M%S"))
ap.add_argument("--scan-z", type=float, default=0.190)
a = ap.parse_args()
if not (CAD and AMHS and a.out_root):
    sys.exit("SIM_CAD_DIR / AMHS_DIR / --out-root 를 정할 수 없다")
OUT = os.path.join(os.path.abspath(a.out_root), a.tag)
if os.path.realpath(OUT).startswith(os.path.realpath(SR) + os.sep):
    sys.exit(f"출력이 SR (git) 안이다: {OUT} — CAD 파생 자료는 PRIV 에만 (D3)")
if os.path.exists(OUT):
    sys.exit(f"이미 있다: {OUT}")

F = {
    "build_report": os.path.join(CAD, "isaac/assets/robot_cad/build_report.json"),
    "fixed_usda": os.path.join(CAD, "isaac/assets/robot_cad/amr_cad_fleet_fixed.usda"),
    "scanband_tris": os.path.join(CAD, "isaac/assets/robot_cad/scanband_gz_tris.npy"),
    "cad_urdf": os.path.join(CAD, "assets/amr_cad/urdf/amr_cad.urdf"),
    "wheel_mesh": os.path.join(CAD, "assets/amr_cad/usd/meshes/left_wheel_link_gz.usdc"),
    "v5_xacro": os.path.join(AMHS, "mobile_robot/mobile_robot_description/urdf/include/mobile_robot_v5.urdf.xacro"),
    "nav2_params": os.path.join(AMHS, "software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml"),
    "path_validator": os.path.join(AMHS, "software/replan_monitor/config/path_validator.params.yaml"),
    "legacy_xacro": os.path.join(SR, "mobile_robot_gz_sim/urdf/mobile_robot_gz.urdf.xacro"),
    "run_fleet": os.path.join(SR, "isaac/run_fleet.py"),
}
for k, p in F.items():
    if not os.path.isfile(p):
        sys.exit(f"입력 없음 {k}: {p}")
FAIL = []


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest()


def rel(p):
    for root, tag in ((CAD, "CAD"), (AMHS, "AM"), (SR, "SR")):
        if p.startswith(root + os.sep):
            return f"{tag}/{os.path.relpath(p, root)}"
    return p


# ------------------------------------------------------------------ usda (텍스트): prim 경로 → 속성
def parse_usda(path):
    text = open(path).read().split('\n    variantSet "visual"')[0]   # visual variant (메시 payload) 앞까지만
    attrs, stack, pending, meta = {}, [], None, 0
    for raw in text.splitlines():
        s = raw.strip()
        m = re.match(r'^(?:def|over|class)\s+(?:\w+\s+)?"([^"]+)"', s)
        if m:
            pending = m.group(1)
            if s.endswith("("):
                meta = 1
            continue
        if meta:
            if s == ")":
                meta = 0
            continue
        if s == "{":
            stack.append(pending or "?"); pending = None
            continue
        if s == "}":
            stack.pop()
            continue
        m = re.match(r'^(?:uniform\s+)?[\w\[\]]+\s+([\w:]+)\s*=\s*(.+)$', s)
        if m and stack:
            attrs.setdefault("/" + "/".join(stack), {})[m.group(1)] = m.group(2)
    return attrs


def vec(s):
    return [float(v) for v in re.findall(r"[-+0-9.eE]+", s)]


U = parse_usda(F["fixed_usda"])
REP = json.load(open(F["build_report"]))


def massapi(p):
    d = U[p]
    return {"mass": float(d["physics:mass"]), "com": vec(d["physics:centerOfMass"]),
            "diag": vec(d["physics:diagonalInertia"]), "pax_wxyz": vec(d["physics:principalAxes"])}


def q2m(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tensor(mp):
    R = q2m(*mp["pax_wxyz"])
    I = R @ np.diag(mp["diag"]) @ R.T
    return {"ixx": I[0, 0], "ixy": I[0, 1], "ixz": I[0, 2], "iyy": I[1, 1], "iyz": I[1, 2], "izz": I[2, 2]}


M = {"tag": a.tag, "made": datetime.datetime.now().isoformat(timespec="seconds"), "tool": rel(os.path.abspath(__file__)),
     "scan_z": a.scan_z, "inputs": {k: {"path": rel(p), "sha256": sha(p)} for k, p in F.items()}}

# ------------------------------------------------------------------ 질량·관성
base = massapi("/amr/base_link")
wl, wr = massapi("/amr/left_wheel_link"), massapi("/amr/right_wheel_link")
M["base"] = {**base, "tensor_body": {k: round(v, 8) for k, v in tensor(base).items()},
             "source": "fixed_usda /amr/base_link MassAPI (generator 가 고정 링크 17 개를 평행축 정리로 합친 값)"}
M["wheel"] = {}
for side, mp in (("left", wl), ("right", wr)):
    p = f"/amr/{side}_wheel_link"
    M["wheel"][side] = {**mp, "tensor_body": {k: round(v, 10) for k, v in tensor(mp).items()},
                        "pos": vec(U[p]["xformOp:translate"]),
                        "radius": float(U[f"{p}/collisions/wheel"]["radius"])}
# URDF 텐서 (gz 쪽 근거) 와 usda 주축 표현이 같은지
root = ET.parse(F["cad_urdf"]).getroot()
for side in ("left", "right"):
    ln = root.find(f"link[@name='{side}_wheel_link']")
    it = {k: float(v) for k, v in ln.find("inertial/inertia").attrib.items()}
    M["wheel"][side]["urdf_inertia"] = it
    M["wheel"][side]["urdf_mass"] = float(ln.find("inertial/mass").get("value"))
    M["wheel"][side]["urdf_com"] = vec(ln.find("inertial/origin").get("xyz"))
    d = max(abs(it[k] - M["wheel"][side]["tensor_body"][k]) for k in it)
    M["wheel"][side]["urdf_vs_usda_tensor_maxdiff"] = d
    if d > 1e-6:
        FAIL.append(f"{side} 바퀴 URDF 텐서 대 usda 주축 텐서 차 {d:.2e} > 1e-6")
L, R_ = M["wheel"]["left"], M["wheel"]["right"]
sym = max(abs(L["pos"][0] - R_["pos"][0]), abs(L["pos"][1] + R_["pos"][1]), abs(L["pos"][2] - R_["pos"][2]), abs(L["radius"] - R_["radius"]))
M["wheel"]["sym_maxdiff"] = sym
if sym > 1e-5:
    FAIL.append(f"바퀴 좌우 대칭 차 {sym:.2e} > 1e-5")
M["wheel"]["separation"] = round(L["pos"][1] - R_["pos"][1], 6)
M["wheel"]["report"] = {"wheel_r": REP["wheel_r"], "wheel_sep": REP["wheel_sep"]}
total = base["mass"] + wl["mass"] + wr["mass"]
M["total_mass"] = {"sum_bodies": round(total, 4), "report_cad_total": REP["cad_total_mass_kg"]}
if abs(total - REP["cad_total_mass_kg"]) > 0.01:
    FAIL.append(f"질량 합 {total:.4f} 대 CAD {REP['cad_total_mass_kg']} 차 > 0.01")

# ------------------------------------------------------------------ 캐스터·접촉·drive·솔버
M["casters"] = {}
for c in ("fl", "fr", "bl", "br"):
    d = U[f"/amr/base_link/collisions/caster_{c}"]
    M["casters"][c] = {"radius": float(d["radius"]), "pos": vec(d["xformOp:translate"])}
M["casters_report"] = {"caster_r": REP["caster_r"], "casters_xy": REP["casters_xy"]}
M["contact_prisms"] = REP["contact_prisms"]
M["upper_boxes_report"] = REP["upper_boxes"]
j = U["/amr/joints/left_wheel_joint"]
M["drive"] = {"damping": float(j["drive:angular:physics:damping"]), "max_force": float(j["drive:angular:physics:maxForce"]),
              "stiffness": float(j["drive:angular:physics:stiffness"]), "type": j["drive:angular:physics:type"].strip('"'),
              "max_joint_velocity_deg_s": float(j["physxJoint:maxJointVelocity"]), "joint_friction": float(j["physxJoint:jointFriction"]),
              "axis": j["physics:axis"].strip('"')}
for side in ("left", "right"):
    jj = U[f"/amr/joints/{side}_wheel_joint"]
    if vec(jj["physics:localPos0"]) != M["wheel"][side]["pos"][:3]:
        FAIL.append(f"{side}_wheel_joint localPos0 != 바퀴 위치")
b = U["/amr/base_link"]
M["solver"] = {"position_iterations": int(b["physxArticulation:solverPositionIterationCount"]),
               "velocity_iterations": int(b["physxArticulation:solverVelocityIterationCount"]),
               "sleep_threshold": float(b["physxArticulation:sleepThreshold"]),
               "stabilization_threshold": float(b["physxArticulation:stabilizationThreshold"]),
               "self_collisions": int(b["physxArticulation:enabledSelfCollisions"])}

# ------------------------------------------------------------------ 라이다·IMU 자세 (세 곳)
def rpy_eval(s):
    return [float(eval(v[2:-1] if v.startswith("${") else v, {"pi": math.pi})) for v in re.findall(r"\$\{[^}]*\}|\S+", s)]


v5 = open(F["v5_xacro"]).read()
lg = open(F["legacy_xacro"]).read()
lid = {}
for name in ("front", "back"):
    pat = rf'base_link_to_{name}_laser_joint".*?<origin xyz="([^"]+)" rpy="([^"]+)"'
    mv, ml = re.search(pat, v5, re.S), re.search(pat, lg, re.S)
    lid[name] = {"v5": {"xyz": vec(mv.group(1)), "rpy": rpy_eval(mv.group(2))},
                 "legacy": {"xyz": vec(ml.group(1)), "rpy": rpy_eval(ml.group(2))}}
rf = open(F["run_fleet"]).read()
for tag, name in (("f", "front"), ("b", "back")):
    m = re.search(rf'\("{tag}", "{name}_laser_link", "\w+", \(([^)]+)\), \(([^)]+)\)\)', rf)
    lid[name]["run_fleet"] = {"xyz": vec(m.group(1)), "rpy": [float(eval(v.strip().replace("math.pi", "pi"), {"pi": math.pi})) for v in m.group(2).split(",")]}
for name, d in lid.items():
    ref = d["v5"]
    for src in ("legacy", "run_fleet"):
        dd = max(max(abs(x - y) for x, y in zip(ref["xyz"], d[src]["xyz"])), max(abs(x - y) for x, y in zip(ref["rpy"], d[src]["rpy"])))
        d[f"{src}_vs_v5"] = dd
        if dd > 1e-6:
            FAIL.append(f"{name} 라이다 자세 {src} 대 v5 차 {dd:.2e}")
M["lidars"] = lid
M["lidar_window_z_ref"] = {"value": 0.1865, "source": "HIST/ifw/docs/layout_1117/inv_robot.md:70 (CAD 창 중앙, 참고만)"}
# legacy 센서·구동 값 (B 가 복사하는 것)
M["legacy_copy"] = {
    "lidar": {k: re.search(p, lg, re.S).group(1) for k, p in (
        ("samples", r"<samples>(\d+)</samples>"), ("min_angle", r"<min_angle>([-0-9.]+)</min_angle>"),
        ("max_angle", r"<max_angle>([-0-9.]+)</max_angle>"), ("update_rate", r'type="gpu_lidar">.*?<update_rate>([0-9.]+)</update_rate>'),
        ("range_min", r"<range>\s*(?:<!--.*?-->\s*)?<min>([0-9.]+)</min>"), ("range_max", r"<max>([0-9.]+)</max>"))},
    "imu_update_rate": re.search(r'type="imu">.*?<update_rate>(\d+)</update_rate>', lg, re.S).group(1),
    "dd_limits": dict(re.findall(r'<xacro:arg name="(dd_\w+)" default="([0-9.]+)"/>', lg)),
    "diffdrive_wheel_separation": re.search(r"<wheel_separation>([0-9.]+)</wheel_separation>", lg).group(1),
}

# ------------------------------------------------------------------ footprint (amhs, 읽기만)
nv = open(F["nav2_params"]).read()
M["footprint"] = {"nav2": sorted(set(re.findall(r'^\s*footprint:\s*"(\[\[[^"]+\]\])"', nv, re.M))),
                  "path_validator": re.findall(r'^\s*footprint:\s*"(\[\[[^"]+\]\])"', open(F["path_validator"]).read(), re.M)}

# ------------------------------------------------------------------ 단면 (scanband 삼각형 → z 평면)
T = np.load(F["scanband_tris"])
STEP = 0.25
TH_DEG = np.arange(0.0, 360.0, STEP)
TH = np.radians(TH_DEG)
seg = G.section_from_tris(T, a.scan_z)
r = G.radial_profile(seg, TH)


def box_r(th, h):
    return h / np.maximum(np.abs(np.cos(th)), np.abs(np.sin(th)))


# 코어 반폭: 면 중앙 ±20° (모서리·하우징 밖) 에서 면까지 거리 = r·max(|cos|,|sin|)
face = np.zeros(len(TH), bool)
for c in (0, 90, 180, 270):
    face |= np.abs(((TH_DEG - c + 180) % 360) - 180) <= 20
fd = (r * np.maximum(np.abs(np.cos(TH)), np.abs(np.sin(TH))))[face]
core_half = float(np.median(fd))
M["section"] = {"z": a.scan_z, "segments": int(len(seg)), "step_deg": STEP,
                "core_half": round(core_half, 5), "core_face_dist_min_max": [round(float(fd.min()), 5), round(float(fd.max()), 5)]}
# 라이다 쪽 모서리: 코어 상자보다 2 mm 넘게 안쪽인 방위 = 노치, r > 0.30 = 하우징
notch, housing = {}, {}
for name, (lx, ly) in (("front", lid["front"]["v5"]["xyz"][:2]), ("back", lid["back"]["v5"]["xyz"][:2])):
    az = math.degrees(math.atan2(ly, lx)) % 360
    near = np.abs(((TH_DEG - az + 180) % 360) - 180) <= 25
    inner = near & (r < box_r(TH, core_half) - 0.002) & (r < 0.30)
    hous = near & (r > 0.30)
    P = np.stack([r * np.cos(TH), r * np.sin(TH)], 1)
    # 노치 바깥 경계: 하우징 한쪽은 x = 상수, 다른 쪽은 y = 상수 (cad-fidelity 1.1 방위 121–127° / 143–152°)
    lo = inner & (((TH_DEG - az + 180) % 360) - 180 < 0)
    hi = inner & (((TH_DEG - az + 180) % 360) - 180 > 0)
    side = {}
    for k, msk in (("lo", lo), ("hi", hi)):
        q = P[msk]
        sx, sy = float(np.std(q[:, 0])), float(np.std(q[:, 1]))
        side[k] = {"axis": "x" if sx < sy else "y", "value": round(float(np.median(q[:, 0] if sx < sy else q[:, 1])), 5),
                   "spread_mm": round(min(sx, sy) * 1e3, 3), "bins": int(msk.sum()),
                   "az_deg": [float(TH_DEG[msk].min()), float(TH_DEG[msk].max())]}
    notch[name] = side
    c = np.array([lx, ly])
    dist = np.linalg.norm(P[hous] - c, axis=1)
    housing[name] = {"center_xy": [lx, ly], "radius_median": round(float(np.median(dist)), 5),
                     "radius_min_max": [round(float(dist.min()), 5), round(float(dist.max()), 5)],
                     "r_max": round(float(np.nanmax(r[hous])), 5), "bins": int(hous.sum()),
                     "az_deg": [float(TH_DEG[hous].min()), float(TH_DEG[hous].max())]}
M["section"]["notch"] = notch
M["section"]["housing"] = housing
M["section"]["r_at_deg"] = {str(d): round(float(r[int(d / STEP)]), 5) for d in (0, 22.5, 45, 67.5, 90, 135, 180, 225, 270, 315)}
# 높이별: 슬롯 (r(면 중앙) < 0.25), 셸 반폭
ZS = np.round(np.arange(0.140, 0.2405, 0.0005), 4)
rz = []
for z in ZS:
    s2 = G.section_from_tris(T, z)
    rr = G.radial_profile(s2, np.radians([0.0, 90.0, 180.0, 270.0]))
    rz.append(rr)
rz = np.array(rz)
# 슬롯 = scan_z 를 포함해 이어진 높이 중 r(0°) < 0.25 (cad-fidelity.md 1.2 와 같은 기준). 띠 끝 (0.14, 0.24) 은 띠 자르기 탓이라 이어짐으로 뺀다
inslot = np.isfinite(rz[:, 0]) & (rz[:, 0] < 0.25)
k0 = int(np.argmin(np.abs(ZS - a.scan_z)))
lo_, hi_ = k0, k0
while lo_ > 0 and inslot[lo_ - 1]:
    lo_ -= 1
while hi_ < len(ZS) - 1 and inslot[hi_ + 1]:
    hi_ += 1
M["section"]["slot_z"] = [float(ZS[lo_]), float(ZS[hi_])] if inslot[k0] else None
M["section"]["slot_rule"] = "scan_z 를 포함한 이어진 구간, r(0°) < 0.25, 0.5 mm 간격"
for zq in (0.150, 0.220):
    k = int(np.argmin(np.abs(ZS - zq)))
    M["section"][f"shell_half_z{zq:.3f}"] = round(float(np.nanmedian(rz[k])), 5)
# 자기 몸이 보이는 각 (A, 조준선 기준, 0.10 m 밖 첫 hit)
M["section"]["self_visible_deg"] = {
    name: G.self_visible_deg(seg, lid[name]["v5"]["xyz"][:2], lid[name]["v5"]["rpy"][2]) for name in ("front", "back")}

# ------------------------------------------------------------------ 바퀴 visual 폭 (pxr 있을 때만)
try:
    if os.environ.get("ISF_PXR_EXTRA"):
        import pxr
        pxr.__path__.append(os.path.join(os.environ["ISF_PXR_EXTRA"], "pxr"))
    from pxr import Usd, UsdGeom
    st = Usd.Stage.Open(F["wheel_mesh"])
    pts = []
    for p in st.Traverse():
        if p.IsA(UsdGeom.Mesh):
            xf = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            pts += [xf.Transform(v) for v in UsdGeom.Mesh(p).GetPointsAttr().Get()]
    P = np.array([[v[0], v[1], v[2]] for v in pts])
    ext = P.max(0) - P.min(0)
    M["wheel_visual_bbox"] = {"extent_xyz": [round(float(v), 5) for v in ext], "width_y": round(float(ext[1]), 5),
                              "diameter_xz": [round(float(ext[0]), 5), round(float(ext[2]), 5)], "points": int(len(P))}
except Exception as e:  # pxr 없음 (호스트 python)
    M["wheel_visual_bbox"] = {"skipped": f"pxr 없음 ({type(e).__name__}) — isaac/tools/pxr_env.sh 뒤 $PXR_PY 로 돌리면 잰다"}

M["fail"] = FAIL
os.makedirs(OUT)
np.savez_compressed(os.path.join(OUT, "section_profile.npz"), th_deg=TH_DEG, r=r, z_levels=ZS, r_z_faces=rz,
                    note=np.array("CAD scanband z 단면: r(θ) at scan_z, 높이별 0/90/180/270° r. PRIV 전용 (git 에 넣지 않음)"))
json.dump(M, open(os.path.join(OUT, "robot_b_measure.json"), "w"), indent=1, ensure_ascii=False)
with open(os.path.join(OUT, "inputs.sha256"), "w") as fh:
    for k, p in F.items():
        fh.write(f"{sha(p)}  {p}\n")
print(os.path.join(OUT, "robot_b_measure.json"))
print("sha256", sha(os.path.join(OUT, "robot_b_measure.json")))
for f_ in FAIL:
    print("FAIL", f_)
sys.exit(1 if FAIL else 0)
