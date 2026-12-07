#!/usr/bin/env python3
"""[S6 c2] B spec 정적 검사 (설계 S6_DESIGN.md 1.4절). 판을 띄우지 않는다. numpy·yaml 만.

  python3 -I check_spec.py [--spec spec/simple.yaml] [--measure <robot_b_measure.json>] [--urdf <B urdf> --legacy-urdf <legacy urdf>]
    --measure 기본 = spec measure_ref 경로 (PRIV/… → SIM_PRIV_DIR 또는 <W>/v2_ws/src/amr_sim_private). 없으면 측정 대조 항목은 SKIP.
    --urdf / --legacy-urdf: xacro 로 펼친 URDF (컨테이너: xacro simple.urdf.xacro > b.urdf). 메시 0, 센서·플러그인 블록 = legacy
      (허용 차이 wheel_separation·wheel_radius 두 값), 링크·관절 이름이 legacy 와 같은지, 질량 합.
출력: 줄마다 PASS / FAIL / SKIP, 끝에 RESULT. rc 0 = FAIL 0.
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robot_b_geom as G  # noqa: E402

PKG = os.path.normpath(os.path.join(HERE, ".."))
SR = os.path.normpath(os.path.join(PKG, ".."))
_W = SR.split("/v2_ws/src/")[0] if "/v2_ws/src/" in SR else (SR.split("/sim_ws/")[0] if "/sim_ws/" in SR else None)
PRIV = os.environ.get("SIM_PRIV_DIR") or (os.path.join(_W, "v2_ws/src/amr_sim_private") if _W else "")

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--spec", default=os.path.join(PKG, "spec", "simple.yaml"))
ap.add_argument("--measure", default=None)
ap.add_argument("--urdf", default=None)
ap.add_argument("--legacy-urdf", default=None)
ap.add_argument("--json", default=None, help="결과 JSON (선택)")
a = ap.parse_args()
S = yaml.safe_load(open(a.spec))
RES = {"spec": a.spec, "checks": []}
NF = 0


def out(kind, name, msg):
    global NF
    NF += kind == "FAIL"
    RES["checks"].append({"kind": kind, "name": name, "msg": msg})
    print(f"{kind} {name}: {msg}", flush=True)


def ok(cond, name, msg):
    out("PASS" if cond else "FAIL", name, msg)


def q2m(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tdiff(mp):
    I = q2m(*mp["pax_wxyz"]) @ np.diag(mp["diag"]) @ q2m(*mp["pax_wxyz"]).T
    t = mp["inertia"]
    return max(abs(I[0, 0] - t["ixx"]), abs(I[0, 1] - t["ixy"]), abs(I[0, 2] - t["ixz"]),
               abs(I[1, 1] - t["iyy"]), abs(I[1, 2] - t["iyz"]), abs(I[2, 2] - t["izz"]))


# ------------------------------------------------------------------ 1. 라이다 원점이 코어 밖
for name in ("front", "back"):
    L = S["lidars"][name]
    x, y = L["xyz"][:2]
    inside = [k for k, b in S["scanband"]["boxes"].items() if b["x"][0] <= x <= b["x"][1] and b["y"][0] <= y <= b["y"][1]
              and b["z"][0] <= L["xyz"][2] <= b["z"][1]]
    half = S["scanband"]["boxes"]["core_mid"]["y"][1]
    ok(not inside and abs(x) > half and abs(y) > half, f"1.lidar_outside_core.{name}",
       f"라이다 ({x}, {y}) |x|,|y| > 코어 반폭 {half} (여유 {min(abs(x), abs(y)) - half:.3f}), 감싼 scanband 상자 {inside or '없음'}")

# ------------------------------------------------------------------ 2. 자기 몸 가시각 > 최대 FOV 반각
shapes = G.b_shapes(S, S["lidars"]["front"]["xyz"][2])
segs = G.shapes_segs(shapes)
half_deg = {"scan_a": math.degrees(S["lidars"]["half_fov"]), "scan_b_front": math.degrees(2.30), "scan_b_back": math.degrees(2.33)}
vis = {}
for name in ("front", "back"):
    L = S["lidars"][name]
    v = G.self_visible_deg(segs, L["xyz"][:2], L["rpy"][2], rmin=S["lidars"]["range"][0])
    vis[name] = v
    need = max(half_deg["scan_a"], half_deg["scan_b_" + name])
    ok(v["min"] is not None and v["min"] > need, f"2.self_visible.{name}",
       f"자기 몸이 보이는 조준선 각 {v} deg > FOV 반각 {need:.2f} (스캔 A {half_deg['scan_a']:.2f}, B {half_deg['scan_b_' + name]:.2f}), "
       f"여유 {v['min'] - need:.2f} deg. run_fleet 경고 기준 2.37 rad = {math.degrees(2.37):.2f}")
RES["self_visible_deg"] = vis

# ------------------------------------------------------------------ 3. 하우징 반지름 < 라이다 min range
for k, c in S["scanband"]["cylinders"].items():
    ok(c["radius"] < S["lidars"]["range"][0], f"3.housing_lt_min_range.{k}", f"r {c['radius']} < min {S['lidars']['range'][0]}")
    lid = [n for n in ("front", "back") if np.allclose(S["lidars"][n]["xyz"][:2], c["xy"], atol=1e-9)]
    ok(len(lid) == 1, f"3.housing_on_lidar.{k}", f"중심 {c['xy']} = 라이다 {lid}")

# ------------------------------------------------------------------ 4. 접촉 상자: z 0.10–0.30 밖, footprint + 여유 안
fp = 0.315 + S["footprint_margin"]
for k, b in S["contact"]["boxes"].items():
    ok(b["z"][1] <= 0.10 + 1e-12 or b["z"][0] >= 0.30 - 1e-12, f"4.contact_outside_scan_band.{k}", f"z {b['z']} (0.10–0.30 밖)")
    ok(max(abs(v) for v in b["x"] + b["y"]) <= fp + 1e-12, f"4.contact_in_footprint.{k}", f"xy {b['x']} {b['y']} ⊂ ±{fp:.3f}")
for k, b in S["scanband"]["boxes"].items():
    ok(max(abs(v) for v in b["x"] + b["y"]) <= 0.315 + 1e-12, f"4.scanband_in_contact.{k}", f"xy {b['x']} {b['y']} ⊂ ±0.315")

# ------------------------------------------------------------------ 5. 질량·관성 (두 표현이 같은지)
tot = S["base"]["mass"] + 2 * S["wheel"]["mass"]
ok(abs(tot - 223.9601) <= 0.01, "5.total_mass", f"base {S['base']['mass']} + 바퀴 2×{S['wheel']['mass']} = {tot:.4f} (CAD 223.9601 ± 0.01)")
for k, mp in (("base", S["base"]), ("wheel.left", S["wheel"]["left"]), ("wheel.right", S["wheel"]["right"])):
    d = tdiff(mp)
    ok(d <= 1e-6 * max(1.0, max(mp["diag"])), f"5.tensor_vs_principal.{k}", f"|R diag Rᵀ − inertia| 최대 {d:.2e}")

# ------------------------------------------------------------------ 측정 JSON 대조 (5·6·7)
mpath = a.measure
if mpath is None:
    rp = S["measure_ref"]["path"]
    mpath = os.path.join(PRIV, rp[len("PRIV/"):]) if rp.startswith("PRIV/") and PRIV else rp
M = None
if mpath and os.path.isfile(mpath):
    import hashlib
    h = hashlib.sha256(open(mpath, "rb").read()).hexdigest()
    ok(h == S["measure_ref"]["sha256"], "0.measure_sha256", f"{mpath} sha256 {h[:16]}… (spec {S['measure_ref']['sha256'][:16]}…)")
    M = json.load(open(mpath))
else:
    out("SKIP", "measure", f"측정 JSON 없음 ({mpath}) — 5·6·7 의 측정 대조 생략")

if M:
    def vdiff(a_, b_):
        return max(abs(x - y) for x, y in zip(a_, b_))
    mb = M["base"]
    d = max(abs(S["base"]["mass"] - mb["mass"]), vdiff(S["base"]["com"], mb["com"]), vdiff(S["base"]["diag"], mb["diag"]),
            vdiff(S["base"]["pax_wxyz"], mb["pax_wxyz"]), max(abs(S["base"]["inertia"][k] - v) for k, v in mb["tensor_body"].items()))
    ok(d <= 1e-5, "5.base_vs_measure", f"질량·COM·관성 최대 차 {d:.2e} (1e-5)")
    for side in ("left", "right"):
        mw, sw = M["wheel"][side], S["wheel"][side]
        d = max(abs(S["wheel"]["mass"] - mw["mass"]), vdiff(sw["com"], mw["com"]), vdiff(sw["diag"], mw["diag"]),
                vdiff(sw["pax_wxyz"], mw["pax_wxyz"]), max(abs(sw["inertia"][k] - v) for k, v in mw["urdf_inertia"].items()),
                abs(S["wheel"]["radius"] - mw["radius"]), abs(S["wheel"]["z"] - mw["pos"][2]),
                abs(S["wheel"]["y"] - abs(mw["pos"][1])), abs(mw["pos"][0]))
        ok(d <= 1e-5, f"5.wheel_vs_measure.{side}", f"질량·COM·관성·반지름·위치 최대 차 {d:.2e}")
    w = M.get("wheel_visual_bbox", {})
    if "width_y" in w:
        ok(abs(S["wheel"]["width"] - w["width_y"]) <= 1e-4, "5.wheel_width", f"spec {S['wheel']['width']} 대 CAD bbox {w['width_y']}")
    else:
        out("SKIP", "5.wheel_width", "측정 JSON 에 바퀴 폭 없음 (pxr 없이 잼)")
    d = max(max(abs(S["caster"]["radius"] - c["radius"]), vdiff(S["caster"]["xy"][k], c["pos"][:2]), abs(S["caster"]["z"] - c["pos"][2]))
            for k, c in M["casters"].items())
    ok(d <= 1e-6, "5.casters_vs_measure", f"반지름·위치 최대 차 {d:.2e}")
    d = max(abs(S["drive"]["damping"] - M["drive"]["damping"]), abs(S["drive"]["max_force"] - M["drive"]["max_force"]),
            abs(S["drive"]["max_joint_velocity_deg_s"] - M["drive"]["max_joint_velocity_deg_s"]),
            abs(S["drive"]["stiffness"] - M["drive"]["stiffness"]), abs(S["drive"]["joint_friction"] - M["drive"]["joint_friction"]))
    ok(d == 0, "5.drive_vs_measure", f"drive 차 {d}")
    sv = M["solver"]
    ok(S["solver"]["position_iterations"] == sv["position_iterations"] and S["solver"]["velocity_iterations"] == sv["velocity_iterations"]
       and S["solver"]["sleep_threshold"] == sv["sleep_threshold"] and S["solver"]["stabilization_threshold"] == sv["stabilization_threshold"]
       and int(S["solver"]["self_collisions"]) == sv["self_collisions"], "5.solver_vs_measure", f"spec {S['solver']} 대 {sv}")
    for k, p in M["contact_prisms"].items():
        b = S["contact"]["boxes"]["contact_lower" if k == "hull_lower" else "contact_upper"]
        ok(abs(b["z"][0] - p["z"][0]) < 1e-9 and abs(b["z"][1] - p["z"][1]) < 1e-9 and
           max(abs(v) for v in p["xy_min"] + p["xy_max"]) <= max(abs(v) for v in b["x"] + b["y"]) + 1e-9,
           f"5.contact_vs_A.{k}", f"A {k} z {p['z']} xy {p['xy_min']}–{p['xy_max']} ⊂ B 상자 z {b['z']} ±{b['x'][1]}")
    # 6. 라이다·IMU 자세 = v5
    for name in ("front", "back"):
        v5 = M["lidars"][name]["v5"]
        d = max(vdiff(S["lidars"][name]["xyz"], v5["xyz"]), vdiff(S["lidars"][name]["rpy"], v5["rpy"]))
        ok(d <= 1e-6, f"6.lidar_vs_v5.{name}", f"자세 차 {d:.2e} (legacy {M['lidars'][name]['legacy_vs_v5']:.1e}, run_fleet {M['lidars'][name]['run_fleet_vs_v5']:.1e})")
    lc = M["legacy_copy"]
    ok(int(lc["lidar"]["samples"]) == S["lidars"]["samples"] and float(lc["lidar"]["max_angle"]) == S["lidars"]["half_fov"]
       and float(lc["lidar"]["update_rate"]) == S["lidars"]["update_rate"] and float(lc["lidar"]["range_min"]) == S["lidars"]["range"][0]
       and float(lc["lidar"]["range_max"]) == S["lidars"]["range"][1] and int(lc["imu_update_rate"]) == S["imu"]["update_rate"],
       "6.beams_imu_vs_legacy", f"legacy {lc['lidar']} imu {lc['imu_update_rate']} Hz")
    lim = {"max_v": "dd_max_v", "max_w": "dd_max_w", "acc_v": "dd_acc_v", "dec_v": "dd_dec_v", "acc_w": "dd_acc_w", "dec_w": "dd_dec_w"}
    ok(all(abs(S["limits"][k] - float(lc["dd_limits"][v])) < 1e-12 for k, v in lim.items()), "6.limits_vs_legacy", f"{S['limits']}")
    # 슬롯·코어·셸
    sec = M["section"]
    ok(sec["slot_z"] == S["scanband"]["boxes"]["core_mid"]["z"], "7.slot_z", f"CAD 슬롯 {sec['slot_z']} = 코어 z {S['scanband']['boxes']['core_mid']['z']}")
    ok(abs(sec["core_half"] - S["scanband"]["boxes"]["core_mid"]["y"][1]) <= 5e-4, "7.core_half", f"CAD {sec['core_half']} 대 B {S['scanband']['boxes']['core_mid']['y'][1]}")
    ok(abs(sec["shell_half_z0.150"] - S["scanband"]["boxes"]["shell_lower"]["x"][1]) <= 5e-4, "7.shell_half", f"CAD z 0.150 {sec['shell_half_z0.150']} 대 B {S['scanband']['boxes']['shell_lower']['x'][1]}")
    for name, hk in (("front", "housing_f"), ("back", "housing_b")):
        ok(abs(sec["housing"][name]["radius_median"] - S["scanband"]["cylinders"][hk]["radius"]) <= 5e-4, f"7.housing_r.{name}",
           f"CAD {sec['housing'][name]['radius_median']} ({sec['housing'][name]['radius_min_max']}) 대 B {S['scanband']['cylinders'][hk]['radius']}")
    # 7. 단면 대조 (프로파일 npz)
    npz = os.path.join(os.path.dirname(mpath), "section_profile.npz")
    if os.path.isfile(npz):
        z = np.load(npz)
        th = z["th_deg"]
        rb = G.radial_profile(segs, np.radians(th))
        c = G.profile_compare(z["r"], rb, th)
        RES["section_compare"] = c
        cc = c["cont"]
        ok(cc["median_mm"] <= 1.0 and cc["p95_mm"] <= 3.0 and cc["max_mm"] <= 15.0, "7.section_profile",
           f"|r_B − r_CAD| 연속 방위 {cc['n']} 개 중앙 {cc['median_mm']} / p95 {cc['p95_mm']} / 최대 {cc['max_mm']} mm "
           f"(기준 1 / 3 / 15), 계단 근처 {c['excluded_bins']} 방위 뺌 (전체 최대 {c['all']['max_mm']} mm, {c['worst_cont_deg']}°)")
        ok(c["housing_width_diff_deg"] is not None and max(c["housing_width_diff_deg"]) <= 1.5, "7.housing_width",
           f"하우징 각폭 A {[h['width_deg'] for h in c['housing_a']]} 대 B {[h['width_deg'] for h in c['housing_b']]} 차 {c['housing_width_diff_deg']} (≤ 1.5°)")
        a_vis = sec["self_visible_deg"]
        RES["self_visible_deg_A"] = a_vis
        out("PASS", "2.self_visible_vs_A", f"A (CAD) 앞 {a_vis['front']['min']}° / 뒤 {a_vis['back']['min']}°, B 앞 {vis['front']['min']}° / 뒤 {vis['back']['min']}° (참고)")
    else:
        out("SKIP", "7.section_profile", f"프로파일 없음 {npz}")

# ------------------------------------------------------------------ URDF (xacro 펼친 것)
if a.urdf:
    B = ET.parse(a.urdf).getroot()
    ok(len(B.findall(".//mesh")) == 0, "u.mesh_zero", f"<mesh> {len(B.findall('.//mesh'))} 개")
    mass = sum(float(m.get("value")) for m in B.findall("link/inertial/mass"))
    ok(abs(mass - tot) <= 1e-6, "u.mass_sum", f"URDF 링크 질량 합 {mass:.6f} = spec {tot:.6f}")
    if a.legacy_urdf:
        Lg = ET.parse(a.legacy_urdf).getroot()
        ln = lambda r_: sorted(x.get("name") for x in r_.findall("link"))  # noqa: E731
        jn = lambda r_: sorted((x.get("name"), x.get("type")) for x in r_.findall("joint"))  # noqa: E731
        ok(ln(B) == ln(Lg), "u.link_names", f"B {len(ln(B))} 개 = legacy {len(ln(Lg))} 개" + ("" if ln(B) == ln(Lg) else f" 다름 {set(ln(B)) ^ set(ln(Lg))}"))
        ok(jn(B) == jn(Lg), "u.joint_names", f"B {len(jn(B))} 개 = legacy" + ("" if jn(B) == jn(Lg) else f" 다름 {set(jn(B)) ^ set(jn(Lg))}"))

        def blocks(r_, tag):
            return [(g.get("reference"), ET.tostring(e, encoding="unicode")) for g in r_.findall("gazebo") for e in g.findall(tag)]

        def norm(s):
            s = " ".join(s.split())
            try:
                return repr(float(s))   # 숫자는 값으로 (legacy "1.90" = B "1.9")
            except ValueError:
                return s
        for tag in ("sensor", "plugin"):
            bb, ll = blocks(B, tag), blocks(Lg, tag)
            ok(len(bb) == len(ll), f"u.{tag}_count", f"B {len(bb)} 대 legacy {len(ll)}")
            for (rb_, sb), (rl, sl) in zip(bb, ll):
                eb, el = ET.fromstring(sb), ET.fromstring(sl)
                diff = []
                allowed = {"wheel_separation", "wheel_radius"}
                tb = {(x.tag, i): norm(x.text or "") for i, x in enumerate(eb.iter())}
                tl = {(x.tag, i): norm(x.text or "") for i, x in enumerate(el.iter())}
                if set(tb) != set(tl):
                    diff.append(f"요소 다름 {sorted(set(tb) ^ set(tl))[:5]}")
                for k in tb:
                    if k in tl and tb[k] != tl[k] and k[0] not in allowed:
                        diff.append(f"{k[0]} {tl[k]!r}→{tb[k]!r}")
                ab = {(x.tag, i): sorted(x.attrib.items()) for i, x in enumerate(eb.iter())}
                al = {(x.tag, i): sorted(x.attrib.items()) for i, x in enumerate(el.iter())}
                diff += [f"{k[0]} attr" for k in ab if k in al and ab[k] != al[k]]
                name = eb.get("name") or eb.get("filename")
                ok(rb_ == rl and not diff, f"u.{tag}.{name}", f"reference {rb_}" + (f" 다름: {diff}" if diff else " = legacy" +
                   (" (허용: " + ", ".join(f"{k[0]} {tl[k]}→{tb[k]}" for k in tb if k in tl and tb[k] != tl[k]) + ")" if any(k in tl and tb[k] != tl[k] for k in tb) else "")))

print(f"RESULT {'FAIL' if NF else 'PASS'} fail={NF} checks={len(RES['checks'])}")
if a.json:
    json.dump(RES, open(a.json, "w"), indent=1, ensure_ascii=False)
sys.exit(1 if NF else 0)
