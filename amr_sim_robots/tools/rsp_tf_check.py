#!/usr/bin/env python3
"""[S8] RSP 의 TF (로봇 기술) 와 물리 모델·다른 판의 TF 를 프레임 단위로 대조한다 (ROS 를 띄우지 않는다).

  python3 -I rsp_tf_check.py A B [C ...] [--frames base_link,front_laser_link,...] [--root base_footprint]
                             [--tol 1e-6] [--report FILE] [--json FILE] [--strict-set]
  python3 -I rsp_tf_check.py --selftest

A, B, ... 는 다음 중 하나다 (확장자·내용으로 고른다). 첫 번째 (A) 가 기준이다.
  *.urdf          펼친 URDF (xacro 결과). 고정 관절은 origin 그대로, 움직이는 관절 (continuous·revolute·prismatic) 은 위치 0
  *.yaml / *.txt  `ros2 topic echo /tf_static --once` (또는 여러 메시지) 출력. transforms 의 (frame_id, child_frame_id, 변환)
  run_fleet.py    Isaac 물리 모델의 센서 자리 (LIDARS 표, IMU(...) 한 줄). base_link = base_footprint (항등) 로 본다
계약 프레임 (기본: base_link, front_laser_link, back_laser_link, imu_link) 마다 root (기본 base_footprint) 기준 자세를 사슬로
합성해서 비교한다. 위치 차 (m) 와 회전 차 (rad, 상대 쿼터니언 각) 가 --tol 이하면 PASS. 한쪽에 없으면 FAIL.
계약 밖 프레임은 INFO 로 "A 에만 / B 에만" 을 적는다 (--strict-set 이면 FAIL).
출력 줄: PASS|FAIL|INFO <항목> <내용>, 끝 줄 RESULT PASS|FAIL. rc 0 = FAIL 0, 1 = FAIL 있음, 2 = 입력 오류.
numpy·ROS 없이 돈다 (tf_static 입력만 PyYAML 이 필요).
"""
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

CONTRACT = ("base_link", "front_laser_link", "back_laser_link", "imu_link")
MOVING = ("continuous", "revolute", "prismatic", "floating", "planar")


# ---------- 쿼터니언 (x, y, z, w) ----------
def q_rpy(r, p, y):
    """URDF rpy (고정 축 X→Y→Z, R = Rz(y)·Ry(p)·Rx(r)) → (x, y, z, w)."""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def q_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def q_norm(q):
    n = math.sqrt(sum(v * v for v in q)) or 1.0
    return tuple(v / n for v in q)


def q_rot(q, v):
    x, y, z, _ = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), q_conj(q))
    return (x, y, z)


def q_angle(a, b):
    """두 회전 사이 각 (rad). 2·atan2(|벡터부|, |w|) — 작은 각에서 acos 보다 정확하다."""
    r = q_mul(q_conj(q_norm(a)), q_norm(b))
    return 2.0 * math.atan2(math.sqrt(r[0] ** 2 + r[1] ** 2 + r[2] ** 2), abs(r[3]))


def compose(t1, t2):
    """t = (xyz, q). t1·t2."""
    p = q_rot(t1[1], t2[0])
    return ((t1[0][0] + p[0], t1[0][1] + p[1], t1[0][2] + p[2]), q_norm(q_mul(t1[1], t2[1])))


IDENT = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


# ---------- 입력 ----------
def _floats(s, n=3):
    v = [float(x) for x in (s or "").split()]
    return tuple(v) if len(v) == n else tuple([0.0] * n)


def edges_urdf(text):
    """{child: (parent, (xyz, q), joint_type)}"""
    root = ET.fromstring(text)
    out = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = _floats(o.get("xyz") if o is not None else None)
        rpy = _floats(o.get("rpy") if o is not None else None)
        c = j.find("child").get("link")
        if c in out:
            raise ValueError(f"URDF: 프레임 {c} 의 부모가 둘")
        out[c] = (j.find("parent").get("link"), (xyz, q_rpy(*rpy)), j.get("type"))
    links = [lk.get("name") for lk in root.findall("link")]
    return out, links


def edges_tf_static(text):
    import yaml   # tf_static 입력에서만
    out = {}
    for doc in yaml.safe_load_all(text):
        if not isinstance(doc, dict):
            continue
        for t in doc.get("transforms") or []:
            par = t["header"]["frame_id"].lstrip("/")
            ch = t["child_frame_id"].lstrip("/")
            tr, ro = t["transform"]["translation"], t["transform"]["rotation"]
            e = (par, ((float(tr["x"]), float(tr["y"]), float(tr["z"])),
                       q_norm((float(ro["x"]), float(ro["y"]), float(ro["z"]), float(ro["w"])))), "static")
            if ch in out and out[ch][0] != par:
                raise ValueError(f"tf_static: 프레임 {ch} 의 부모가 둘 ({out[ch][0]}, {par})")
            out[ch] = e
    frames = set(out) | {v[0] for v in out.values()}
    return out, sorted(frames)


_PI = {"math": math, "pi": math.pi}


def edges_run_fleet(text):
    """Isaac run_fleet.py: LIDARS = [("f", "front_laser_link", "f_scan", (x, y, z), (r, p, y)), ...], IMU(... imu_link ..., translations=[[..]], orientations=[[w, x, y, z]])."""
    out = {"base_link": ("base_footprint", IDENT, "fixed")}
    for m in re.finditer(r'\(\s*"\w+"\s*,\s*"(\w+_laser_link)"\s*,\s*"\w+"\s*,\s*\(([^)]*)\)\s*,\s*\(([^)]*)\)\s*\)', text):
        xyz = tuple(float(eval(v, {"__builtins__": {}}, _PI)) for v in m.group(2).split(","))
        rpy = tuple(float(eval(v, {"__builtins__": {}}, _PI)) for v in m.group(3).split(","))
        out[m.group(1)] = ("base_link", (xyz, q_rpy(*rpy)), "fixed")
    m = re.search(r'IMU\([^\n]*?/imu_link/[^\n]*?translations=\[\[([^\]]*)\]\][^\n]*?orientations=\[\[([^\]]*)\]\]', text)
    if m:
        xyz = tuple(float(v) for v in m.group(1).split(","))
        w, x, y, z = (float(v) for v in m.group(2).split(","))
        out["imu_link"] = ("base_link", (xyz, q_norm((x, y, z, w))), "fixed")
    if not any(k.endswith("_laser_link") for k in out):
        raise ValueError("run_fleet.py: LIDARS 표를 못 찾았다")
    return out, sorted(set(out) | {"base_footprint"})


def load(path):
    text = open(path, encoding="utf-8").read()
    base = os.path.basename(path)
    if base == "run_fleet.py" or (base.endswith(".py") and "LIDARS" in text):
        kind, (e, fr) = "run_fleet", edges_run_fleet(text)
    elif text.lstrip().startswith("<") or base.endswith(".urdf"):
        kind, (e, fr) = "urdf", edges_urdf(text)
    else:
        kind, (e, fr) = "tf_static", edges_tf_static(text)
    return {"path": path, "kind": kind, "edges": e, "frames": fr}


def pose(src, frame, root):
    """root 기준 frame 자세와 사슬 (부모 목록). 닿지 않으면 (None, 사슬)."""
    chain, t, f, seen = [], IDENT, frame, set()
    while f != root:
        if f in seen or f not in src["edges"]:
            return None, chain
        seen.add(f)
        par, tr, _ = src["edges"][f]
        t = compose(tr, t)
        chain.append(par)
        f = par
    return t, chain


def compare(srcs, frames, root, tol, strict):
    lines, res = [], {"root": root, "tol": tol, "sources": [{"path": s["path"], "kind": s["kind"], "n_frames": len(s["frames"])} for s in srcs], "items": []}
    ref = srcs[0]
    for s in srcs:
        mv = sorted(c for c, v in s["edges"].items() if v[2] in MOVING)
        lines.append(f"INFO source {s['kind']} {s['path']} frames={len(s['frames'])}" + (f" moving={','.join(mv)}" if mv else ""))
    for other in srcs[1:]:
        tag = f"{os.path.basename(ref['path'])}~{os.path.basename(other['path'])}"
        for fr in frames:
            pa, ca = pose(ref, fr, root)
            pb, cb = pose(other, fr, root)
            if pa is None or pb is None:
                miss = [n for n, p in ((os.path.basename(ref["path"]), pa), (os.path.basename(other["path"]), pb)) if p is None]
                lines.append(f"FAIL {tag}.{fr} {root}→{fr} 없음 ({', '.join(miss)})")
                res["items"].append({"pair": tag, "frame": fr, "ok": False, "missing": miss})
                continue
            dp = math.sqrt(sum((a - b) ** 2 for a, b in zip(pa[0], pb[0])))
            da = q_angle(pa[1], pb[1])
            ok = dp <= tol and da <= tol
            lines.append(f"{'PASS' if ok else 'FAIL'} {tag}.{fr} dpos={dp:.2e} m drot={da:.2e} rad "
                         f"xyz=({pa[0][0]:.6f}, {pa[0][1]:.6f}, {pa[0][2]:.6f}) parent {ca[0] if ca else '-'}|{cb[0] if cb else '-'}")
            res["items"].append({"pair": tag, "frame": fr, "ok": ok, "dpos": dp, "drot": da,
                                 "chain_a": ca, "chain_b": cb, "xyz_a": pa[0], "xyz_b": pb[0]})
        sa, sb = set(ref["frames"]), set(other["frames"])
        only_a, only_b = sorted(sa - sb), sorted(sb - sa)
        st = "FAIL" if strict and (only_a or only_b) else "INFO"
        lines.append(f"{st} {tag}.frame_set common={len(sa & sb)} only_{os.path.basename(ref['path'])}={len(only_a)}"
                     f" only_{os.path.basename(other['path'])}={len(only_b)}")
        if only_a:
            lines.append(f"INFO {tag}.only_a {' '.join(only_a)}")
        if only_b:
            lines.append(f"INFO {tag}.only_b {' '.join(only_b)}")
        res.setdefault("frame_sets", []).append({"pair": tag, "only_a": only_a, "only_b": only_b, "strict": strict})
    nfail = sum(1 for ln in lines if ln.startswith("FAIL"))
    lines.append(f"RESULT {'PASS' if nfail == 0 else 'FAIL'} fail={nfail}")
    res["result"] = "PASS" if nfail == 0 else "FAIL"
    return lines, res


# ---------- selftest ----------
_URDF = """<robot name="t">
 <link name="base_footprint"/><link name="base_link"/><link name="front_laser_link"/><link name="imu_link"/><link name="w"/>
 <joint name="j0" type="fixed"><parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>
 <joint name="j1" type="fixed"><parent link="base_link"/><child link="front_laser_link"/><origin xyz="0.218 -0.218 0.190" rpy="3.141592653589793 0 -0.7853981633974483"/></joint>
 <joint name="j2" type="fixed"><parent link="base_link"/><child link="imu_link"/></joint>
 <joint name="j3" type="continuous"><parent link="base_link"/><child link="w"/><origin xyz="0 0.2 0.08"/></joint>
</robot>"""


def _tfyaml(qz_extra=0.0, dx=0.0, chain=False):
    q = q_rpy(math.pi, 0.0, -0.25 * math.pi + qz_extra)
    if chain:   # base_link → mid → front_laser_link (같은 합성)
        tr = [("base_footprint", "base_link", (0, 0, 0), (0, 0, 0, 1)), ("base_link", "mid", (0.1 + dx, 0, 0), (0, 0, 0, 1)),
              ("mid", "front_laser_link", (0.118, -0.218, 0.19), q), ("base_link", "imu_link", (0, 0, 0), (0, 0, 0, 1))]
    else:
        tr = [("base_footprint", "base_link", (0, 0, 0), (0, 0, 0, 1)), ("base_link", "front_laser_link", (0.218 + dx, -0.218, 0.19), q),
              ("base_link", "imu_link", (0, 0, 0), (0, 0, 0, 1))]
    out = ["transforms:"]
    for p, c, t, r in tr:
        out += [f"- header:\n    stamp: {{sec: 0, nanosec: 0}}\n    frame_id: {p}\n  child_frame_id: {c}",
                f"  transform:\n    translation: {{x: {t[0]}, y: {t[1]}, z: {t[2]}}}\n    rotation: {{x: {r[0]!r}, y: {r[1]!r}, z: {r[2]!r}, w: {r[3]!r}}}"]
    return "\n".join(out) + "\n---\n"


_RF = '''LIDARS = [("f", "front_laser_link", "f_scan", (0.218, -0.218, 0.190), (math.pi, 0.0, -0.25 * math.pi)),
          ("b", "back_laser_link", "b_scan", (-0.218, 0.218, 0.190), (math.pi, 0.0, 0.75 * math.pi))]
        IMU(f"{base}/imu_link/imu_sensor", translations=[[0.0, 0.0, 0.0]], orientations=[[1.0, 0.0, 0.0, 0.0]])
'''


def selftest():
    import tempfile
    fails = []

    def chk(cond, name):
        print(("ok   " if cond else "FAIL ") + name)
        cond or fails.append(name)

    # 쿼터니언: rpy (π, 0, −π/4) 로 x 축을 돌리면 (cos −45°, sin −45°, 0)
    q = q_rpy(math.pi, 0.0, -0.25 * math.pi)
    v = q_rot(q, (1.0, 0.0, 0.0))
    chk(abs(v[0] - math.cos(-math.pi / 4)) < 1e-12 and abs(v[1] - math.sin(-math.pi / 4)) < 1e-12 and abs(v[2]) < 1e-12, "q_rpy x-axis")
    v = q_rot(q, (0.0, 0.0, 1.0))
    chk(abs(v[2] + 1.0) < 1e-12, "q_rpy roll pi flips z")
    chk(abs(q_angle(q_rpy(0, 0, 0.3), q_rpy(0, 0, 0.3 + 1e-7)) - 1e-7) < 1e-12, "q_angle small")
    chk(q_angle(q, tuple(-c for c in q)) < 1e-12, "q_angle sign")
    with tempfile.TemporaryDirectory() as d:
        def w(name, text):
            p = os.path.join(d, name)
            open(p, "w").write(text)
            return p
        u = w("a.urdf", _URDF)
        t0, t1, t2, t3 = w("same.yaml", _tfyaml()), w("rot.yaml", _tfyaml(qz_extra=2e-6)), w("pos.yaml", _tfyaml(dx=5e-6)), w("chain.yaml", _tfyaml(chain=True))
        fr = ("base_link", "front_laser_link", "imu_link")
        try:
            import yaml  # noqa: F401
            have_yaml = True
        except ImportError:
            have_yaml = False
        if have_yaml:
            _, r = compare([load(u), load(t0)], fr, "base_footprint", 1e-6, False)
            chk(r["result"] == "PASS", "urdf == tf_static")
            _, r = compare([load(u), load(t1)], fr, "base_footprint", 1e-6, False)
            chk(r["result"] == "FAIL" and [i["frame"] for i in r["items"] if not i["ok"]] == ["front_laser_link"], "rot 2e-6 → FAIL")
            _, r = compare([load(u), load(t2)], fr, "base_footprint", 1e-6, False)
            chk(r["result"] == "FAIL", "pos 5e-6 → FAIL")
            _, r = compare([load(u), load(t3)], fr, "base_footprint", 1e-6, False)
            chk(r["result"] == "PASS", "chain (base_link→mid→laser) 합성 같음")
            _, r = compare([load(u), load(t3)], fr, "base_footprint", 1e-6, True)
            chk(r["result"] == "FAIL", "strict-set: mid·w 차이 → FAIL")
            _, r = compare([load(u), load(t0)], fr + ("back_laser_link",), "base_footprint", 1e-6, False)
            chk(r["result"] == "FAIL", "없는 계약 프레임 → FAIL")
        else:
            print("skip tf_static (PyYAML 없음)")
        rf = w("run_fleet.py", _RF)
        s = load(rf)
        chk(s["kind"] == "run_fleet" and set(s["edges"]) == {"base_link", "front_laser_link", "back_laser_link", "imu_link"}, "run_fleet parse")
        _, r = compare([load(u), s], fr, "base_footprint", 1e-6, False)
        chk(r["result"] == "PASS", "urdf == run_fleet")
        s2 = load(w("x.urdf", _URDF.replace('-0.218 0.190', '-0.218 0.191')))
        _, r = compare([load(u), s2], fr, "base_footprint", 1e-6, False)
        chk(r["result"] == "FAIL", "urdf z 1 mm → FAIL")
        try:
            edges_urdf(_URDF.replace('<child link="imu_link"/>', '<child link="base_link"/>'))
            chk(False, "부모 둘 거부")
        except ValueError:
            chk(True, "부모 둘 거부")
    print("SELFTEST", "PASS" if not fails else f"FAIL {fails}")
    return 0 if not fails else 1


def main(argv):
    if "--selftest" in argv:
        return selftest()
    frames, root, tol, report, jout, strict, paths = list(CONTRACT), "base_footprint", 1e-6, None, None, False, []
    it = iter(argv)
    for a in it:
        if a == "--frames":
            frames = [f for f in next(it).split(",") if f]
        elif a == "--root":
            root = next(it)
        elif a == "--tol":
            tol = float(next(it))
        elif a == "--report":
            report = next(it)
        elif a == "--json":
            jout = next(it)
        elif a == "--strict-set":
            strict = True
        elif a.startswith("-"):
            print(__doc__)
            return 2
        else:
            paths.append(a)
    if len(paths) < 2:
        print(__doc__)
        return 2
    try:
        srcs = [load(p) for p in paths]
    except (OSError, ValueError, ET.ParseError) as e:
        print(f"FAIL input {e}\nRESULT FAIL fail=1")
        return 2
    lines, res = compare(srcs, frames, root, tol, strict)
    txt = "\n".join(lines) + "\n"
    sys.stdout.write(txt)
    if report:
        open(report, "w").write(txt)
    if jout:
        json.dump(res, open(jout, "w"), indent=1, ensure_ascii=False)
    return 0 if res["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
