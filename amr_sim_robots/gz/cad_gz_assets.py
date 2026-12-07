#!/usr/bin/env python3
"""[S7] gz 로봇 A (cad) 의 CAD 파생 메시를 런타임에 만든다. git 에는 이 코드와 경로 규칙만 있다 (D3).

  python3 -I cad_gz_assets.py ensure  [--cad-dir D] [--cache C]   캐시 폴더를 (없으면 만들고) 경로 한 줄
  python3 -I cad_gz_assets.py resolve [--cad-dir D] [--cache C]   'cad_root=… cache=… key=…' 한 줄 (아무것도 안 쓴다, dry 판용)
  python3 -I cad_gz_assets.py verify  <캐시 폴더>                  메시 sha·입력 key 가 지금 CAD 와 맞는지
  python3 -I cad_gz_assets.py --selftest                           가짜 CAD 로 생성·거부 규칙 시험 (CAD 필요 없음)
  (launch) launch_xacro(share_dir) → '<cad.urdf.xacro> cad_gz_dir:=… cad_collision:=… cad_scanband:=…' (spawn_robot·simulation)

CAD 폴더 R (안 구조 = PRIV = SR 안 목표 경로) 찾는 순서 — 첫 번째로 R/isaac/assets/robot_cad 가 있는 곳:
  1. --cad-dir, 2. SIM_CAD_DIR, 3. SW 배포 (이 파일이 <X>/src/amr-gz-sim-example/... 이면 X: Isaac A 의 run_fleet 이 읽는 sync 사본과 같은 파일),
  4. 이 파일의 저장소 (SR 안 목표 경로, .gitignore), 5. SIM_PRIV_DIR → <W>/v2_ws/src/amr_sim_private.  없으면 멈춘다 (gz A 는 CAD 없이 뜨지 않는다).
입력 (읽기만): R/isaac/assets/robot_cad/{amr_cad_fleet_fixed.usda, scanband_gz_skin_tris.npy, scanband_gz_tris.npy, build_report.json},
  그리고 이 패키지 spec/simple.yaml (A 에서 잰 물리값 — 여기서 fixed usda 와 다시 대조한다. 다르면 멈춘다).
캐시 (git 밖이어야 한다 — git 작업 트리 안이면 거부): --cache → SIM_CAD_GZ_CACHE → (3 이면) <SW>/cad_gz → SIM_RUNS/cad_gz.
  <캐시>/<key>/ = cad_gz.yaml (출처 sha·메시 sha·삼각형 수·윗 상자) + meshes/{scanband_skin,scanband_band,hull_lower,hull_upper}.stl
  key = sha256(이 파일, 입력 다섯의 sha)[:16]. 같은 입력이면 다시 만들지 않는다 (임시 폴더 → rename, 여러 로봇이 같이 불러도 된다).
메시: scanband 는 다른 로봇 gpu_lidar 가 보는 visual (Isaac A 의 scanband 와 같은 CAD 삼각형; 양면으로 쓴다 — 감김 방향을 모름),
  hull 은 접촉 볼록 프리즘 (Isaac A 의 hull_lower/upper 그대로, 바깥 법선). 윗 상자 6 개는 숫자만 cad_gz.yaml 에.
"""
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import sys
import tempfile

import numpy as np
import yaml

SCHEMA = 1
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                                      # amr_sim_robots (src 또는 install share)
REAL = os.path.dirname(os.path.realpath(__file__))
REAL_PKG = os.path.dirname(REAL)
CODE_ROOT = os.path.dirname(REAL_PKG)                            # 저장소 (SR·worktree) 또는 SW/src/amr-gz-sim-example
SPEC_DEFAULT = os.path.join(PKG, "spec", "simple.yaml")
RC = "isaac/assets/robot_cad"
INPUTS = {   # 이름 → R 기준 상대 경로
    "fixed_usda": f"{RC}/amr_cad_fleet_fixed.usda",
    "skin_npy": f"{RC}/scanband_gz_skin_tris.npy",
    "band_npy": f"{RC}/scanband_gz_tris.npy",
    "build_report": f"{RC}/build_report.json",
}
SCAN_FREE_Z = (0.10, 0.30)     # 접촉체가 없어야 하는 스캔면 구간 (A·B 같은 규칙, build_cad_fleet_robot.py 머리 주석)
TOL = 1e-6


class CadGzError(RuntimeError):
    pass


def _fail(msg):
    raise CadGzError(f"[cad_gz] {msg}")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


# ------------------------------------------------------------------ 경로 규칙
def _sw_root():
    """이 파일이 <X>/src/amr-gz-sim-example/... (SW 스냅샷, symlink-install 이면 install 도 여기로 풀린다) 이면 X."""
    tail = os.sep + os.path.join("src", "amr-gz-sim-example")
    return CODE_ROOT[: -len(tail)] if CODE_ROOT.endswith(tail) else None


def _priv_default():
    env = os.environ.get("SIM_PRIV_DIR")
    if env:
        return env
    for mark in ("/v2_ws/src/", "/sim_ws/"):
        if mark in CODE_ROOT:
            return os.path.join(CODE_ROOT.split(mark)[0], "v2_ws/src/amr_sim_private")
    return None


def cad_candidates(cad_dir=None):
    c = [("arg", cad_dir), ("SIM_CAD_DIR", os.environ.get("SIM_CAD_DIR")), ("sw", _sw_root()),
         ("repo", CODE_ROOT), ("priv", _priv_default())]
    return [(k, os.path.abspath(v)) for k, v in c if v]


def resolve_cad(cad_dir=None):
    tried = []
    for kind, root in cad_candidates(cad_dir):
        if kind in ("arg", "SIM_CAD_DIR") and not os.path.isdir(os.path.join(root, RC)):
            _fail(f"{kind}={root} 에 {RC}/ 가 없다 (안 구조는 PRIV 와 같아야 한다)")
        if os.path.isdir(os.path.join(root, RC)):
            miss = [p for p in INPUTS.values() if not os.path.isfile(os.path.join(root, p))]
            if miss:
                _fail(f"CAD 폴더 {root} ({kind}) 에 입력이 없다: {', '.join(miss)}")
            return kind, root
        tried.append(f"{kind}:{root}")
    _fail("CAD 가 없다 — gz 로봇 A (SIM_ROBOT=cad) 는 CAD 없이 뜨지 않는다. SIM_CAD_DIR=<PRIV 같은 구조 폴더> 를 주거나 "
          f"PRIV 를 둔다 (D3). 찾아본 곳: {' '.join(tried) or '-'}")


def in_git_tree(path):
    p = os.path.realpath(path)
    while True:
        if os.path.exists(os.path.join(p, ".git")):
            return p
        up = os.path.dirname(p)
        if up == p:
            return None
        p = up


def resolve_cache(kind, cad_root, cache=None):
    c = cache or os.environ.get("SIM_CAD_GZ_CACHE")
    if not c and kind == "sw":
        c = os.path.join(cad_root, "cad_gz")
    if not c and os.environ.get("SIM_RUNS"):
        c = os.path.join(os.environ["SIM_RUNS"], "cad_gz")
    if not c:
        _fail("캐시 폴더를 정할 수 없다 — SIM_CAD_GZ_CACHE=<git 밖 폴더> (또는 SIM_RUNS) 를 준다")
    c = os.path.abspath(c)
    g = in_git_tree(c)
    if g:
        _fail(f"캐시 {c} 가 git 작업 트리 {g} 안이다 — CAD 파생 메시는 git 밖에만 (D3)")
    return c


def input_files(cad_root, spec=SPEC_DEFAULT):
    f = {k: os.path.join(cad_root, p) for k, p in INPUTS.items()}
    f["spec"] = spec
    return f


def make_key(files):
    h = hashlib.sha256()
    h.update(f"schema={SCHEMA}\n".encode())
    h.update(f"generator={sha256(os.path.realpath(__file__))}\n".encode())
    for k in sorted(files):
        h.update(f"{k}={sha256(files[k])}\n".encode())
    return h.hexdigest()[:16]


# ------------------------------------------------------------------ usda (텍스트, measure_cad_ref.py 와 같은 규칙)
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
            stack.append(pending or "?")
            pending = None
            continue
        if s == "}":
            stack.pop()
            continue
        m = re.match(r'^(?:uniform\s+)?[\w\[\]]+\s+([\w:]+)\s*=\s*(.+)$', s)
        if m and stack:
            attrs.setdefault("/" + "/".join(stack), {})[m.group(1)] = m.group(2)
    return attrs


def vec(s):
    return [float(v) for v in re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", s)]


def _get(U, prim, key):
    try:
        return U[prim][key]
    except KeyError:
        _fail(f"fixed usda 에 {prim} {key} 가 없다")


# ------------------------------------------------------------------ 물리값 대조 (spec = A 측정값, S6)
def check_physics(U, spec):
    """spec/simple.yaml 의 A 물리값이 지금 CAD (fixed usda) 와 같은지. 다르면 목록을 돌려준다 (빈 목록 = 같음)."""
    bad = []

    def eq(name, got, want, tol=TOL):
        g, w = np.atleast_1d(np.asarray(got, float)), np.atleast_1d(np.asarray(want, float))
        if g.shape != w.shape or not np.all(np.abs(g - w) <= tol * np.maximum(1.0, np.abs(w))):
            bad.append(f"{name}: CAD {g.tolist()} 대 spec {w.tolist()}")

    b = "/amr/base_link"
    eq("base.mass", float(_get(U, b, "physics:mass")), spec["base"]["mass"])
    eq("base.com", vec(_get(U, b, "physics:centerOfMass")), spec["base"]["com"])
    eq("base.diag", vec(_get(U, b, "physics:diagonalInertia")), spec["base"]["diag"])
    eq("base.pax", vec(_get(U, b, "physics:principalAxes")), spec["base"]["pax_wxyz"])
    w = spec["wheel"]
    for side, sg in (("left", 1), ("right", -1)):
        p = f"/amr/{side}_wheel_link"
        eq(f"wheel.{side}.mass", float(_get(U, p, "physics:mass")), w["mass"])
        eq(f"wheel.{side}.com", vec(_get(U, p, "physics:centerOfMass")), w[side]["com"])
        eq(f"wheel.{side}.diag", vec(_get(U, p, "physics:diagonalInertia")), w[side]["diag"])
        eq(f"wheel.{side}.pax", vec(_get(U, p, "physics:principalAxes")), w[side]["pax_wxyz"])
        eq(f"wheel.{side}.pos", vec(_get(U, p, "xformOp:translate")), [0.0, sg * w["y"], w["z"]])
        eq(f"wheel.{side}.radius", float(_get(U, p + "/collisions/wheel", "radius")), w["radius"])
        j = f"/amr/joints/{side}_wheel_joint"
        d = spec["drive"]
        eq(f"drive.{side}.damping", float(_get(U, j, "drive:angular:physics:damping")), d["damping"])
        eq(f"drive.{side}.max_force", float(_get(U, j, "drive:angular:physics:maxForce")), d["max_force"])
        eq(f"drive.{side}.stiffness", float(_get(U, j, "drive:angular:physics:stiffness")), d["stiffness"])
        eq(f"drive.{side}.max_joint_velocity", float(_get(U, j, "physxJoint:maxJointVelocity")), d["max_joint_velocity_deg_s"])
        eq(f"drive.{side}.joint_friction", float(_get(U, j, "physxJoint:jointFriction")), d["joint_friction"])
        eq(f"drive.{side}.local_pos0", vec(_get(U, j, "physics:localPos0")), [0.0, sg * w["y"], w["z"]])
    c = spec["caster"]
    for k, xy in c["xy"].items():
        p = f"{b}/collisions/caster_{k}"
        eq(f"caster.{k}.radius", float(_get(U, p, "radius")), c["radius"])
        eq(f"caster.{k}.pos", vec(_get(U, p, "xformOp:translate")), [xy[0], xy[1], c["z"]])
    s = spec["solver"]
    eq("solver.position_iterations", float(_get(U, b, "physxArticulation:solverPositionIterationCount")), s["position_iterations"])
    eq("solver.velocity_iterations", float(_get(U, b, "physxArticulation:solverVelocityIterationCount")), s["velocity_iterations"])
    eq("solver.sleep_threshold", float(_get(U, b, "physxArticulation:sleepThreshold")), s["sleep_threshold"])
    eq("solver.stabilization_threshold", float(_get(U, b, "physxArticulation:stabilizationThreshold")), s["stabilization_threshold"])
    return bad


# ------------------------------------------------------------------ 형상
def hull_tris(U, name):
    p = f"/amr/base_link/collisions/{name}"
    pts = np.array(vec(_get(U, p, "points")), float).reshape(-1, 3)
    cnt = [int(v) for v in vec(_get(U, p, "faceVertexCounts"))]
    idx = [int(v) for v in vec(_get(U, p, "faceVertexIndices"))]
    if sum(cnt) != len(idx) or max(idx) >= len(pts):
        _fail(f"{name}: 면 색인이 점 수와 맞지 않는다")
    if _get(U, p, "physics:approximation").strip('"') != "convexHull":
        _fail(f"{name}: convexHull 이 아니다")
    cen = pts.mean(axis=0)
    tris, k = [], 0
    for n in cnt:
        f = idx[k:k + n]
        k += n
        for i in range(1, n - 1):
            t = pts[[f[0], f[i], f[i + 1]]]
            nrm = np.cross(t[1] - t[0], t[2] - t[0])
            if np.linalg.norm(nrm) < 1e-12:
                continue
            if np.dot(nrm, t.mean(axis=0) - cen) < 0:     # 볼록: 무게중심에서 바깥으로
                t = t[[0, 2, 1]]
            tris.append(t)
    return np.array(tris, float)


def upper_boxes(U):
    out = []
    pre = "/amr/base_link/collisions/"
    for prim in sorted(U):
        if not prim.startswith(pre) or "/" in prim[len(pre):]:
            continue
        a = U[prim]
        if "size" not in a or "xformOp:scale" not in a:
            continue
        q = vec(a.get("xformOp:orient", "(1, 0, 0, 0)"))
        if np.max(np.abs(np.array(q) - [1, 0, 0, 0])) > TOL:
            _fail(f"{prim}: 회전된 상자는 아직 안 받는다 (orient {q})")
        size = float(a["size"]) * np.array(vec(a["xformOp:scale"]))
        out.append({"name": prim[len(pre):], "xyz": [round(float(v), 9) for v in vec(a["xformOp:translate"])],
                    "size": [round(float(v), 9) for v in size]})
    if not out:
        _fail("fixed usda 에 윗 상자 (Cube) 가 없다")
    return out


def load_tris(path, name):
    t = np.load(path, allow_pickle=False)
    if t.ndim != 3 or t.shape[1:] != (3, 3) or not np.isfinite(t).all() or len(t) == 0:
        _fail(f"{name}: (N,3,3) 유한 삼각형 배열이 아니다 {t.shape}")
    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
    if np.max(np.abs(lo[:2])) > 0.45 or np.max(np.abs(hi[:2])) > 0.45 or lo[2] < -0.01 or hi[2] > 1.0:
        _fail(f"{name}: 범위가 로봇 몸체 밖이다 {lo.tolist()} {hi.tolist()}")
    return t.astype(np.float64)


def write_stl(path, tris):
    tris = np.asarray(tris, np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(ln > 0, n / np.where(ln > 0, ln, 1), 0).astype(np.float32)
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"amr_sim_robots cad_gz_assets (S7) - CAD derived, not for git".ljust(80, b" "))
        f.write(np.uint32(len(tris)).tobytes())
        f.write(rec.tobytes())


def read_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = int(np.frombuffer(f.read(4), "<u4")[0])
        rec = np.frombuffer(f.read(), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    if len(rec) != n:
        _fail(f"{path}: STL 삼각형 수 {len(rec)} 대 머리 {n}")
    return rec["v"].astype(np.float64)


def _bbox(t):
    p = np.asarray(t).reshape(-1, 3)
    return {"min": [round(float(v), 6) for v in p.min(0)], "max": [round(float(v), 6) for v in p.max(0)]}


# ------------------------------------------------------------------ 생성
def build(cad_root, out_dir, files, key, kind):
    U = parse_usda(files["fixed_usda"])
    spec = yaml.safe_load(open(files["spec"]))
    bad = check_physics(U, spec)
    if bad:
        _fail("spec/simple.yaml (A 측정값) 과 지금 CAD 가 다르다 — measure_cad_ref.py 로 다시 재고 spec 을 고친다: " + "; ".join(bad))
    rep = json.load(open(files["build_report"]))
    os.makedirs(os.path.join(out_dir, "meshes"))
    meshes = {}

    def put(name, tris, sides, note):
        f = f"meshes/{name}.stl"
        write_stl(os.path.join(out_dir, f), tris)
        meshes[name] = {"file": f, "sha256": sha256(os.path.join(out_dir, f)), "triangles": int(len(tris)),
                        "sides": sides, "bbox": _bbox(tris), "note": note}

    for nm, src in (("scanband_skin", "skin_npy"), ("scanband_band", "band_npy")):
        t = load_tris(files[src], nm)
        put(nm, np.concatenate([t, t[:, [0, 2, 1]]]), 2, f"{INPUTS[src]} 삼각형 {len(t)} × 양면")
    for nm in ("hull_lower", "hull_upper"):
        t = hull_tris(U, nm)
        z = rep["contact_prisms"][nm]["z"]
        bb = _bbox(t)
        if abs(bb["min"][2] - z[0]) > 1e-4 or abs(bb["max"][2] - z[1]) > 1e-4:
            _fail(f"{nm}: z {bb['min'][2]}–{bb['max'][2]} 가 build_report {z} 와 다르다")
        if bb["max"][2] > SCAN_FREE_Z[0] + 1e-9 and bb["min"][2] < SCAN_FREE_Z[1] - 1e-9:
            _fail(f"{nm}: 스캔면 구간 {SCAN_FREE_Z} 에 접촉체가 있다")
        put(nm, t, 1, f"{INPUTS['fixed_usda']} /amr/base_link/collisions/{nm} (convexHull, 바깥 법선)")
    ub = upper_boxes(U)
    for b in ub:
        if b["xyz"][2] - b["size"][2] / 2 < SCAN_FREE_Z[1]:
            _fail(f"윗 상자 {b['name']} 가 스캔면 구간 위끝 {SCAN_FREE_Z[1]} 아래로 내려온다")
    man = {"schema": SCHEMA, "key": key, "made_by": "amr_sim_robots/gz/cad_gz_assets.py",
           "generator_sha256": sha256(os.path.realpath(__file__)), "cad_root": cad_root, "cad_root_kind": kind,
           "inputs": {k: {"path": (INPUTS[k] if k in INPUTS else os.path.relpath(files[k], PKG)), "sha256": sha256(p)}
                      for k, p in sorted(files.items())},
           "physics_check": "spec/simple.yaml == fixed usda (base·wheel·caster·drive·solver)",
           "meshes": meshes, "upper_boxes": ub}
    with open(os.path.join(out_dir, "cad_gz.yaml"), "w") as f:
        f.write("# [S7] CAD 파생 (D3: git 에 넣지 않는다). amr_sim_robots/gz/cad_gz_assets.py 가 만들었다. 고치지 말 것.\n")
        yaml.safe_dump(man, f, sort_keys=False, allow_unicode=True)
    return man


def verify(cache_dir, cad_dir=None):
    """캐시 폴더가 지금 입력·생성기와 맞는지 (key 다시 계산) 와 메시 sha. 맞으면 manifest 를 돌려준다."""
    p = os.path.join(cache_dir, "cad_gz.yaml")
    if not os.path.isfile(p):
        _fail(f"{cache_dir} 에 cad_gz.yaml 이 없다")
    man = yaml.safe_load(open(p))
    if man.get("schema") != SCHEMA:
        _fail(f"{p}: schema {man.get('schema')} (기대 {SCHEMA})")
    g = in_git_tree(cache_dir)
    if g:
        _fail(f"캐시 {cache_dir} 가 git 작업 트리 {g} 안이다 (D3)")
    for nm, m in man["meshes"].items():
        f = os.path.join(cache_dir, m["file"])
        if not os.path.isfile(f) or sha256(f) != m["sha256"]:
            _fail(f"{f}: 없거나 sha 가 manifest 와 다르다")
    kind, root = resolve_cad(cad_dir or man.get("cad_root"))
    key = make_key(input_files(root))
    if key != man["key"] or os.path.basename(os.path.normpath(cache_dir)) != key:
        _fail(f"{cache_dir}: key {man['key']} 가 지금 입력·생성기의 key {key} 와 다르다 (CAD·spec·생성기가 바뀌었다)")
    return man


def ensure(cad_dir=None, cache=None):
    kind, root = resolve_cad(cad_dir)
    files = input_files(root)
    key = make_key(files)
    croot = resolve_cache(kind, root, cache)
    final = os.path.join(croot, key)
    if os.path.isdir(final):
        verify(final, root)
        return final
    os.makedirs(croot, exist_ok=True)
    tmp = tempfile.mkdtemp(prefix=f".tmp_{key}_", dir=croot)
    try:
        build(root, os.path.join(tmp, "d"), files, key, kind)
        try:
            os.rename(os.path.join(tmp, "d"), final)
        except OSError:
            if not os.path.isdir(final):    # 다른 프로세스가 먼저 만든 것이 아니면
                raise
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    verify(final, root)
    return final


def resolve(cad_dir=None, cache=None):
    kind, root = resolve_cad(cad_dir)
    key = make_key(input_files(root))
    croot = resolve_cache(kind, root, cache)
    return {"cad_root": root, "cad_root_kind": kind, "cache": os.path.join(croot, key), "key": key,
            "exists": os.path.isdir(os.path.join(croot, key))}


# ------------------------------------------------------------------ launch
def _norm(v):
    return re.sub(r"#.*", "", v or "").strip().lower()


def env_options(env=None):
    env = os.environ if env is None else env
    coll = _norm(env.get("SIM_GZ_CAD_COLLISION")) or "hull"
    band = _norm(env.get("SIM_GZ_CAD_SCANBAND")) or "skin"
    if coll not in ("hull", "box"):
        _fail(f"SIM_GZ_CAD_COLLISION={coll} (hull|box)")
    if band not in ("skin", "band"):
        _fail(f"SIM_GZ_CAD_SCANBAND={band} (skin|band)")
    return coll, band


def launch_xacro(share_dir, env=None):
    """spawn_robot·simulation launch 의 _RobotXacro 가 robot_model=cad 일 때 부른다. xacro 명령의 파일 칸에 들어갈 문자열."""
    env = os.environ if env is None else env
    coll, band = env_options(env)
    d = env.get("SIM_CAD_GZ_DIR")    # 하네스 (launch_multi.sh) 가 미리 만들어 넘긴 캐시
    if d:
        verify(d)
    else:
        d = ensure()
    d = os.path.abspath(d)
    if re.search(r"\s", d):
        _fail(f"캐시 경로에 공백이 있다: {d}")
    return f"{os.path.join(share_dir, 'urdf', 'cad.urdf.xacro')} cad_gz_dir:={d} cad_collision:={coll} cad_scanband:={band}"


# ------------------------------------------------------------------ 자체 시험 (가짜 CAD)
def _fake_cad(root, spec, bad_mass=False):
    rc = os.path.join(root, RC)
    os.makedirs(rc)
    b, w, c, d, s = spec["base"], spec["wheel"], spec["caster"], spec["drive"], spec["solver"]

    def t3(v):
        return "(" + ", ".join(repr(float(x)) for x in v) + ")"

    def t4(v):
        return t3(v)
    n = 8
    ring = [(0.315 * math.cos(2 * math.pi * i / n), 0.315 * math.sin(2 * math.pi * i / n)) for i in range(n)]

    def prism(z0, z1):
        pts = [(x, y, z0) for x, y in ring] + [(x, y, z1) for x, y in ring]
        cnt = [n, n] + [4] * n
        idx = list(range(n - 1, -1, -1)) + list(range(n, 2 * n)) + sum([[i, (i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)], [])
        return (f"int[] faceVertexCounts = {cnt}\n int[] faceVertexIndices = {idx}\n uniform token physics:approximation = \"convexHull\"\n"
                f" point3f[] points = [{', '.join(t3(p) for p in pts)}]\n")
    casters = "".join(f'def Sphere "caster_{k}" (\n prepend apiSchemas = ["PhysicsCollisionAPI"]\n)\n{{\n double radius = {c["radius"]}\n'
                      f' double3 xformOp:translate = {t3([xy[0], xy[1], c["z"]])}\n}}\n' for k, xy in c["xy"].items())
    joints = "".join(f'def PhysicsRevoluteJoint "{sd}_wheel_joint" (\n prepend apiSchemas = []\n)\n{{\n'
                     f' float drive:angular:physics:damping = {d["damping"]}\n float drive:angular:physics:maxForce = {d["max_force"]}\n'
                     f' float drive:angular:physics:stiffness = {d["stiffness"]}\n float physxJoint:jointFriction = {d["joint_friction"]}\n'
                     f' float physxJoint:maxJointVelocity = {d["max_joint_velocity_deg_s"]}\n'
                     f' point3f physics:localPos0 = {t3([0, sg * w["y"], w["z"]])}\n}}\n' for sd, sg in (("left", 1), ("right", -1)))
    wheels = "".join(f'def Xform "{sd}_wheel_link" (\n prepend apiSchemas = []\n)\n{{\n point3f physics:centerOfMass = {t3(w[sd]["com"])}\n'
                     f' float3 physics:diagonalInertia = {t3(w[sd]["diag"])}\n float physics:mass = {w["mass"]}\n'
                     f' quatf physics:principalAxes = {t4(w[sd]["pax_wxyz"])}\n double3 xformOp:translate = {t3([0, sg * w["y"], w["z"]])}\n'
                     f'def Scope "collisions"\n{{\ndef Sphere "wheel" (\n prepend apiSchemas = []\n)\n{{\n double radius = {w["radius"]}\n}}\n}}\n}}\n'
                     for sd, sg in (("left", 1), ("right", -1)))
    mass = b["mass"] + (1.0 if bad_mass else 0.0)
    usda = (f'#usda 1.0\ndef Xform "amr" (\n variants = {{\n }}\n)\n{{\ndef Xform "base_link" (\n prepend apiSchemas = []\n)\n{{\n'
            f' point3f physics:centerOfMass = {t3(b["com"])}\n float3 physics:diagonalInertia = {t3(b["diag"])}\n float physics:mass = {mass}\n'
            f' quatf physics:principalAxes = {t4(b["pax_wxyz"])}\n int physxArticulation:solverPositionIterationCount = {s["position_iterations"]}\n'
            f' int physxArticulation:solverVelocityIterationCount = {s["velocity_iterations"]}\n float physxArticulation:sleepThreshold = {s["sleep_threshold"]}\n'
            f' float physxArticulation:stabilizationThreshold = {s["stabilization_threshold"]}\n'
            f'def Scope "collisions"\n{{\ndef Mesh "hull_lower" (\n prepend apiSchemas = []\n)\n{{\n{prism(0.035, 0.10)}}}\n'
            f'def Mesh "hull_upper" (\n prepend apiSchemas = []\n)\n{{\n{prism(0.30, 0.642)}}}\n'
            f'def Cube "shelf" (\n prepend apiSchemas = []\n)\n{{\n double size = 1\n quatf xformOp:orient = (1, 0, 0, 0)\n'
            f' float3 xformOp:scale = (0.5, 0.4, 0.2)\n double3 xformOp:translate = (0, 0, 0.8)\n}}\n{casters}}}\n}}\n'
            f'def Scope "joints"\n{{\n{joints}}}\n{wheels}}}\n    variantSet "visual" = {{\n}}\n')
    open(os.path.join(rc, "amr_cad_fleet_fixed.usda"), "w").write(usda)
    tri = np.array([[[0.2, -0.1, 0.15], [0.2, 0.1, 0.15], [0.2, 0.0, 0.25]], [[-0.2, -0.1, 0.15], [-0.2, 0.0, 0.25], [-0.2, 0.1, 0.15]]], np.float32)
    np.save(os.path.join(rc, "scanband_gz_skin_tris.npy"), tri)
    np.save(os.path.join(rc, "scanband_gz_tris.npy"), np.concatenate([tri, tri + np.float32(0.001)]))
    json.dump({"contact_prisms": {"hull_lower": {"z": [0.035, 0.1]}, "hull_upper": {"z": [0.3, 0.642]}}},
              open(os.path.join(rc, "build_report.json"), "w"))


def selftest():
    spec = yaml.safe_load(open(SPEC_DEFAULT))
    res = []

    def ok(cond, name):
        res.append(("PASS" if cond else "FAIL", name))

    def raises(fn, needle, name):
        try:
            fn()
            ok(False, f"{name} (오류가 나야 함)")
        except CadGzError as e:
            ok(needle in str(e), f"{name}: {str(e)[:110]}")

    keep = {k: os.environ.get(k) for k in ("SIM_CAD_DIR", "SIM_CAD_GZ_CACHE", "SIM_CAD_GZ_DIR", "SIM_PRIV_DIR", "SIM_RUNS")}
    t = tempfile.mkdtemp(prefix="cad_gz_selftest_")
    try:
        for k in keep:
            os.environ.pop(k, None)
        cad, cache = os.path.join(t, "cad"), os.path.join(t, "cache")
        _fake_cad(cad, spec)
        d = ensure(cad, cache)
        man = yaml.safe_load(open(os.path.join(d, "cad_gz.yaml")))
        ok(os.path.basename(d) == man["key"] and len(man["key"]) == 16, "캐시 폴더 이름 = key (16)")
        ok(man["meshes"]["scanband_skin"]["triangles"] == 4 and man["meshes"]["scanband_band"]["triangles"] == 8, "scanband 양면 (2→4, 4→8)")
        hl = read_stl(os.path.join(d, man["meshes"]["hull_lower"]["file"]))
        ok(len(hl) == 2 * 6 + 8 * 2, f"hull_lower 삼각형 {len(hl)} (팔각 프리즘 28)")
        cen = hl.reshape(-1, 3).mean(0)
        nrm = np.cross(hl[:, 1] - hl[:, 0], hl[:, 2] - hl[:, 0])
        ok(bool(np.all(np.einsum("ij,ij->i", nrm, hl.mean(1) - cen) > 0)), "hull 법선 모두 바깥")
        ok(man["upper_boxes"] == [{"name": "shelf", "xyz": [0.0, 0.0, 0.8], "size": [0.5, 0.4, 0.2]}], "윗 상자 숫자")
        st = os.stat(os.path.join(d, "cad_gz.yaml")).st_mtime_ns
        ok(ensure(cad, cache) == d and os.stat(os.path.join(d, "cad_gz.yaml")).st_mtime_ns == st, "같은 입력이면 다시 안 만든다")
        ok(not [x for x in os.listdir(cache) if x.startswith(".tmp_")], "임시 폴더 남지 않음")
        r = resolve(cad, cache)
        ok(r["key"] == man["key"] and r["exists"], "resolve 는 key 만 계산 (쓰지 않음)")
        s = launch_xacro("/share/amr_sim_robots", {"SIM_CAD_GZ_DIR": d, "SIM_GZ_CAD_COLLISION": "box"})
        ok(s == f"/share/amr_sim_robots/urdf/cad.urdf.xacro cad_gz_dir:={d} cad_collision:=box cad_scanband:=skin", "launch_xacro 문자열")
        raises(lambda: launch_xacro("/s", {"SIM_CAD_GZ_DIR": d, "SIM_GZ_CAD_SCANBAND": "hires"}), "SIM_GZ_CAD_SCANBAND", "잘못된 scanband 값 거부")
        raises(lambda: launch_xacro("/s", {"SIM_CAD_GZ_DIR": d, "SIM_GZ_CAD_COLLISION": "mesh"}), "SIM_GZ_CAD_COLLISION", "잘못된 collision 값 거부")
        # 메시를 바꾸면 verify 실패
        mf = os.path.join(d, man["meshes"]["scanband_skin"]["file"])
        os.chmod(mf, 0o644)
        open(mf, "ab").write(b"x")
        raises(lambda: verify(d, cad), "sha", "메시가 바뀌면 verify 실패")
        shutil.rmtree(d)
        # CAD 가 바뀌면 key 가 바뀐다
        k0 = man["key"]
        open(os.path.join(cad, INPUTS["build_report"]), "a").write(" ")
        ok(resolve(cad, cache)["key"] != k0, "입력이 바뀌면 key 가 바뀐다")
        # 거부 규칙
        raises(lambda: resolve_cad(os.path.join(t, "none")), "가 없다", "없는 --cad-dir 는 멈춤")
        os.environ["SIM_CAD_DIR"] = os.path.join(t, "none")
        raises(lambda: resolve_cad(), "SIM_CAD_DIR", "없는 SIM_CAD_DIR 는 멈춤 (다음 후보로 넘어가지 않음)")
        os.environ.pop("SIM_CAD_DIR")
        g = os.path.join(t, "gitrepo")
        os.makedirs(os.path.join(g, ".git"))
        raises(lambda: ensure(cad, os.path.join(g, "cache")), "git 작업 트리", "git 안 캐시 거부")
        bad = os.path.join(t, "badcad")
        _fake_cad(bad, spec, bad_mass=True)
        raises(lambda: ensure(bad, cache), "base.mass", "물리값이 spec 과 다르면 멈춤")
        emp = os.path.join(t, "empty_cad")
        os.makedirs(os.path.join(emp, RC))
        raises(lambda: resolve_cad(emp), "입력이 없다", "입력 파일이 빠지면 멈춤")
    finally:
        for k, v in keep.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        shutil.rmtree(t, ignore_errors=True)
    for r, n in res:
        print(r, n)
    nf = sum(r == "FAIL" for r, _ in res)
    print(f"selftest {len(res) - nf}/{len(res)} PASS")
    return 1 if nf else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", choices=("ensure", "resolve", "verify"))
    ap.add_argument("path", nargs="?", help="verify: 캐시 폴더")
    ap.add_argument("--cad-dir")
    ap.add_argument("--cache")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args(argv)
    try:
        if a.selftest:
            return selftest()
        if a.cmd == "ensure":
            print(ensure(a.cad_dir, a.cache))
        elif a.cmd == "resolve":
            r = resolve(a.cad_dir, a.cache)
            print(" ".join(f"{k}={v}" for k, v in r.items()))
        elif a.cmd == "verify":
            if not a.path:
                ap.error("verify <캐시 폴더>")
            m = verify(a.path, a.cad_dir)
            ms = ",".join(f"{k}:{v['triangles']}" for k, v in m["meshes"].items())
            print(f"OK key={m['key']} meshes={ms} upper_boxes={len(m['upper_boxes'])}")
        else:
            ap.error("ensure|resolve|verify|--selftest")
    except CadGzError as e:
        print(e, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
