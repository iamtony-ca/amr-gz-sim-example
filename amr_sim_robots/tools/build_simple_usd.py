#!/usr/bin/env python3
"""[S6 c6] 점검용: spec 으로 B 를 usda 로 만들고 (isaac/simple_usd.py, run_fleet 과 같은 코드) A (CAD fleet fixed usda) 와 물리 속성을 대조한다.

  컨테이너: source isaac/tools/pxr_env.sh; $PXR_PY amr_sim_robots/tools/build_simple_usd.py [--out DIR] [--cad-usda <A fixed usda>]
출력: <out>/simple_b.usda (git 에 넣지 않음; 기본 $SIM_RUNS/tools/build_simple_usd 또는 PRIV s6/static), 표준 출력 PASS/FAIL 줄.
대조: 같은 이름 prim 의 MassAPI·PhysxArticulation·RigidBody·관절 drive/축/위치·바퀴·캐스터 구 반지름·위치가 같아야 한다.
  A 에만 있는 것 (hull_*, 상부 상자 6, scanband 메시, visual variant) 과 B 에만 있는 것 (contact_*, scanband/*) 은 목록만 적는다.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(PKG, "isaac"))   # pxr 경로 덧붙이기보다 먼저 (sys.path 가 바뀌면 이름공간 패키지 경로가 다시 계산된다)
import simple_usd  # noqa: E402

if os.environ.get("ISF_PXR_EXTRA"):  # plain python (isaac/tools/pxr_env.sh): PhysxSchema 은 다른 확장에 있다
    import pxr
    pxr.__path__.append(os.path.join(os.environ["ISF_PXR_EXTRA"], "pxr"))
from pxr import Usd, UsdGeom  # noqa: E402

SR = os.path.normpath(os.path.join(PKG, ".."))
_W = SR.split("/v2_ws/src/")[0] if "/v2_ws/src/" in SR else (SR.split("/sim_ws/")[0] if "/sim_ws/" in SR else "")
PRIV = os.environ.get("SIM_PRIV_DIR") or os.path.join(_W, "v2_ws/src/amr_sim_private")
CAD = os.environ.get("SIM_CAD_DIR") or PRIV
ap = argparse.ArgumentParser()
ap.add_argument("--spec", default=os.path.join(PKG, "spec", "simple.yaml"))
ap.add_argument("--out", default=os.path.join(os.environ["SIM_RUNS"], "tools", "build_simple_usd") if os.environ.get("SIM_RUNS")
                else os.path.join(PRIV, "history/measure_layout/s6/static"))
ap.add_argument("--cad-usda", default=os.path.join(CAD, "isaac/assets/robot_cad/amr_cad_fleet_fixed.usda"))
a = ap.parse_args()
if os.path.realpath(a.out).startswith(os.path.realpath(SR) + os.sep):
    sys.exit(f"출력이 SR (git) 안이다: {a.out}")
os.makedirs(a.out, exist_ok=True)
spec = simple_usd.load_spec(a.spec)
path = os.path.join(a.out, "simple_b.usda")
if os.path.exists(path):
    os.remove(path)
st = Usd.Stage.CreateNew(path)
st.SetMetadata("metersPerUnit", 1.0)
st.SetMetadata("kilogramsPerUnit", 1.0)
st.SetMetadata("upAxis", "Z")
root = UsdGeom.Xform.Define(st, "/amr")
st.SetDefaultPrim(root.GetPrim())
simple_usd.build(st, "/amr", spec)
st.GetRootLayer().Save()
print(f"wrote {path}")

A = Usd.Stage.Open(a.cad_usda)
pa = {str(p.GetPath()) for p in A.Traverse()}
pb = {str(p.GetPath()) for p in st.Traverse()}
nf = 0
PHYS = ("physics:", "physxArticulation:", "physxJoint:", "drive:", "radius", "xformOp:translate")
for p in sorted(pa & pb):
    ap_, bp_ = A.GetPrimAtPath(p), st.GetPrimAtPath(p)
    names = sorted({x.GetName() for x in ap_.GetAttributes()} | {x.GetName() for x in bp_.GetAttributes()})
    diffs = []
    for n in names:
        if not n.startswith(PHYS):
            continue
        va = ap_.GetAttribute(n).Get() if ap_.HasAttribute(n) else None
        vb = bp_.GetAttribute(n).Get() if bp_.HasAttribute(n) else None
        same = va == vb
        if not same and va is not None and vb is not None:
            try:
                same = max(abs(float(x) - float(y)) for x, y in zip(list(va) if hasattr(va, "__len__") else [va],
                                                                      list(vb) if hasattr(vb, "__len__") else [vb])) <= 1e-6
            except Exception:
                same = str(va) == str(vb)
        if not same:
            diffs.append(f"{n}: A {va} B {vb}")
    apis_a, apis_b = sorted(ap_.GetAppliedSchemas()), sorted(bp_.GetAppliedSchemas())
    if apis_a != apis_b:
        diffs.append(f"apiSchemas A {apis_a} B {apis_b}")
    if ap_.GetTypeName() != bp_.GetTypeName():
        diffs.append(f"type A {ap_.GetTypeName()} B {bp_.GetTypeName()}")
    exp = p.endswith("/base_link/scanband")   # 예상 차이: A = CAD 메시 하나 (sdf), B = 프리미티브 7 개를 담은 Scope (D5)
    nf += bool(diffs) and not exp
    print(("EXPECTED_DIFF " if exp and diffs else "FAIL " if diffs else "PASS ") + p + (": " + "; ".join(diffs) if diffs else ""))
onlya = sorted(x for x in pa - pb if "/visuals" not in x)
print("ONLY_A " + " ".join(onlya))
print("ONLY_B " + " ".join(sorted(pb - pa)))
print(f"RESULT {'FAIL' if nf else 'PASS'} fail={nf} common={len(pa & pb)}")
sys.exit(1 if nf else 0)
