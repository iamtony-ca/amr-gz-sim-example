"""[S6 c6] B (simple) 로봇을 spec/simple.yaml 에서 USD 프리미티브로 만든다 (pxr 만, Kit 없이도 됨). CAD 메시·USD 를 읽지 않는다.

  isaac/run_fleet.py --robot-model simple 과 tools/build_simple_usd.py (점검용 usda) 가 같이 쓴다.
  prim 이름·관절·drive·솔버·질량은 A (CAD fleet USD, isaac/tools/build_cad_fleet_robot.py 의 body/sphere/revolute/set_mass 와 같은 꼴):
    <root>/base_link                RigidBody + ArticulationRoot + PhysxArticulation (솔버 = spec solver), MassAPI = spec base
      collisions/contact_{lower,upper}  Cube (접촉, D5 상자 ±0.315)        collisions/caster_{fl,fr,bl,br}  Sphere (접촉)
      scanband/{shell_lower,core_mid,core_back,core_front,shell_upper} Cube, scanband/{housing_f,housing_b} Cylinder
                                      → 부르는 쪽이 lidar-only 충돌 그룹에 넣는다 (접촉 없음, 레이캐스트만)
      imu_link                        Xform
    <root>/{left,right}_wheel_link  RigidBody + MassAPI = spec wheel, collisions/wheel Sphere
    <root>/joints/{left,right}_wheel_joint  Revolute Y, drive = spec drive
  모든 충돌체는 purpose guide + invisible (A 와 같다). 단위 m·kg.
"""
import json
import os
import subprocess


def load_spec(path):
    """yaml 로 읽는다. Kit python 에는 yaml 이 없어서 그때는 컨테이너 시스템 python3 (python3-yaml) 로 JSON 변환만 시킨다."""
    try:
        import yaml
        return yaml.safe_load(open(path))
    except ImportError:
        out = subprocess.run(["/usr/bin/python3", "-I", "-c",
                              "import json, sys, yaml; print(json.dumps(yaml.safe_load(open(sys.argv[1]))))", path],
                             check=True, capture_output=True, text=True, env={"PATH": "/usr/bin:/bin"}).stdout
        return json.loads(out)


def find_spec(here):
    """spec 경로: SIM_ROBOT_SPEC → <here>/../src/amr-gz-sim-example/amr_sim_robots/spec/simple.yaml (SW 배포)
    → <here>/../amr_sim_robots/spec/simple.yaml (SR). here = run_fleet.py 폴더 (SW/isaac 또는 SR/isaac)."""
    env = os.environ.get("SIM_ROBOT_SPEC")
    if env:
        return env
    for cand in (os.path.join(here, "..", "src", "amr-gz-sim-example", "amr_sim_robots", "spec", "simple.yaml"),
                 os.path.join(here, "..", "amr_sim_robots", "spec", "simple.yaml")):
        if os.path.isfile(cand):
            return os.path.normpath(cand)
    return None


def _guide(prim, UsdGeom):
    UsdGeom.Imageable(prim).CreatePurposeAttr("guide")
    UsdGeom.Imageable(prim).CreateVisibilityAttr("invisible")


def _set_mass(prim, mass, com, diag, pax, Gf, UsdPhysics):
    m = UsdPhysics.MassAPI.Apply(prim)
    m.CreateMassAttr(float(mass))
    m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in diag]))
    w, x, y, z = pax
    m.CreatePrincipalAxesAttr(Gf.Quatf(float(w), float(x), float(y), float(z)))


def _body(stage, path, pos, Gf, UsdGeom, UsdPhysics):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
    x.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    return x.GetPrim()


def _range_cube(stage, path, b, Gf, UsdGeom, UsdPhysics):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c)
    xf.AddTranslateOp().Set(Gf.Vec3d((b["x"][0] + b["x"][1]) / 2, (b["y"][0] + b["y"][1]) / 2, (b["z"][0] + b["z"][1]) / 2))
    xf.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    xf.AddScaleOp().Set(Gf.Vec3f(b["x"][1] - b["x"][0], b["y"][1] - b["y"][0], b["z"][1] - b["z"][0]))
    _guide(c.GetPrim(), UsdGeom)
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def _sphere(stage, path, pos, r, Gf, UsdGeom, UsdPhysics):
    s = UsdGeom.Sphere.Define(stage, path)
    s.CreateRadiusAttr(float(r))
    UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
    _guide(s.GetPrim(), UsdGeom)
    UsdPhysics.CollisionAPI.Apply(s.GetPrim())
    return s


def build(stage, root, spec):
    """root (이미 정의된 Xform 경로, 예 /World/r1 또는 /amr) 아래에 B 를 만든다. 반환: dict (base, scanband, wheels, casters 경로)."""
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
    S = spec
    base = _body(stage, f"{root}/base_link", (0, 0, 0), Gf, UsdGeom, UsdPhysics)
    UsdPhysics.ArticulationRootAPI.Apply(base)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(base)
    pa.CreateEnabledSelfCollisionsAttr(bool(S["solver"]["self_collisions"]))
    pa.CreateSolverPositionIterationCountAttr(int(S["solver"]["position_iterations"]))
    pa.CreateSolverVelocityIterationCountAttr(int(S["solver"]["velocity_iterations"]))
    pa.CreateSleepThresholdAttr(float(S["solver"]["sleep_threshold"]))
    pa.CreateStabilizationThresholdAttr(float(S["solver"]["stabilization_threshold"]))
    b = S["base"]
    _set_mass(base, b["mass"], b["com"], b["diag"], b["pax_wxyz"], Gf, UsdPhysics)
    UsdGeom.Scope.Define(stage, f"{root}/base_link/collisions")
    for name, bx in S["contact"]["boxes"].items():
        _range_cube(stage, f"{root}/base_link/collisions/{name}", bx, Gf, UsdGeom, UsdPhysics)
    casters = []
    for cn, (cx, cy) in S["caster"]["xy"].items():
        p = f"{root}/base_link/collisions/caster_{cn}"
        _sphere(stage, p, (cx, cy, S["caster"]["z"]), S["caster"]["radius"], Gf, UsdGeom, UsdPhysics)
        casters.append(p)
    sb = f"{root}/base_link/scanband"
    UsdGeom.Scope.Define(stage, sb)
    for name, bx in S["scanband"]["boxes"].items():
        _range_cube(stage, f"{sb}/{name}", bx, Gf, UsdGeom, UsdPhysics)
    for name, c in S["scanband"]["cylinders"].items():
        cy_ = UsdGeom.Cylinder.Define(stage, f"{sb}/{name}")
        cy_.CreateAxisAttr("Z")
        cy_.CreateRadiusAttr(float(c["radius"]))
        cy_.CreateHeightAttr(float(c["z"][1] - c["z"][0]))
        UsdGeom.Xformable(cy_).AddTranslateOp().Set(Gf.Vec3d(c["xy"][0], c["xy"][1], (c["z"][0] + c["z"][1]) / 2))
        _guide(cy_.GetPrim(), UsdGeom)
        UsdPhysics.CollisionAPI.Apply(cy_.GetPrim())
    UsdGeom.Xform.Define(stage, f"{root}/base_link/imu_link")
    UsdGeom.Scope.Define(stage, f"{root}/joints")
    W, D = S["wheel"], S["drive"]
    wheels = []
    for side, sign in (("left", 1.0), ("right", -1.0)):
        pos = (0.0, sign * W["y"], W["z"])
        wp = _body(stage, f"{root}/{side}_wheel_link", pos, Gf, UsdGeom, UsdPhysics)
        ws = W[side]
        _set_mass(wp, W["mass"], ws["com"], ws["diag"], ws["pax_wxyz"], Gf, UsdPhysics)
        UsdGeom.Scope.Define(stage, f"{root}/{side}_wheel_link/collisions")
        _sphere(stage, f"{root}/{side}_wheel_link/collisions/wheel", (0, 0, 0), W["radius"], Gf, UsdGeom, UsdPhysics)
        j = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/joints/{side}_wheel_joint")
        j.CreateAxisAttr("Y")
        j.CreateBody0Rel().SetTargets([f"{root}/base_link"])
        j.CreateBody1Rel().SetTargets([f"{root}/{side}_wheel_link"])
        j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos]))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(float(D["stiffness"]))
        d.CreateDampingAttr(float(D["damping"]))
        d.CreateTargetVelocityAttr(0.0)
        d.CreateMaxForceAttr(float(D["max_force"]))
        pj = PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        pj.CreateJointFrictionAttr(float(D["joint_friction"]))
        pj.CreateMaxJointVelocityAttr(float(D["max_joint_velocity_deg_s"]))
        wheels.append(f"{root}/{side}_wheel_link/collisions/wheel")
    return {"base": f"{root}/base_link", "scanband": sb, "wheels": wheels, "casters": casters}


def lidar_mounts(spec):
    """(tag, link, topic, xyz, rpy) — run_fleet LIDARS 와 같은 꼴 (대조용)."""
    return [("f", spec["lidars"]["front"]["link"], spec["lidars"]["front"]["topic"], tuple(spec["lidars"]["front"]["xyz"]),
             tuple(spec["lidars"]["front"]["rpy"])),
            ("b", spec["lidars"]["back"]["link"], spec["lidars"]["back"]["topic"], tuple(spec["lidars"]["back"]["xyz"]),
             tuple(spec["lidars"]["back"]["rpy"]))]


def wheel_sep(spec):
    return 2.0 * float(spec["wheel"]["y"])

