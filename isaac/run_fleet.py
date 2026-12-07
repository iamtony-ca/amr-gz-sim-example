"""Isaac Sim 6.2 headless fleet simulator: replaces gz sim (world + DiffDrive + gpu_lidar + bridges) for the field AMMR stack.

One Kit process, one stage:
  * world  : static box walls parsed from the gz world SDF (default net_grid34.sdf, read-only), ground plane;
             world frame == gz world frame, map = world - map_offset (grid34: offset 0 0).
  * robots : usd/mobile_robot_gz (URDF importer output of the harness xacro), one per --robot MID:X:Y:YAW_DEG.
  * per robot an OmniGraph with its OWN ROS2Context (domain = robots.json domain, or --domain-base + index):
      pub  /clock (100 Hz), /odom + /tf odom->base_footprint (30 Hz; --no-odom-tf: /odom only), /joint_states (30 Hz),
           /f_scan /b_scan LaserScan (12.5 Hz, frames front_laser_link/back_laser_link), /imu (50 Hz, imu_link),
           /model/r<MID>/pose TFMessage (30 Hz, world pose, child_frame_id r<MID>)
      sub  /cmd_vel geometry_msgs/Twist (hold last) -> gz DiffDrive SpeedLimiter (python, same signed accel limits)
           -> wheel velocity targets for all robots in one batched tensor call
  * physics 100 Hz, one physics step per app update, wall-clock paced with sleep (RTF ~1, no busy loop);
    SimulationApp limit_cpu_threads 4 (idle Kit/PhysX workers spin; 16 threads costs ~2x CPU for the same RTF).
  * fidelity fixes vs a plain import (README.md): sphere wheel colliders (convex cylinders slipped 5-25 %), caster
    collision r 0.047, PhysX "min" friction combine, lidar fov/yaw offset -> 541 rays exactly -2.31..+2.31 rad,
    scan-plane skirt (0.43 m) so other robots' collision-based lidars see this robot, Fabric on.
  * side channels for the harness: --pose-log (poses.log format of pose_logger.py, map coords, 2 Hz),
    --pose-jsonl (all robots, sim+wall time), --box-dir (box_req_*.json -> static box, <req>.done).
  * prints RTF + process CPU every --report-sec wall seconds; --stats-out JSON at exit.

Robot / scan modes (defaults reproduce the legacy runs exactly; docs/CAD_MODE.md):
  --robot-model gz   (default) URDF-importer robot of the gz harness xacro (usd/mobile_robot_gz), wheels r .085 sep .445
  --robot-model cad  CAD robot (assets/robot_cad/amr_cad_fleet_<rockers>.usda from the prev_sim CAD asset):
                     wheels r .0675 sep .526, casters r .0375 at (+-.187,+-.187), 223.96 kg, CAD visual LOD, and the
                     exact CAD triangles of z .10-.30 as a lidar-only collider (collision group that collides with nothing)
  --robot-model simple [S6] B robot built from primitives (amr_sim_robots/spec/simple.yaml, no CAD mesh/USD): same masses,
                     wheels, casters, drive and solver as cad; contact = boxes +-0.315 (z .035-.10, .30-.642); what other robots'
                     lidars see = core boxes (lidar-corner notches) + housing cylinders r .038 in a lidar-only collision group
  --scan a           (default) both lidars 541 beams +-2.31 rad 12.5 Hz (gz baseline)
  --scan b           nanoScan3 estimate (prev_sim): front 1551 +-2.30, back 1571 +-2.33, 30 Hz at physics 100 Hz
  --scan b120        same, physics/app 120 Hz (30 Hz = exactly 4 steps; /clock 120 Hz, imu 60 Hz)
  --lidar physx      (default) PhysX range-sensor lidar (collision geometry: CAD scan band / legacy skirt)
  --lidar rtx        RTX OmniLidar, prev_sim nanoScan3 SOLID_STATE profiles (isaac/assets/sensors), sees the CAD visual
                     meshes; cad only, <= 3 robots. scan a = 25 Hz sensor + helper frameSkipCount 1 = 12.5 Hz, scan b = 30 Hz.
                     Fixes applied at run time: fire times spread over the period, minDistBetweenEchosM 0.01, GAUSSIAN_BEAM,
                     LaserScan increment span/(N-1) (docs/CAD_MODE.md 10)
  --odom-2d          [S5b] /odom + /tf odom->base_footprint = truth x, y, yaw only (z, roll, pitch, twist z parts 0);
                     default off = IsaacComputeOdometry (full 3D chassis pose). Not with --odom wheel (already 2D)
  --no-odom-tf       [F29 11-23] no /tf odom->base_footprint (PubTf node not created); cartographer publishes odom->base_link
                     (harness SIM_CARTO_TF=field, field lua). Default off = legacy graph
  --odom-child-frame base_footprint (default) | base_link: /odom child_frame_id (field roboteq base_frame = base_link)

Run inside isaac-sim-620 through run_fleet.sh (sets RMW=cyclonedds + field CYCLONEDDS_URI, ROS_DOMAIN_ID=199):
  ./run_fleet.sh --robot 1:-15.5:0.4:180 --robot 2:-13.4:1.55:-90 --domain-base 150 --duration 60
Stop with SIGINT/SIGTERM (kill <pid>); the loop exits and Kit is closed.
"""

import argparse
import datetime
import glob
import json
import math
import os
import resource
import signal
import sys
import time
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))


def _sim_pkg_dir():
    """[S4 11-18] mobile_robot_gz_sim folder, only for the --world-sdf default (the harness always passes --world-sdf).
    SIM_PKG_DIR env -> SW deploy (HERE = SW/isaac: ../src/amr-gz-sim-example/mobile_robot_gz_sim)
    -> SR checkout (HERE = SR/isaac: ../mobile_robot_gz_sim) -> None (then --world-sdf is required)."""
    env = os.environ.get("SIM_PKG_DIR")
    if env:
        return env
    for cand in (os.path.join(HERE, "..", "src", "amr-gz-sim-example", "mobile_robot_gz_sim"),
                 os.path.join(HERE, "..", "mobile_robot_gz_sim")):
        if os.path.isdir(os.path.join(cand, "worlds")):
            return os.path.normpath(cand)
    return None


V2 = _sim_pkg_dir()

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--robot", action="append", default=[], metavar="MID:X:Y:YAW[:DOMAIN]",
                help="spawn robot r<MID> at world x,y (m), yaw (deg, like the harness plans); optional explicit domain")
ap.add_argument("--robots-json", default=None, help="harness robots.json (gen_robot_cfg.py): uses mid/x/y/yaw/domain")
ap.add_argument("--domain-base", type=int, default=150, help="domain of the i-th --robot = base + i (i from 0)")
ap.add_argument("--yaw-rad", action="store_true", help="YAW in --robot is radians")
ap.add_argument("--world-sdf", default=os.path.join(V2, "worlds", "net_grid34.sdf") if V2 else None, required=V2 is None,
                help="default <SIM_PKG_DIR or the SW/SR mobile_robot_gz_sim>/worlds/net_grid34.sdf")
ap.add_argument("--map-offset", nargs=2, type=float, default=(0.0, 0.0), help="world = map + offset (grid34: 0 0)")
ap.add_argument("--physics-hz", type=float, default=None, help="default 100 (120 with --scan b120)")
ap.add_argument("--duration", type=float, default=0.0, help="wall seconds, 0 = until SIGINT/SIGTERM")
ap.add_argument("--odom-hz", type=float, default=30.0, help="odom/tf/joint_states/model pose rate (sim time)")
ap.add_argument("--imu-hz", type=float, default=50.0, help="0 disables /imu (only cartographer uses it)")
ap.add_argument("--no-joint-states", action="store_true")
ap.add_argument("--no-model-pose", action="store_true")
ap.add_argument("--cmd-topic", default="cmd_vel", help="cmd_vel_plc when SIM_SAFETY_PLC=emu")
ap.add_argument("--lidar-hz", type=float, default=None, help="default from --scan (a 12.5, b 30)")
ap.add_argument("--lidar-samples", type=int, default=None, help="both lidars; default from --scan (a 541, b 1551/1571)")
ap.add_argument("--lidar-half-fov", type=float, default=None, help="rad (gz min/max_angle); default from --scan (a 2.31, b 2.30/2.33)")
ap.add_argument("--lidar-min", type=float, default=0.10)
ap.add_argument("--lidar-max", type=float, default=20.0)
ap.add_argument("--no-lidar", action="store_true")
ap.add_argument("--lidar-yaw-offset", type=float, default=None,
                help="deg; default +res/2 so 541 rays span exactly -2.31..+2.31 (PhysX lidar starts at -fov/2)")
ap.add_argument("--skirt", choices=["inner", "full", "none"], default=None,
                help="scan-plane collider so OTHER robots' (collision-based) lidars see this robot; see README. "
                     "Default inner for gz, none for cad (cad uses the exact CAD scan band instead)")
ap.add_argument("--wheel-sep", type=float, default=None,
                help="separation used to turn (v,w) into wheel speeds. gz used 0.41 to cancel its ~8%% scrub so the true "
                     "rotation equals the command; Isaac sphere wheels do not scrub -> geometric 0.445 gives the same. "
                     "Default 0.445 (gz) / 0.526 (cad)")
ap.add_argument("--wheel-collider", choices=["cylinder", "sphere"], default="sphere",
                help="gz model only: sphere = r 0.085 ball at the wheel centre instead of the (convex-approximated) cylinder "
                     "(the cad model always has sphere wheels r 0.0675)")
ap.add_argument("--caster-r", type=float, default=None, help="caster collision radius, centre height unchanged "
                "(default gz 0.047 (gz 0.05, see README), cad 0.0375 = CAD)")
ap.add_argument("--body-half", type=float, default=None,
                help="[O45 12-07] contact body half width (m, 0.30-0.34; measured robot 0.32). cad: hull_lower/upper prism x,y "
                     "scaled by value/0.315; simple: contact boxes x,y = +-value. The lidar-visible scan band is unchanged. "
                     "Default (unset) = the asset/spec value (+-0.315). Not for the gz (legacy) model")
ap.add_argument("--robot-model", choices=["gz", "cad", "simple"], default="gz",
                help="gz = legacy harness robot, cad = CAD robot, simple = [S6] B robot from amr_sim_robots/spec/simple.yaml")
ap.add_argument("--scan", choices=["a", "b", "b120"], default="a", help="lidar pattern/rate preset (see top)")
ap.add_argument("--cad-rockers", choices=["fixed", "passive"], default="fixed",
                help="cad: rockers merged into the base (fixed) or passive +-2 deg revolute joints (CAD asset)")
ap.add_argument("--cad-visual", choices=["gz", "hires", "none"], default=None,
                help="cad: visual LOD variant. none (default with --lidar physx): the PhysX lidar does not need visuals and "
                     "the gz LOD costs ~+40 %% of a core for 3 robots (logs/verify_cpu_cad_n3 vs cadnovis_n3); "
                     "gz (default with --lidar rtx: the RTX lidar sees the visual meshes) for viewing / RTX")
ap.add_argument("--cad-scanband", choices=["sdf", "follower", "none"], default=None,
                help="cad: how the exact CAD scan band (z .10-.30) is put into the PhysX scene for OTHER robots' lidars: "
                     "sdf = on the base_link body (SDF triangle mesh, contacts filtered); follower = separate kinematic body "
                     "moved every step (tensor API); none = invisible to lidars. Default sdf (physx), none (rtx: the RTX "
                     "lidar sees the visual meshes, the band is not needed)")
ap.add_argument("--odom", choices=["truth", "wheel"], default="truth",
                help="truth = IsaacComputeOdometry of base_link (legacy); wheel = integrate the wheel joint velocities "
                     "(r*(wl+wr)/2, r*(wr-wl)/wheel_sep) like gz DiffDrive / the field RoboteQ driver")
ap.add_argument("--odom-2d", action="store_true",
                help="[S5b] truth odom flattened to 2D: x, y, yaw of the base root (relative to the first pose, like "
                     "IsaacComputeOdometry) with z = roll = pitch = 0 and twist (vx, vy, 0) / (0, 0, wz) in the body frame, "
                     "fed to PubOdom / PubTf from python (no IsaacComputeOdometry node). Not with --odom wheel (already 2D)")
ap.add_argument("--no-odom-tf", action="store_true",
                help="[F29 11-23] do not publish /tf odom->base_footprint (cartographer provides odom->base_link; "
                     "SIM_CARTO_TF=field). /odom is still published")
ap.add_argument("--odom-child-frame", choices=["base_footprint", "base_link"], default="base_footprint",
                help="[F29 11-23] /odom child_frame_id (default base_footprint = legacy; base_link = field roboteq base_frame, "
                     "used with --no-odom-tf)")
ap.add_argument("--lidar", choices=["physx", "rtx"], default="physx",
                help="physx (default, legacy) = PhysX range-sensor lidar on collision geometry; rtx = RTX OmniLidar "
                     "(nanoScan3 SOLID_STATE profile, isaac/assets/sensors) on the rendered CAD visual meshes, 1-3 robots "
                     "(--robot-model cad only; docs/CAD_MODE.md 10)")
ap.add_argument("--rtx-hz", type=int, default=None,
                help="rtx: sensor tickRate = scanRateBaseHz (uint). Default scan a 25 (published 12.5 Hz, see --rtx-skip), "
                     "b 30, b120 30")
ap.add_argument("--rtx-skip", type=int, default=None,
                help="rtx: ROS2RtxLidarHelper frameSkipCount (deprecated in 6.2 but working): publish every (skip+1)-th "
                     "sensor frame. Default scan a 1 (25 Hz -> 12.5 Hz), b 0")
ap.add_argument("--rtx-profile", default=None,
                help="rtx: profile .usda for BOTH lidars (default scan a nanoScan3_a541, b front/back nanoScan3_front/back)")
ap.add_argument("--rtx-max-robots", type=int, default=3, help="rtx: refuse more robots than this (0 = no limit)")
ap.add_argument("--rtx-fire", choices=["profile", "spread"], default="spread",
                help="rtx: emitter fireTimeNs = profile (nanoScan3 13.9 us spacing) or spread uniformly over one scan period")
ap.add_argument("--rtx-accumulate", type=int, choices=[0, 1], default=1, help="rtx: omni:sensor:Core:accumulateOutputs")
ap.add_argument("--rtx-header-fix", type=int, choices=[0, 1], default=1,
                help="rtx: 1 = in this process, wrap ROS2RtxLidarHelper._read_laser_scan_metadata so a SOLID_STATE profile "
                     "with N beams gets angle_increment = span/(N-1) (6.2 uses span/N: last beam 0.0086 rad off for scan a)")
ap.add_argument("--rtx-pointcloud", action="store_true",
                help="rtx debug: also publish each lidar as PointCloud2 on <f|b>_scan_points (second helper, type point_cloud)")
ap.add_argument("--rtx-attr", action="append", default=[], metavar="NAME=VALUE",
                help="rtx: extra override of an omni:sensor:Core:<NAME> attribute on both lidar prims (type of the profile "
                     "attribute), e.g. minDistBetweenEchosM=0.01 (repeatable; applied after the defaults)")
ap.add_argument("--report-sec", type=float, default=10.0)
ap.add_argument("--pose-log", default=None, help="poses.log (HH:MM:SS.mmm r<mid> x y yaw_deg, map coords)")
ap.add_argument("--pose-log-hz", type=float, default=2.0)
ap.add_argument("--pose-jsonl", default=None, help="JSON lines {wall, sim, poses:{rN:[x,y,yaw_deg]}} (map coords)")
ap.add_argument("--box-dir", default=None, help="poll <dir>/box_req_*.json (relay box_add/box_remove)")
ap.add_argument("--stats-out", default=None)
ap.add_argument("--threads", type=int, default=4,
                help="SimulationApp limit_cpu_threads. Idle worker threads spin: n1 2/4/8/16 thr = 86/105/147/234 %% of a core, "
                     "n20 = 188/271/446/752 %% (RTF ~1 for 2-8), see logs/tscan_*")
ap.add_argument("--dump-stage", default=None, help="export the composed stage to this .usda after setup")
args, _unknown = ap.parse_known_args()
if args.odom_2d and args.odom == "wheel":  # [S5b] wheel odom is already 2D (wheel_odom()); keep the check matrix small
    ap.error("--odom-2d is for the truth odom only (--odom wheel is already 2D)")
PY_ODOM = args.odom == "wheel" or args.odom_2d  # python feeds PubOdom/PubTf (wheel_odom() / truth2d_odom())

# model/scan dependent defaults (with --robot-model gz --scan a every value equals the legacy default)
CAD = args.robot_model == "cad"
SIMPLE = args.robot_model == "simple"   # [S6] B: flat bodies like cad (/World/rN/base_link), built from the spec
FLAT = CAD or SIMPLE                    # articulation at /World/r*/base_link, no legacy skirt / importer wheel prims
SPEC = SPEC_PATH = None
if SIMPLE:
    _sp = None
    for _c in (os.path.join(HERE, "..", "src", "amr-gz-sim-example", "amr_sim_robots", "isaac"), os.path.join(HERE, "..", "amr_sim_robots", "isaac")):
        if os.path.isfile(os.path.join(_c, "simple_usd.py")):
            _sp = os.path.normpath(_c)
            break
    if _sp is None:
        sys.exit("--robot-model simple: amr_sim_robots/isaac/simple_usd.py not found (SW snapshot or SR checkout)")
    sys.path.insert(0, _sp)
    import simple_usd  # noqa: E402
    SPEC_PATH = simple_usd.find_spec(HERE)
    if not SPEC_PATH:
        sys.exit("--robot-model simple: spec/simple.yaml not found (SIM_ROBOT_SPEC or amr_sim_robots)")
    SPEC = simple_usd.load_spec(SPEC_PATH)
if args.body_half is not None:   # [O45 12-07]
    if not FLAT:
        sys.exit("--body-half: cad or simple only (the gz legacy body box is also what other lidars see)")
    if not 0.30 <= args.body_half <= 0.34:
        sys.exit(f"--body-half {args.body_half}: 0.30-0.34 m")
    if SIMPLE:
        for _bx in SPEC["contact"]["boxes"].values():
            _bx["x"] = [-args.body_half, args.body_half]
            _bx["y"] = [-args.body_half, args.body_half]
RTX = args.lidar == "rtx" and not args.no_lidar
_DEF = {"wheel_sep": 0.526 if CAD else (simple_usd.wheel_sep(SPEC) if SIMPLE else 0.445),
        "caster_r": 0.0375 if CAD else (float(SPEC["caster"]["radius"]) if SIMPLE else 0.047), "skirt": "none" if FLAT else "inner",
        "physics_hz": 120.0 if args.scan == "b120" else 100.0, "lidar_hz": 12.5 if args.scan == "a" else 30.0,
        "cad_visual": "gz" if RTX else "none", "cad_scanband": "none" if RTX else "sdf",
        "rtx_hz": 25 if args.scan == "a" else 30, "rtx_skip": 1 if args.scan == "a" else 0}
for _k, _v in _DEF.items():
    if getattr(args, _k) is None:
        setattr(args, _k, _v)
# per-lidar (samples, half fov rad); --lidar-samples / --lidar-half-fov override both lidars
_SCAN = {"a": {"f": (541, 2.31), "b": (541, 2.31)}, "b": {"f": (1551, 2.30), "b": (1571, 2.33)}}[args.scan[0]]
LIDAR_PATTERN = {t: (args.lidar_samples or n, args.lidar_half_fov if args.lidar_half_fov is not None else h) for t, (n, h) in _SCAN.items()}
if args.scan == "a":  # keep the legacy scalar fields in the stats config
    args.lidar_samples = args.lidar_samples or 541
    args.lidar_half_fov = args.lidar_half_fov if args.lidar_half_fov is not None else 2.31
# [reconcile 11-06] warnings only (no behaviour change): typos in ISAAC_ARGS used to be ignored silently (parse_known_args),
#   and on the CAD scan band the own body becomes visible beyond 0.10 m from 136.1 deg off boresight (= 2.375 rad;
#   results/review/cad-fidelity.md) - scan B back lidar is 2.33 rad, so a wider --lidar-half-fov would create self-hits.
if _unknown:
    print(f"[fleet] WARNING unknown arguments ignored: {' '.join(_unknown)}", flush=True)
if FLAT and not args.no_lidar and max(h for _n, h in LIDAR_PATTERN.values()) > 2.37:
    print(f"[fleet] WARNING --robot-model {args.robot_model} with lidar half-fov {max(h for _n, h in LIDAR_PATTERN.values()):.3f} rad > 2.37: "
          "beams beyond ~136 deg off boresight hit the own CAD scan band (self-hits)", flush=True)


def parse_robots():
    out = []
    if args.robots_json:
        cfg = json.load(open(args.robots_json))
        lst = cfg["robots"] if isinstance(cfg, dict) and "robots" in cfg else cfg
        for r in lst:
            mid = int(r.get("mid", r.get("machine_id", r.get("id"))))
            yaw = float(r.get("yaw", 0.0))
            out.append({"mid": mid, "x": float(r["x"]), "y": float(r["y"]),
                        "yaw": yaw if args.yaw_rad else math.radians(yaw), "domain": int(r["domain"])})
    for i, spec in enumerate(args.robot):
        f = spec.split(":")
        mid, x, y, yaw = int(f[0]), float(f[1]), float(f[2]), float(f[3])
        dom = int(f[4]) if len(f) > 4 else args.domain_base + len(out)
        out.append({"mid": mid, "x": x, "y": y, "yaw": yaw if args.yaw_rad else math.radians(yaw), "domain": dom})
    if not out:
        sys.exit("no robots (--robot or --robots-json)")
    for r in out:
        if not 150 <= r["domain"] <= 232:
            sys.exit(f"domain {r['domain']} outside the isolated range (150-232); gz harness/user use 0-99")
    if len({r["mid"] for r in out}) != len(out) or len({r["domain"] for r in out}) != len(out):
        sys.exit("duplicate mid or domain")
    return out


ROBOTS = parse_robots()
if RTX:
    if not CAD:
        # the gz robot's visual body box (z .03-.45) encloses both lidars (probe/README.md (c)): every beam would hit it
        sys.exit("--lidar rtx needs --robot-model cad (the gz robot's visual box encloses its own lidars)")
    if args.rtx_max_robots and len(ROBOTS) > args.rtx_max_robots:
        sys.exit(f"--lidar rtx with {len(ROBOTS)} robots > --rtx-max-robots {args.rtx_max_robots} "
                 "(RTX lidar is for 1-3 robot fidelity runs; probe: 5 robots RTF 0.82). Pass --rtx-max-robots 0 to force")
    if args.cad_visual == "none":
        print("[fleet] WARNING --lidar rtx with --cad-visual none: other robots are invisible to the RTX lidars", flush=True)
    _RTX_PROF = os.path.join(HERE, "assets", "sensors")
    RTX_PROFILE = ({"f": args.rtx_profile, "b": args.rtx_profile} if args.rtx_profile else
                   {"f": os.path.join(_RTX_PROF, "nanoScan3_a541.usda"), "b": os.path.join(_RTX_PROF, "nanoScan3_a541.usda")}
                   if args.scan == "a" else
                   {"f": os.path.join(_RTX_PROF, "nanoScan3_front.usda"), "b": os.path.join(_RTX_PROF, "nanoScan3_back.usda")})


def parse_sdf_boxes(path):
    """Static box models of a gz world -> [(name, (x,y,z), yaw, (sx,sy,sz))]. Only box collisions; rpy roll/pitch 0."""
    root = ET.parse(path).getroot()
    world = root.find("world")
    boxes = []
    for m in world.findall("model"):
        if m.get("name") == "ground_plane":
            continue
        mp = [float(v) for v in (m.findtext("pose") or "0 0 0 0 0 0").split()]
        for link in m.findall("link"):
            lp = [float(v) for v in (link.findtext("pose") or "0 0 0 0 0 0").split()]
            for c in link.findall("collision"):
                b = c.find("geometry/box/size")
                if b is None:
                    continue
                cp = [float(v) for v in (c.findtext("pose") or "0 0 0 0 0 0").split()]
                if any(abs(p[3]) > 1e-6 or abs(p[4]) > 1e-6 for p in (mp, lp, cp)):
                    raise ValueError(f"{m.get('name')}: roll/pitch not supported")
                yaw = mp[5] + lp[5] + cp[5]
                # compose planar offsets (model -> link -> collision)
                x, y = mp[0], mp[1]
                for p, base_yaw in ((lp, mp[5]), (cp, mp[5] + lp[5])):
                    x += math.cos(base_yaw) * p[0] - math.sin(base_yaw) * p[1]
                    y += math.sin(base_yaw) * p[0] + math.cos(base_yaw) * p[1]
                z = mp[2] + lp[2] + cp[2]
                boxes.append((m.get("name"), (x, y, z), yaw, tuple(float(v) for v in b.text.split())))
    return world.get("name"), boxes


WORLD_NAME, WALLS = parse_sdf_boxes(args.world_sdf)

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "limit_cpu_threads": args.threads})
import carb  # noqa: E402

_s = carb.settings.get_settings()
# probe p5: with the default False a USD Cylinder collider falls through the ground -> approximate cylinders
_s.set_bool("/physics/collisionApproximateCylinders", True)

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
import warp as wp  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: E402

for ext in ("isaacsim.ros2.bridge", "isaacsim.sensors.physx",
            "isaacsim.sensors.experimental.physics", "isaacsim.sensors.physics.nodes"):
    app_utils.enable_extension(ext)
if RTX:
    app_utils.enable_extension("isaacsim.sensors.experimental.rtx")
simulation_app.update()

ROBOT_USD = os.path.join(HERE, "usd", "mobile_robot_gz", "mobile_robot_gz.usda")
if CAD:
    ROBOT_USD = os.path.join(HERE, "assets", "robot_cad", f"amr_cad_fleet_{args.cad_rockers}.usda")
    SCANBAND_USD = os.path.join(HERE, "assets", "robot_cad", "scanband_gz.usda")
stage = omni.usd.get_context().get_stage()
stage_utils.set_stage_units(meters_per_unit=1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.Xform.Define(stage, "/World")


def quat_rpy(r, p, y):
    """URDF rpy (fixed X, Y, Z) -> (w, x, y, z)."""
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def phys_material(path, mu):
    m = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(mu)
    api.CreateDynamicFrictionAttr(mu)
    api.CreateRestitutionAttr(0.0)
    # gz/ODE combines surface friction with min(); PhysX default is average (frictionless caster on mu 1 ground
    # would get 0.5). The higher-priority combine mode of a pair wins in PhysX (average < min < multiply < max).
    PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim()).CreateFrictionCombineModeAttr().Set("min")
    return m


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def static_box(path, xyz, yaw, size):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    x.AddRotateZOp().Set(math.degrees(yaw))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


mat_wheel = phys_material("/World/Materials/wheel", 1.5)   # gz wheel mu 1.5 (mu2 0.5 not modelled)
mat_caster = phys_material("/World/Materials/caster", 0.0)  # gz caster mu 0
mat_ground = phys_material("/World/Materials/ground", 1.0)  # gz default surface mu 1
ground = static_box("/World/Ground", (0, 0, -0.05), 0.0, (400, 400, 0.1))
bind(ground.GetPrim(), mat_ground)
UsdGeom.Scope.Define(stage, "/World/Walls")
for name, xyz, yaw, size in WALLS:
    static_box(f"/World/Walls/{name}", xyz, yaw, size)
UsdGeom.Scope.Define(stage, "/World/Boxes")

# robot geometry (urdf/mobile_robot_gz.urdf)
LIDARS = [("f", "front_laser_link", "f_scan", (0.218, -0.218, 0.190), (math.pi, 0.0, -0.25 * math.pi)),
          ("b", "back_laser_link", "b_scan", (-0.218, 0.218, 0.190), (math.pi, 0.0, 0.75 * math.pi))]
if SIMPLE:  # [S6] the spec carries the same v5 mounts (tools/check_spec.py); refuse a silent mismatch
    for _a, _b in zip(LIDARS, simple_usd.lidar_mounts(SPEC)):
        if _a[:3] != _b[:3] or max(abs(u - v) for u, v in zip(_a[3] + _a[4], _b[3] + _b[4])) > 1e-9:
            sys.exit(f"--robot-model simple: spec lidar mount {_b} != run_fleet LIDARS {_a}")

def lidar_geom(n, half):
    res = 2 * half / (n - 1)
    # PhysX lidar: numCols = floor(fov/res), first ray at -fov/2 (+yaw_offset) -> fov = samples*res (+eps) gives `samples`
    # rays from -(samples*res)/2; shifting by res/2 makes them -2.31 .. +2.31 like gz (541 samples, min/max_angle +-2.31).
    fov = math.degrees(res * n) + 1e-4
    yaw_off = math.degrees(res / 2) if args.lidar_yaw_offset is None else args.lidar_yaw_offset
    return res, fov, yaw_off


LGEOM = {t: lidar_geom(*LIDAR_PATTERN[t]) for t in ("f", "b")}
res_rad, fov_deg, yaw_off_deg = LGEOM["f"]  # legacy names (front == back for scan a)
if (CAD and args.cad_scanband != "none") or SIMPLE:   # [S6] simple: the B scanband primitives
    # lidar-only collision group: the scan bands (isf_lidar_only) filter against themselves and against isf_rest =
    # every other collider of /World (collection /World minus the bands), so they never make contact pairs, while
    # scene-query raycasts (the PhysX lidar) still hit them (probe_selfhit.py). NOTE: invertFilteredGroups with an
    # empty filter list did NOT stop contacts (logs/verify_cad_filtertest_invert.*: robot blocked by a band-height box).
    LIDAR_ONLY = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/isf_lidar_only")
    LIDAR_REST = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/isf_rest")
    LIDAR_ONLY.CreateFilteredGroupsRel().SetTargets([LIDAR_ONLY.GetPath(), LIDAR_REST.GetPath()])
    LIDAR_ONLY_INC = LIDAR_ONLY.GetCollidersCollectionAPI().GetIncludesRel()
    _rest = LIDAR_REST.GetCollidersCollectionAPI()
    _rest.CreateIncludesRel().AddTarget("/World")
    LIDAR_REST_EXC = _rest.CreateExcludesRel()



def make_rtx_lidar(base, tag, xyz, rpy):
    """RTX OmniLidar at the same mount as the PhysX lidar: <base>/rtx_lidar_<tag> (Xform, mount pose) / sensor
    (reference to the nanoScan3 SOLID_STATE profile, adapted from prev_sim isaac_amr/stage_builder.add_lidar).
    Rate: 6.2 rule tickRate == scanRateBaseHz (== patternFiringRateHz == reportRateBaseHz, uint), so 12.5 Hz is not
    possible; scan a uses 25 Hz + helper frameSkipCount 1 (docs/CAD_MODE.md 10.3). Range = --lidar-min/--lidar-max
    (same as the PhysX lidar). accumulateOutputs on the prim (6.x: full scans)."""
    q = quat_rpy(*rpy)
    fr = UsdGeom.Xform.Define(stage, f"{base}/rtx_lidar_{tag}")
    fr.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    fr.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(q[0], q[1], q[2], q[3]))
    sp = f"{base}/rtx_lidar_{tag}/sensor"
    sensor = stage.DefinePrim(sp)
    sensor.GetReferences().AddReference(RTX_PROFILE[tag])
    hz = int(args.rtx_hz)
    for attr, typ, val in (("omni:sensor:Core:scanRateBaseHz", Sdf.ValueTypeNames.UInt, hz),
                           ("omni:sensor:Core:patternFiringRateHz", Sdf.ValueTypeNames.UInt, hz),
                           ("omni:sensor:Core:reportRateBaseHz", Sdf.ValueTypeNames.UInt, hz),
                           ("omni:sensor:tickRate", Sdf.ValueTypeNames.Float, float(hz)),
                           ("omni:sensor:Core:nearRangeM", Sdf.ValueTypeNames.Float, float(args.lidar_min)),
                           ("omni:sensor:Core:farRangeM", Sdf.ValueTypeNames.Float, float(args.lidar_max)),
                           ("omni:sensor:Core:accumulateOutputs", Sdf.ValueTypeNames.Bool, bool(args.rtx_accumulate)),
                           # profile value 0.4 (official nanoScan3) dropped every return closer than 0.40 m (measured,
                           # docs/CAD_MODE.md 10.4); 0.01 keeps returns from 0.10 (= nearRangeM) on
                           ("omni:sensor:Core:minDistBetweenEchosM", Sdf.ValueTypeNames.Float, 0.01),
                           # IDEALIZED (profile) dropped 2-16 % of the beams that should hit a wall or robot, at random;
                           # GAUSSIAN_BEAM returns ~all of them (logs/rtx/raw vs gauss, docs/CAD_MODE.md 10.4)
                           ("omni:sensor:Core:rayType", Sdf.ValueTypeNames.Token, "GAUSSIAN_BEAM")):
        a = sensor.GetAttribute(attr)
        if not a:
            a = sensor.CreateAttribute(attr, typ, custom=False)
        a.Set(val)
    for kv in args.rtx_attr:
        k, v = kv.split("=", 1)
        a = sensor.GetAttribute(k if ":" in k else "omni:sensor:Core:" + k)
        if not a:
            sys.exit(f"--rtx-attr {kv}: no such attribute on {RTX_PROFILE[tag]}")
        cur = a.Get()
        a.Set(type(cur)(v.lower() in ("1", "true")) if isinstance(cur, bool) else type(cur)(v))
    if args.rtx_fire == "spread":
        fa = sensor.GetAttribute("omni:sensor:Core:emitterState:s001:fireTimeNs")
        nb = len(fa.Get())
        fa.Set(Vt.UIntArray([int(round(i * 1e9 / (hz * nb))) for i in range(nb)]))
    if sensor.GetTypeName() != "OmniLidar":
        sys.exit(f"{RTX_PROFILE[tag]} did not compose to an OmniLidar prim (type {sensor.GetTypeName()!r})")
    return sp


def spawn_cad(r, rp):
    """CAD fleet robot: flat bodies /World/r<MID>/{base_link, left_wheel_link, right_wheel_link[, *_bogie_link]}."""
    prim = stage.DefinePrim(rp, "Xform")
    prim.GetReferences().AddReference(ROBOT_USD)
    prim.GetVariantSets().GetVariantSet("visual").SetVariantSelection(args.cad_visual)
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(r["x"], r["y"], 0.002))
    x.AddRotateZOp().Set(math.degrees(r["yaw"]))
    base = f"{rp}/base_link"
    for side in ("left", "right"):
        bind(stage.GetPrimAtPath(f"{rp}/{side}_wheel_link/collisions/wheel"), mat_wheel)
    if args.body_half is not None:   # [O45] contact prisms (xy +-0.315 about the base origin) -> x,y * body_half/0.315
        _s = args.body_half / 0.315
        for _nm in ("hull_lower", "hull_upper"):
            _m = UsdGeom.Mesh(stage.GetPrimAtPath(f"{base}/collisions/{_nm}"))
            if not _m or not _m.GetPointsAttr().HasValue():
                sys.exit(f"--body-half: {base}/collisions/{_nm} not found in {ROBOT_USD}")
            _m.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(p[0] * _s, p[1] * _s, p[2]) for p in _m.GetPointsAttr().Get()]))
    for pr in Usd.PrimRange(prim):
        if pr.GetName().startswith("caster_") and pr.IsA(UsdGeom.Sphere):
            bind(pr, mat_caster)
            UsdGeom.Sphere(pr).GetRadiusAttr().Set(args.caster_r)  # centre stays at the CAD height (0.0375)
    sb = stage.GetPrimAtPath(f"{base}/scanband")
    if args.cad_scanband == "sdf":
        LIDAR_ONLY_INC.AddTarget(sb.GetPath())
        LIDAR_REST_EXC.AddTarget(sb.GetPath())
    else:
        sb.SetActive(False)
    if args.cad_scanband == "follower":
        fp = f"/World/r{r['mid']}_scanband"
        f = UsdGeom.Xform.Define(stage, fp)
        f.AddTranslateOp().Set(Gf.Vec3d(r["x"], r["y"], 0.002))
        f.AddOrientOp().Set(Gf.Quatf(math.cos(r["yaw"] / 2), 0, 0, math.sin(r["yaw"] / 2)))
        rb = UsdPhysics.RigidBodyAPI.Apply(f.GetPrim())
        rb.CreateKinematicEnabledAttr(True)
        m = UsdGeom.Mesh.Define(stage, f"{fp}/scanband")
        m.GetPrim().GetReferences().AddReference(SCANBAND_USD)
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("none")
        LIDAR_ONLY_INC.AddTarget(m.GetPath())
        LIDAR_REST_EXC.AddTarget(m.GetPath())
        r["follower"] = fp
    return base


def spawn_simple(r, rp):
    """[S6] B robot from the spec (amr_sim_robots/isaac/simple_usd.py): same prim names as the CAD fleet USD."""
    prim = stage.DefinePrim(rp, "Xform")
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(r["x"], r["y"], 0.002))
    x.AddRotateZOp().Set(math.degrees(r["yaw"]))
    out = simple_usd.build(stage, rp, SPEC)
    for wp in out["wheels"]:
        bind(stage.GetPrimAtPath(wp), mat_wheel)
    for cp in out["casters"]:
        pr = stage.GetPrimAtPath(cp)
        bind(pr, mat_caster)
        UsdGeom.Sphere(pr).GetRadiusAttr().Set(args.caster_r)  # default = spec radius (centre at spec z)
    LIDAR_ONLY_INC.AddTarget(out["scanband"])
    LIDAR_REST_EXC.AddTarget(out["scanband"])
    return out["base"]


for r in ROBOTS:
    rp = f"/World/r{r['mid']}"
    if CAD:
        base = spawn_cad(r, rp)
        r["path"], r["base"] = rp, base
    elif SIMPLE:
        base = spawn_simple(r, rp)
        r["path"], r["base"] = rp, base
    else:
        prim = stage.DefinePrim(rp, "Xform")
        prim.GetReferences().AddReference(ROBOT_USD)
        prim.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(r["x"], r["y"], 0.002))
        x.AddRotateZOp().Set(math.degrees(r["yaw"]))
        base = f"{rp}/Geometry/base_footprint/base_link"
        r["path"], r["base"] = rp, base
    for w in (() if FLAT else ("left_wheel_link", "right_wheel_link")):
        cyl = stage.GetPrimAtPath(f"{base}/{w}/cylinder_1")
        bind(cyl, mat_wheel)
        if args.wheel_collider == "sphere":
            UsdPhysics.CollisionAPI(cyl).CreateCollisionEnabledAttr(False)
            ws = UsdGeom.Sphere.Define(stage, f"{base}/{w}/wheel_ball")
            ws.CreateRadiusAttr(0.085)
            ws.CreatePurposeAttr("guide")
            UsdPhysics.CollisionAPI.Apply(ws.GetPrim())
            bind(ws.GetPrim(), mat_wheel)
    for c in (() if FLAT else ("fl", "fr", "bl", "br")):
        sp = stage.GetPrimAtPath(f"{base}/{c}_caster_link/sphere_1")
        bind(sp, mat_caster)
        # gz puts caster balls (r .05 @ z .05) and wheels (r .085 @ z .085) both exactly on z=0; in PhysX the
        # casters then carry the load and the wheels slip (probe p4). A few mm smaller keeps the wheels loaded.
        UsdGeom.Sphere(sp).GetRadiusAttr().Set(args.caster_r)
    if args.skirt != "none":
        # The body collision box (z .21-.45) is above the .19 m scan plane: a collision-based lidar would not see
        # other robots. Add a thin collider around the scan plane (z .175-.215; wheels top .17, casters < .10).
        # 'inner' (0.43 m) stays inside both own lidars' blind wedge (no self hits); 'full' = 0.63 m footprint.
        s = 0.63 if args.skirt == "full" else 0.43
        sk = UsdGeom.Cube.Define(stage, f"{base}/scan_skirt")
        sk.CreateSizeAttr(1.0)
        sk.CreatePurposeAttr("guide")
        sx = UsdGeom.Xformable(sk)
        sx.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.195))
        sx.AddScaleOp().Set(Gf.Vec3f(s, s, 0.04))
        UsdPhysics.CollisionAPI.Apply(sk.GetPrim())
    if RTX:
        for tag, link, topic, xyz, rpy in LIDARS:
            make_rtx_lidar(base, tag, xyz, rpy)
    elif not args.no_lidar:
        for tag, link, topic, xyz, rpy in LIDARS:
            q = quat_rpy(*rpy)
            l_res, l_fov, l_yoff = LGEOM[tag]
            # attached to base_link (not under *_laser_link: the importer put the mesh scale 0.03 on that Xform)
            omni.kit.commands.execute(
                "RangeSensorCreateLidar", path=f"/lidar_{tag}", parent=base, translation=Gf.Vec3d(*xyz),
                orientation=Gf.Quatd(q[0], q[1], q[2], q[3]), min_range=args.lidar_min, max_range=args.lidar_max,
                draw_points=False, draw_lines=False, horizontal_fov=l_fov, vertical_fov=1.0,
                horizontal_resolution=math.degrees(l_res), vertical_resolution=1.0, rotation_rate=args.lidar_hz,
                high_lod=False, yaw_offset=l_yoff, enable_semantics=False)
    if args.imu_hz > 0:
        from isaacsim.sensors.experimental.physics import IMU
        IMU(f"{base}/imu_link/imu_sensor", translations=[[0.0, 0.0, 0.0]], orientations=[[1.0, 0.0, 0.0, 0.0]])
simulation_app.update()

def rtx_header_fix():
    """In-process wrap (no file under /isaac-sim is touched) of ROS2RtxLidarHelper._read_laser_scan_metadata.
    6.2 computes a SOLID_STATE LaserScan resolution as span/N for N authored azimuths (inclusive endpoints), so
    angle_min + i*increment drifts to one full step at the last beam. Use span/(N-1) and N bins (fov = N*step)."""
    import importlib
    patched = []
    for modname in ("isaacsim.ros2.nodes.ogn.python.nodes.OgnROS2RtxLidarHelper", "isaacsim.ros2.nodes.nodes.OgnROS2RtxLidarHelper"):
        try:
            cls = importlib.import_module(modname).OgnROS2RtxLidarHelper
        except Exception:
            continue
        orig = cls._read_laser_scan_metadata

        def fixed(prim, _orig=orig):
            m = _orig(prim)
            try:
                if m and str(prim.GetAttribute("omni:sensor:Core:scanType").Get()) == "SOLID_STATE":
                    nb = len(prim.GetAttribute("omni:sensor:Core:emitterState:s001:azimuthDeg").Get())
                    if nb > 1:
                        step = (m["azimuth_range_end"] - m["azimuth_range_start"]) / (nb - 1)
                        m["horizontal_resolution"] = step
                        m["horizontal_fov"] = step * nb
                        print(f"[fleet] rtx header fix {prim.GetPath()}: {nb} beams, increment {math.radians(step):.7f} rad "
                              f"(6.2: {math.radians(step * (nb - 1) / nb):.7f})", flush=True)
            except Exception as e:  # never break the sensor because of the fix
                print(f"[fleet] rtx header fix skipped: {e}", flush=True)
            return m
        cls._read_laser_scan_metadata = staticmethod(fixed)
        patched.append(modname)
    print(f"[fleet] rtx header fix installed in {patched}", flush=True)


if RTX and args.rtx_header_fix:
    rtx_header_fix()

steps_per_odom = None  # odom/tf/js/pose fire flags computed in python (sim-time accumulator like gz update_rate)
imu_step = max(1, int(round(args.physics_hz / args.imu_hz))) if args.imu_hz > 0 else 0

for r in ROBOTS:
    gp = f"/World/Graphs/r{r['mid']}"
    r["graph"] = gp
    nodes = [
        ("OnTick", "omni.graph.action.OnPlaybackTick"),
        ("Ctx", "isaacsim.ros2.bridge.ROS2Context"),
        ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("PubClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("SubTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
        ("Fire", "omni.graph.action.Branch"),
        ("Odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("PubOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
        ("PubTf", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
    ]
    conns = [
        ("OnTick.outputs:tick", "PubClock.inputs:execIn"),
        ("Ctx.outputs:context", "PubClock.inputs:context"),
        ("SimTime.outputs:simulationTime", "PubClock.inputs:timeStamp"),
        ("OnTick.outputs:tick", "SubTwist.inputs:execIn"),
        ("Ctx.outputs:context", "SubTwist.inputs:context"),
        ("OnTick.outputs:tick", "Fire.inputs:execIn"),
        ("Fire.outputs:execTrue", "Odom.inputs:execIn"),
        ("Odom.outputs:execOut", "PubOdom.inputs:execIn"),
        ("Odom.outputs:execOut", "PubTf.inputs:execIn"),
        ("Ctx.outputs:context", "PubOdom.inputs:context"),
        ("Ctx.outputs:context", "PubTf.inputs:context"),
        ("SimTime.outputs:simulationTime", "PubOdom.inputs:timeStamp"),
        ("SimTime.outputs:simulationTime", "PubTf.inputs:timeStamp"),
        ("Odom.outputs:position", "PubOdom.inputs:position"),
        ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
        ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
        ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
        ("Odom.outputs:position", "PubTf.inputs:translation"),
        ("Odom.outputs:orientation", "PubTf.inputs:rotation"),
    ]
    vals = [
        ("Ctx.inputs:domain_id", r["domain"]),
        ("Ctx.inputs:useDomainIDEnvVar", False),
        ("PubClock.inputs:topicName", "clock"),
        ("SubTwist.inputs:topicName", args.cmd_topic),
        ("Fire.inputs:condition", False),
        ("Odom.inputs:chassisPrim", [Sdf.Path(r["base"])]),
        ("PubOdom.inputs:topicName", "odom"),
        ("PubOdom.inputs:odomFrameId", "odom"),
        ("PubOdom.inputs:chassisFrameId", args.odom_child_frame),
        ("PubTf.inputs:topicName", "tf"),
        ("PubTf.inputs:parentFrameId", "odom"),
        ("PubTf.inputs:childFrameId", "base_footprint"),
    ]
    if args.no_odom_tf:  # [F29] no simulator odom TF: drop the PubTf node, its inputs and values (composes with PY_ODOM below)
        nodes = [nd for nd in nodes if nd[0] != "PubTf"]
        conns = [c for c in conns if not c[1].startswith("PubTf.")]
        vals = [v for v in vals if not v[0].startswith("PubTf.")]
    if PY_ODOM:  # python feeds PubOdom/PubTf (see wheel_odom() / truth2d_odom()); no IsaacComputeOdometry node
        nodes = [nd for nd in nodes if nd[0] != "Odom"]
        conns = [(a.replace("Odom.outputs:execOut", "Fire.outputs:execTrue"), b) for a, b in conns
                 if not b.startswith("Odom.") and (not a.startswith("Odom.") or a == "Odom.outputs:execOut")]
        vals = [v for v in vals if not v[0].startswith("Odom.")]
    if not args.no_joint_states:
        nodes.append(("PubJs", "isaacsim.ros2.bridge.ROS2PublishJointState"))
        conns += [("Fire.outputs:execTrue", "PubJs.inputs:execIn"), ("Ctx.outputs:context", "PubJs.inputs:context"),
                  ("SimTime.outputs:simulationTime", "PubJs.inputs:timeStamp")]
        vals += [("PubJs.inputs:targetPrim", [Sdf.Path(r["base"])]), ("PubJs.inputs:topicName", "joint_states")]
    if not args.no_model_pose:
        nodes.append(("PubPose", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"))
        conns += [("Fire.outputs:execTrue", "PubPose.inputs:execIn"), ("Ctx.outputs:context", "PubPose.inputs:context"),
                  ("SimTime.outputs:simulationTime", "PubPose.inputs:timeStamp")]
        vals += [("PubPose.inputs:topicName", f"model/r{r['mid']}/pose"), ("PubPose.inputs:parentFrameId", WORLD_NAME),
                 ("PubPose.inputs:childFrameId", f"r{r['mid']}")]
    if imu_step:
        nodes += [("GateImu", "isaacsim.core.nodes.IsaacSimulationGate"), ("ReadImu", "isaacsim.sensors.physics.IsaacReadIMU"),
                  ("PubImu", "isaacsim.ros2.bridge.ROS2PublishImu")]
        conns += [("OnTick.outputs:tick", "GateImu.inputs:execIn"), ("GateImu.outputs:execOut", "ReadImu.inputs:execIn"),
                  ("ReadImu.outputs:execOut", "PubImu.inputs:execIn"), ("Ctx.outputs:context", "PubImu.inputs:context"),
                  ("SimTime.outputs:simulationTime", "PubImu.inputs:timeStamp"),
                  ("ReadImu.outputs:angVel", "PubImu.inputs:angularVelocity"),
                  ("ReadImu.outputs:linAcc", "PubImu.inputs:linearAcceleration"),
                  ("ReadImu.outputs:orientation", "PubImu.inputs:orientation")]
        vals += [("GateImu.inputs:step", imu_step), ("ReadImu.inputs:imuPrim", [Sdf.Path(f"{r['base']}/imu_link/imu_sensor")]),
                 ("ReadImu.inputs:readGravity", True), ("ReadImu.inputs:useLatestData", True),
                 ("PubImu.inputs:topicName", "imu"), ("PubImu.inputs:frameId", "imu_link")]
    if RTX:
        # per lidar: render product of the OmniLidar + ROS2RtxLidarHelper(laser_scan) on this robot's ROS2Context
        # (own domain). Pattern of prev_sim isaac_amr/graph_spec.sensor_graph and probe/p2_lidar_fleet.py.
        for tag, link, topic, xyz, rpy in LIDARS:
            rpn, hn = f"RtxRP{tag}", f"RtxScan{tag}"
            nodes += [(rpn, "isaacsim.core.nodes.IsaacCreateRenderProduct"), (hn, "isaacsim.ros2.bridge.ROS2RtxLidarHelper")]
            conns += [("OnTick.outputs:tick", f"{rpn}.inputs:execIn"), (f"{rpn}.outputs:execOut", f"{hn}.inputs:execIn"),
                      (f"{rpn}.outputs:renderProductPath", f"{hn}.inputs:renderProductPath"),
                      ("Ctx.outputs:context", f"{hn}.inputs:context")]
            vals += [(f"{rpn}.inputs:cameraPrim", [Sdf.Path(f"{r['base']}/rtx_lidar_{tag}/sensor")]),
                     (f"{rpn}.inputs:width", 1), (f"{rpn}.inputs:height", 1),
                     (f"{hn}.inputs:type", "laser_scan"), (f"{hn}.inputs:topicName", topic), (f"{hn}.inputs:frameId", link),
                     (f"{hn}.inputs:resetSimulationTimeOnStop", False), (f"{hn}.inputs:useSystemTime", False),
                     (f"{hn}.inputs:frameSkipCount", int(args.rtx_skip))]
            if args.rtx_pointcloud:
                pn = f"RtxPts{tag}"
                nodes.append((pn, "isaacsim.ros2.bridge.ROS2RtxLidarHelper"))
                conns += [(f"{rpn}.outputs:execOut", f"{pn}.inputs:execIn"),
                          (f"{rpn}.outputs:renderProductPath", f"{pn}.inputs:renderProductPath"),
                          ("Ctx.outputs:context", f"{pn}.inputs:context")]
                vals += [(f"{pn}.inputs:type", "point_cloud"), (f"{pn}.inputs:topicName", f"{topic}_points"),
                         (f"{pn}.inputs:frameId", link), (f"{pn}.inputs:resetSimulationTimeOnStop", False),
                         (f"{pn}.inputs:frameSkipCount", int(args.rtx_skip))]
    elif not args.no_lidar:
        for tag, link, topic, xyz, rpy in LIDARS:
            rd, pb = f"ReadL{tag}", f"PubL{tag}"
            nodes += [(rd, "isaacsim.sensors.physx.IsaacReadLidarBeams"), (pb, "isaacsim.ros2.bridge.ROS2PublishLaserScan")]
            conns += [("OnTick.outputs:tick", f"{rd}.inputs:execIn"), (f"{rd}.outputs:execOut", f"{pb}.inputs:execIn"),
                      ("Ctx.outputs:context", f"{pb}.inputs:context"), ("SimTime.outputs:simulationTime", f"{pb}.inputs:timeStamp")]
            for a in ["azimuthRange", "depthRange", "horizontalFov", "horizontalResolution", "intensitiesData",
                      "linearDepthData", "numCols", "numRows", "rotationRate"]:
                conns.append((f"{rd}.outputs:{a}", f"{pb}.inputs:{a}"))
            vals += [(f"{rd}.inputs:lidarPrim", [Sdf.Path(f"{r['base']}/lidar_{tag}")]), (f"{pb}.inputs:topicName", topic),
                     (f"{pb}.inputs:frameId", link)]
    og.Controller.edit({"graph_path": gp, "evaluator_name": "execution"},
                       {og.Controller.Keys.CREATE_NODES: nodes, og.Controller.Keys.CONNECT: conns,
                        og.Controller.Keys.SET_VALUES: vals})
    r["attr_lin"] = og.Controller.attribute(f"{gp}/SubTwist.outputs:linearVelocity")
    r["attr_ang"] = og.Controller.attribute(f"{gp}/SubTwist.outputs:angularVelocity")
    r["v"], r["w"] = 0.0, 0.0
    r["attr_fire"] = og.Controller.attribute(f"{gp}/Fire.inputs:condition")
    if PY_ODOM:
        r["wo"] = [0.0, 0.0, 0.0, 0.0, 0.0]  # x y yaw v w in the odom frame (= spawn pose, like the truth odometry)
        r["attr_wo"] = {k: og.Controller.attribute(f"{gp}/{k}") for k in (
            "PubOdom.inputs:position", "PubOdom.inputs:orientation", "PubOdom.inputs:linearVelocity",
            "PubOdom.inputs:angularVelocity") + (() if args.no_odom_tf else ("PubTf.inputs:translation", "PubTf.inputs:rotation"))}
    if not args.no_model_pose:
        r["attr_pt"] = og.Controller.attribute(f"{gp}/PubPose.inputs:translation")
        r["attr_pr"] = og.Controller.attribute(f"{gp}/PubPose.inputs:rotation")

SimulationManager.setup_simulation(dt=1.0 / args.physics_hz, device="cpu")
for pr in stage.Traverse():
    if pr.GetTypeName() == "PhysicsScene":  # setup_simulation leaves gravity direction (0,0,0)/-inf (probe p4)
        sc = UsdPhysics.Scene(pr)
        sc.GetGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
        sc.GetGravityMagnitudeAttr().Set(9.81)
_s.set_bool("/app/runLoops/main/rateLimitEnabled", False)
# Fabric: PhysX writes poses to Fabric instead of USD (USD writeback of N articulations collapsed RTF, probe p4);
# the PhysX lidar follows the robot only with Fabric on (with plain updateToUsd=False it stays at spawn).
SimulationManager.enable_fabric(True)
RenderingManager.set_dt(1.0 / args.physics_hz)
if args.dump_stage:
    stage.Export(args.dump_stage)
app_utils.play()
simulation_app.update()

tview = None
fview = None
view_idx = {}
dof_cols = None


def ensure_view():
    global tview, dof_cols
    if tview is not None:
        return True
    sv = SimulationManager.get_physics_simulation_view()
    if sv is None:
        return False
    global fview
    tview = sv.create_articulation_view("/World/r*/base_link" if FLAT else "/World/r*/Geometry/base_footprint/base_link")
    names = list(tview.shared_metatype.dof_names)
    dof_cols = [names.index("left_wheel_joint"), names.index("right_wheel_joint")]
    paths = list(tview.prim_paths)
    for r in ROBOTS:
        view_idx[r["mid"]] = paths.index(r["base"])
    print(f"[fleet] articulation view: {tview.count} robots, dofs {names}", flush=True)
    if CAD and args.cad_scanband == "follower":
        fview = sv.create_rigid_body_view("/World/r*_scanband")
        fp = list(fview.prim_paths)
        for r in ROBOTS:
            r["fidx"] = fp.index(r["follower"])
    return True


ensure_view()
N = len(ROBOTS)
ORDER = [view_idx[r["mid"]] for r in ROBOTS]
all_idx = wp.from_numpy(np.arange(tview.count, dtype=np.int32), dtype=wp.int32, device="cpu")
vel_full = np.zeros((tview.count, tview.max_dofs), dtype=np.float32)
f_idx = wp.from_numpy(np.arange(fview.count, dtype=np.int32), dtype=wp.int32, device="cpu") if fview is not None else None


# gz-sim DiffDrive (urdf/mobile_robot_gz.urdf): SpeedLimiter = acceleration clamp [min_acc, max_acc]*dt on the change
# (signed, as in gz), then velocity clamp; no jerk limit; the last /cmd_vel is held (no timeout).
LIM = {"v": (-2.1, 0.5, -1.0, 1.0), "w": (-7.98, 1.90, -2.0, 2.0)}  # min_acc, max_acc, min_vel, max_vel
WHEEL_R = 0.0675 if CAD else (float(SPEC["wheel"]["radius"]) if SIMPLE else 0.085)


def limit(cmd, prev, key, dt):
    amin, amax, vmin, vmax = LIM[key]
    v = prev + min(max(cmd - prev, amin * dt), amax * dt)
    return min(max(v, vmin), vmax)


def drive():
    dt = 1.0 / args.physics_hz
    half = args.wheel_sep / 2
    for k, r in enumerate(ROBOTS):
        lin, ang = r["attr_lin"].get(), r["attr_ang"].get()
        r["v"] = limit(float(lin[0]), r["v"], "v", dt)
        r["w"] = limit(float(ang[2]), r["w"], "w", dt)
        vel_full[ORDER[k], dof_cols[0]] = (r["v"] - r["w"] * half) / WHEEL_R  # left
        vel_full[ORDER[k], dof_cols[1]] = (r["v"] + r["w"] * half) / WHEEL_R  # right
    tview.set_dof_velocity_targets(wp.from_numpy(vel_full, dtype=wp.float32, device="cpu"), all_idx)


def wheel_odom(publish):
    """integrate the wheel joint ANGLE change since the last step (encoder-like, midpoint rule) and, when publishing,
    feed PubOdom / PubTf. [O48 12-07] was: integrate the joint velocity readings — those keep a small residual while the
    robot stands still (empty world, 30 s: odom 0.052 m / -0.34 deg with truth 0), a real encoder does not drift."""
    dt = 1.0 / args.physics_hz
    qp = tview.get_dof_positions().numpy()[ORDER]
    for k, r in enumerate(ROBOTS):
        pl, pr = float(qp[k][dof_cols[0]]), float(qp[k][dof_cols[1]])
        if "wq" not in r:          # first call: reference angles, no motion
            r["wq"] = (pl, pr)
        # joint angles wrap (+-pi): fold the step change into (-pi, pi] — max wheel speed 1 m/s / r 0.0675 = 0.15 rad per 10 ms step
        dl = math.atan2(math.sin(pl - r["wq"][0]), math.cos(pl - r["wq"][0]))
        dr = math.atan2(math.sin(pr - r["wq"][1]), math.cos(pr - r["wq"][1]))
        r["wq"] = (pl, pr)
        wl, wr = dl / dt, dr / dt
        v, w = WHEEL_R * (wl + wr) / 2, WHEEL_R * (wr - wl) / args.wheel_sep
        o = r["wo"]
        th = o[2] + 0.5 * w * dt
        o[0] += v * dt * math.cos(th)
        o[1] += v * dt * math.sin(th)
        o[2] = math.atan2(math.sin(o[2] + w * dt), math.cos(o[2] + w * dt))
        o[3], o[4] = v, w
        if publish:
            a = r["attr_wo"]
            q = [0.0, 0.0, math.sin(o[2] / 2), math.cos(o[2] / 2)]  # quatd inputs are x y z w
            a["PubOdom.inputs:position"].set([o[0], o[1], 0.0])
            a["PubOdom.inputs:orientation"].set(q)
            a["PubOdom.inputs:linearVelocity"].set([v, 0.0, 0.0])
            a["PubOdom.inputs:angularVelocity"].set([0.0, 0.0, w])
            if "PubTf.inputs:translation" in a:  # [F29] --no-odom-tf: no PubTf node
                a["PubTf.inputs:translation"].set([o[0], o[1], 0.0])
                a["PubTf.inputs:rotation"].set(q)


def truth2d_odom(P=None):
    """[S5b --odom-2d] truth odom flattened to 2D, fed to PubOdom / PubTf (called on fire steps only).
    pose: x, y, yaw of the base root relative to the first call (= spawn, like IsaacComputeOdometry's start frame),
    z = roll = pitch = 0; twist: world (vx, vy) rotated into the body yaw frame, linear.z = 0, angular = (0, 0, wz).
    [F2 11-19] P is read before simulation_app.update() but the graph stamps it with the sim time after the physics
    step (Q1: one step, 10 ms late). So the pose is predicted one step ahead (x + vx*dt, y + vy*dt, yaw + wz*dt, as in
    follow()) to match the stamp. Left over ~ a*dt^2/2. The /model pose (PubPose) and the off path are unchanged."""
    if P is None:
        P = poses_world()
    V = tview.get_root_velocities().numpy()[ORDER]
    dt = 1.0 / args.physics_hz
    for k, r in enumerate(ROBOTS):
        x = float(P[k][0]) + float(V[k][0]) * dt
        y = float(P[k][1]) + float(V[k][1]) * dt
        yaw = yaw_of(P[k][3:7]) + float(V[k][5]) * dt
        if "o2d0" not in r:
            r["o2d0"] = (x, y, yaw)
        x0, y0, a0 = r["o2d0"]
        c0, s0 = math.cos(a0), math.sin(a0)
        ox, oy = c0 * (x - x0) + s0 * (y - y0), -s0 * (x - x0) + c0 * (y - y0)
        oyaw = math.atan2(math.sin(yaw - a0), math.cos(yaw - a0))
        vx, vy, wz = float(V[k][0]), float(V[k][1]), float(V[k][5])
        c, s = math.cos(yaw), math.sin(yaw)
        bvx, bvy = c * vx + s * vy, -s * vx + c * vy
        q = [0.0, 0.0, math.sin(oyaw / 2), math.cos(oyaw / 2)]  # quatd inputs are x y z w
        a = r["attr_wo"]
        a["PubOdom.inputs:position"].set([ox, oy, 0.0])
        a["PubOdom.inputs:orientation"].set(q)
        a["PubOdom.inputs:linearVelocity"].set([bvx, bvy, 0.0])
        a["PubOdom.inputs:angularVelocity"].set([0.0, 0.0, wz])
        if "PubTf.inputs:translation" in a:  # [F29] --no-odom-tf: no PubTf node
            a["PubTf.inputs:translation"].set([ox, oy, 0.0])
            a["PubTf.inputs:rotation"].set(q)


def follow():
    """kinematic scan-band followers: target = base root pose predicted one step ahead (pose + v*dt, yaw + wz*dt)."""
    dt = 1.0 / args.physics_hz
    T = tview.get_root_transforms().numpy()[ORDER]
    V = tview.get_root_velocities().numpy()[ORDER]
    out = np.zeros((fview.count, 7), dtype=np.float32)
    for k, r in enumerate(ROBOTS):
        x, y, z, qx, qy, qz, qw = T[k]
        h = 0.5 * V[k][5] * dt  # rotate by wz*dt about world z: q' = (cos h, 0, 0, sin h) * q
        ch, sh = math.cos(h), math.sin(h)
        out[r["fidx"]] = (x + V[k][0] * dt, y + V[k][1] * dt, z + V[k][2] * dt,
                          ch * qx - sh * qy, ch * qy + sh * qx, ch * qz + sh * qw, ch * qw - sh * qz)
    fview.set_kinematic_targets(wp.from_numpy(out, dtype=wp.float32, device="cpu"), f_idx)


def poses_world():
    """(N,7) x y z qx qy qz qw of base_link (== base_footprint) in world, in ROBOTS order."""
    t = tview.get_root_transforms().numpy()
    return t[ORDER]


def yaw_of(q):  # q = qx qy qz qw
    return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


stop = {"flag": False}
signal.signal(signal.SIGTERM, lambda *a: stop.__setitem__("flag", True))
signal.signal(signal.SIGINT, lambda *a: stop.__setitem__("flag", True))


def cpu_s():
    ru = resource.getrusage(resource.RUSAGE_SELF)
    return ru.ru_utime + ru.ru_stime


def box_poll():
    for req in sorted(glob.glob(os.path.join(args.box_dir, "box_req_*.json"))):
        done = req + ".done"
        if os.path.exists(done):
            continue
        try:
            q = json.load(open(req))
            name = "".join(ch if ch.isalnum() or ch == "_" else "_" for ch in str(q["name"]))
            path = f"/World/Boxes/{name}"
            if q["op"] == "add":
                size = float(q.get("size") or 0.7)
                static_box(path, (float(q["x"]) + args.map_offset[0], float(q["y"]) + args.map_offset[1], 0.4), 0.0,
                           (size, size, 0.8))
                res = "ok"
            else:
                res = "ok" if stage.GetPrimAtPath(path).IsValid() and stage.RemovePrim(path) else "fail"
        except Exception as e:  # keep serving other requests
            res = f"error {e}"
        with open(done, "w") as fh:
            fh.write(res + "\n")
        print(f"[fleet] box {os.path.basename(req)} -> {res}", flush=True)


print(f"[fleet] world {WORLD_NAME}: {len(WALLS)} walls from {args.world_sdf}; robots "
      + ", ".join(f"r{r['mid']}@({r['x']:.2f},{r['y']:.2f},{math.degrees(r['yaw']):.0f}deg) dom {r['domain']}" for r in ROBOTS),
      flush=True)
print(f"[fleet] lidar {args.lidar_samples} samples res {math.degrees(res_rad):.5f} deg fov {fov_deg:.4f} deg yaw_off {yaw_off_deg:.4f}; "
      f"skirt {args.skirt}; wheel {args.wheel_collider}; caster_r {args.caster_r}; {'' if args.body_half is None else f'body_half {args.body_half}; '}wheel_sep {args.wheel_sep}; odom {args.odom_hz} Hz; imu step {imu_step}; pid {os.getpid()}", flush=True)

print(f"[fleet] model {args.robot_model}" + (f" rockers {args.cad_rockers} visual {args.cad_visual} scanband {args.cad_scanband}" if CAD else "")
      + f"; scan {args.scan}: " + ", ".join(f"{t} {n} beams +-{h} rad res {math.degrees(LGEOM[t][0]):.5f} deg" for t, (n, h) in LIDAR_PATTERN.items())
      + f" at {args.lidar_hz} Hz; physics {args.physics_hz} Hz; wheel r {WHEEL_R}", flush=True)
if args.odom_2d:
    print("[fleet] odom 2d: truth x,y,yaw (z=roll=pitch=0, twist z 0), predicted one physics step ahead", flush=True)
if args.no_odom_tf:
    print("[fleet] odom tf off: no /tf odom->base_footprint; /odom child " + args.odom_child_frame, flush=True)
elif args.odom_child_frame != "base_footprint":
    print("[fleet] odom child " + args.odom_child_frame + " (/tf odom->base_footprint still on)", flush=True)
if SIMPLE:
    import hashlib
    print(f"[fleet] simple spec {SPEC_PATH} sha256 {hashlib.sha256(open(SPEC_PATH, 'rb').read()).hexdigest()[:16]} "
          f"mass {SPEC['base']['mass'] + 2 * SPEC['wheel']['mass']:.4f} kg", flush=True)
if RTX:
    print(f"[fleet] lidar rtx: profiles f {os.path.basename(RTX_PROFILE['f'])} b {os.path.basename(RTX_PROFILE['b'])}, "
          f"tickRate = scanRateBaseHz {args.rtx_hz} Hz, helper frameSkipCount {args.rtx_skip} -> publish "
          f"{args.rtx_hz / (args.rtx_skip + 1):g} Hz, near {args.lidar_min} far {args.lidar_max}, nofile "
          f"{resource.getrlimit(resource.RLIMIT_NOFILE)}", flush=True)
pose_log = open(args.pose_log, "a", buffering=1) if args.pose_log else None
pose_jsonl = open(args.pose_jsonl, "a", buffering=1) if args.pose_jsonl else None
dt = 1.0 / args.physics_hz
odom_period = 1.0 / args.odom_hz
next_odom = 0.0
next_plog = 0.0
fire_state = False
t0 = time.time()
nxt = t0
c0 = cpu_s()
s0 = SimulationManager.get_simulation_time()
win = {"t": t0, "c": c0, "s": s0, "f": 0}
reports = []
frames = 0
late = 0
last_box = 0.0
while not stop["flag"] and (args.duration <= 0 or time.time() - t0 < args.duration):
    st = SimulationManager.get_simulation_time()  # sim time of the step about to be published (approx.)
    fire = st + 1e-9 >= next_odom
    if fire:
        next_odom += odom_period
        if next_odom < st:
            next_odom = st + odom_period
    if fire != fire_state:
        for r in ROBOTS:
            r["attr_fire"].set(fire)
        fire_state = fire
    if fire and not args.no_model_pose:
        P = poses_world()
        for k, r in enumerate(ROBOTS):
            p = P[k]
            r["attr_pt"].set([float(p[0]), float(p[1]), float(p[2])])
            r["attr_pr"].set([float(p[3]), float(p[4]), float(p[5]), float(p[6])])  # quatd input is x y z w
    if args.odom == "wheel":
        wheel_odom(fire)
    if fire and args.odom_2d:  # [S5b] same instant as the /model pose (P read above unless --no-model-pose)
        truth2d_odom(None if args.no_model_pose else P)
    drive()
    if fview is not None:
        follow()
    simulation_app.update()
    frames += 1
    win["f"] += 1
    now = time.time()
    if (pose_log or pose_jsonl) and st >= next_plog:
        next_plog = st + 1.0 / args.pose_log_hz
        P = poses_world()
        stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        snap = {}
        for k, r in enumerate(ROBOTS):
            x, y, yd = float(P[k][0]) - args.map_offset[0], float(P[k][1]) - args.map_offset[1], math.degrees(yaw_of(P[k][3:7]))
            snap[f"r{r['mid']}"] = [round(x, 4), round(y, 4), round(yd, 2)]
            if pose_log:
                pose_log.write(f"{stamp} r{r['mid']} {x:.3f} {y:.3f} {yd:.1f}\n")
        if pose_jsonl:
            pose_jsonl.write(json.dumps({"wall": round(now, 3), "sim": round(st, 3), "poses": snap}) + "\n")
    if args.box_dir and now - last_box > 0.5:
        last_box = now
        box_poll()
    if now - win["t"] >= args.report_sec:
        sim = SimulationManager.get_simulation_time()
        rep = {"wall": round(now - t0, 1), "sim": round(sim, 2), "rtf": round((sim - win["s"]) / (now - win["t"]), 4),
               "fps": round(win["f"] / (now - win["t"]), 1),
               "cpu_pct_one_core": round(100 * (cpu_s() - win["c"]) / (now - win["t"]), 1), "late_frames": late}
        reports.append(rep)
        print("[fleet] RTF " + json.dumps(rep), flush=True)
        win = {"t": now, "c": cpu_s(), "s": sim, "f": 0}
        late = 0
    nxt += dt
    d = nxt - time.time()
    if d > 0:
        time.sleep(d)
    else:
        late += 1
        if -d > 0.5:  # fell far behind (stall): do not try to catch up with a burst
            nxt = time.time()

w = time.time() - t0
sim = SimulationManager.get_simulation_time() - s0
steady = reports[1:] if len(reports) > 2 else reports
res = {"robots": N, "mids": [r["mid"] for r in ROBOTS], "domains": [r["domain"] for r in ROBOTS], "wall_s": round(w, 1),
       "sim_s": round(sim, 2), "rtf": round(sim / w, 4), "fps": round(frames / w, 1),
       "cpu_pct_one_core_total": round(100 * (cpu_s() - c0) / w, 1),
       "cpu_pct_one_core_steady": round(sum(x["cpu_pct_one_core"] for x in steady) / max(1, len(steady)), 1),
       "rtf_steady": round(sum(x["rtf"] for x in steady) / max(1, len(steady)), 4),
       "maxrss_mb": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 0), "reports": reports,
       "config": {k: v for k, v in vars(args).items() if k not in ("robot",)}}
print("[fleet] RESULT " + json.dumps({k: v for k, v in res.items() if k not in ("reports", "config")}), flush=True)
if args.stats_out:
    json.dump(res, open(args.stats_out, "w"), indent=1)
for f in (pose_log, pose_jsonl):
    if f:
        f.close()
app_utils.stop()
simulation_app.close()
