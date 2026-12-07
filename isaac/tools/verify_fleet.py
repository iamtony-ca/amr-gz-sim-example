#!/usr/bin/env python3
"""Contract check for run_fleet.py (system ROS 2 jazzy + rmw_cyclonedds_cpp; source tools/ros_env.sh first).

One rclpy Context per robot domain. For every robot:
  1. topic rates (wall + header-stamp based), frame ids, LaserScan geometry vs the gz contract;
  2. scan vs ground truth: ray-cast both lidars against the SDF walls (+ other robots' scan skirts) from /model/rN/pose,
     compare per beam (also with the mirrored angle convention, so a wrong roll=pi handling shows up);
  3. drive: per-robot /cmd_vel phases (different command per robot -> domain isolation), compare
     commanded vs achieved speed (ground truth), odom vs ground truth (expressed in the spawn frame), direction;
  4. optional --hold S: stay subscribed to everything (passive load like the field stack) for S wall seconds.
usage: python3 verify_fleet.py --robot 1:150 --robot 2:151 ... [--out result.json] [--hold 60]
"""
import argparse
import json
import math
import os
import statistics as stats
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument("--robot", action="append", required=True, metavar="MID:DOMAIN")
ap.add_argument("--world-sdf", default="/isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example/mobile_robot_gz_sim/worlds/net_grid34.sdf")
ap.add_argument("--skirt", type=float, default=0.43, help="other robots' scan-plane collider edge (m)")
ap.add_argument("--robot-shape", choices=["skirt", "cad", "simple"], default="skirt",
                help="what other robots look like to the expected-scan ray cast: skirt = --skirt square (gz model), "
                     "cad = exact section of the CAD scan band at the beam height (run_fleet --robot-model cad), "
                     "simple = [S6] B section from amr_sim_robots/spec/simple.yaml (core boxes + housing cylinders)")
ap.add_argument("--spec", default=None, help="[S6] simple: spec/simple.yaml (default: SW snapshot or SR amr_sim_robots)")
ap.add_argument("--cad-tris", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "robot_cad", "scanband_gz_tris.npy"))
ap.add_argument("--scan-z", type=float, default=0.190, help="lidar height for the CAD section")
ap.add_argument("--self-hit-range", type=float, default=0.30, help="count beams shorter than this (own body hits)")
ap.add_argument("--rate-sec", type=float, default=10.0)
ap.add_argument("--hold", type=float, default=0.0)
ap.add_argument("--out", default=None)
ap.add_argument("--no-drive", action="store_true")
args = ap.parse_args()

ROB = []
for s in args.robot:
    mid, dom = s.split(":")
    ROB.append({"mid": int(mid), "domain": int(dom)})

# ---------------------------------------------------------------- world (same parse as run_fleet.py, yaw-only boxes)
def walls(path):
    w = ET.parse(path).getroot().find("world")
    out = []
    for m in w.findall("model"):
        if m.get("name") == "ground_plane":
            continue
        mp = [float(v) for v in (m.findtext("pose") or "0 0 0 0 0 0").split()]
        for c in m.iter("collision"):
            b = c.find("geometry/box/size")
            if b is None:
                continue
            sx, sy, sz = (float(v) for v in b.text.split())
            out.append((mp[0], mp[1], mp[5], sx, sy))  # link/collision poses are identity in these worlds
    return out


WALLS = walls(args.world_sdf)


def ray_box(ox, oy, dx, dy, cx, cy, yaw, sx, sy):
    """distance along unit ray to an oriented rectangle (slab method), inf if none; ignores hits from inside."""
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx, ly = c * (ox - cx) - s * (oy - cy), s * (ox - cx) + c * (oy - cy)
    ldx, ldy = c * dx - s * dy, s * dx + c * dy
    tmin, tmax = -1e9, 1e9
    for o, d, h in ((lx, ldx, sx / 2), (ly, ldy, sy / 2)):
        if abs(d) < 1e-12:
            if abs(o) > h:
                return math.inf
            continue
        t1, t2 = (-h - o) / d, (h - o) / d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
    if tmax < max(tmin, 0.0):
        return math.inf
    return tmin if tmin > 0 else math.inf


# ---------------------------------------------------------------- CAD section (exact: triangle/plane intersection)
CAD_SEG = None
if args.robot_shape == "cad":
    import numpy as np
    T = np.load(args.cad_tris).astype(np.float64)  # (n,3,3) base_link frame
    z = T[:, :, 2] - args.scan_z
    segs = []
    for tri, zz in zip(T, z):
        if zz.min() > 0 or zz.max() < 0:
            continue
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if (zz[a] > 0) != (zz[b] > 0):
                t = zz[a] / (zz[a] - zz[b])
                pts.append(tri[a, :2] + t * (tri[b, :2] - tri[a, :2]))
        if len(pts) == 2:
            segs.append((*pts[0], *pts[1]))
    CAD_SEG = np.array(segs)
    print(f"[verify] CAD section at z {args.scan_z}: {len(CAD_SEG)} segments from {args.cad_tris}", flush=True)
elif args.robot_shape == "simple":  # [S6] same segment form, from the B spec (amr_sim_robots/tools/robot_b_geom.py)
    _h = os.path.dirname(os.path.abspath(__file__))
    _sp = args.spec or next((c for c in (os.path.join(_h, "..", "..", "src", "amr-gz-sim-example", "amr_sim_robots", "spec", "simple.yaml"),
                                         os.path.join(_h, "..", "..", "amr_sim_robots", "spec", "simple.yaml")) if os.path.isfile(c)), None)
    if not _sp:
        sys.exit("--robot-shape simple: spec/simple.yaml not found (--spec)")
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(_sp))), "tools"))
    import yaml
    import robot_b_geom
    CAD_SEG = robot_b_geom.shapes_segs(robot_b_geom.b_shapes(yaml.safe_load(open(_sp)), args.scan_z))
    print(f"[verify] simple (B) section at z {args.scan_z}: {len(CAD_SEG)} segments from {_sp}", flush=True)


def ray_segs(ox, oy, th, poses):
    """min distance along rays (angles th, array) to the CAD sections of robots at poses [(x,y,yaw)]; inf if none."""
    import numpy as np
    best = np.full(len(th), np.inf)
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    for x, y, yaw in poses:
        c, s = math.cos(yaw), math.sin(yaw)
        ax = x + c * CAD_SEG[:, 0] - s * CAD_SEG[:, 1]
        ay = y + s * CAD_SEG[:, 0] + c * CAD_SEG[:, 1]
        bx = x + c * CAD_SEG[:, 2] - s * CAD_SEG[:, 3]
        by = y + s * CAD_SEG[:, 2] + c * CAD_SEG[:, 3]
        ex, ey = (bx - ax)[None, :], (by - ay)[None, :]
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((ax - ox)[None, :] * ey - (ay - oy)[None, :] * ex) / den
            u = ((ax - ox)[None, :] * dy - (ay - oy)[None, :] * dx) / den
        ok = (np.abs(den) > 1e-12) & (t > 1e-9) & (u >= 0) & (u <= 1)
        t = np.where(ok, t, np.inf)
        best = np.minimum(best, t.min(axis=1))
    return best


LIDARS = {"f_scan": ("front_laser_link", 0.218, -0.218, -0.25 * math.pi), "b_scan": ("back_laser_link", -0.218, 0.218, 0.75 * math.pi)}


def expected_scan(scan, pose, others, sign):
    """sign=-1: mount roll=pi (beam angle a about the flipped sensor z -> base angle mount_yaw - a), +1 = upright."""
    _, mx, my, myaw = LIDARS[scan["topic"]]
    x, y, yaw = pose
    ox, oy = x + math.cos(yaw) * mx - math.sin(yaw) * my, y + math.sin(yaw) * mx + math.cos(yaw) * my
    boxes = list(WALLS) + ([(p[0], p[1], p[2], args.skirt, args.skirt) for p in others] if CAD_SEG is None else [])
    exp, is_robot = [], []
    ths = [yaw + myaw + sign * (scan["angle_min"] + i * scan["inc"]) for i in range(scan["n"])]
    for th in ths:
        dx, dy = math.cos(th), math.sin(th)
        exp.append(min((ray_box(ox, oy, dx, dy, *b) for b in boxes), default=math.inf))
    if CAD_SEG is not None and others:
        import numpy as np
        dr = ray_segs(ox, oy, np.array(ths), others)
        is_robot = [bool(r < e) for r, e in zip(dr, exp)]
        exp = [min(r, e) for r, e in zip(dr, exp)]
    elif others:  # skirt boxes are part of `boxes`: mark beams whose hit is a skirt
        sk = [(p[0], p[1], p[2], args.skirt, args.skirt) for p in others]
        is_robot = [math.isfinite(e) and min(ray_box(ox, oy, math.cos(th), math.sin(th), *b) for b in sk) <= e + 1e-9
                    for th, e in zip(ths, exp)]
    return exp, is_robot


def compare(meas, exp_isr, rmin, rmax):
    exp, is_robot = exp_isr
    out = compare1(meas, exp, rmin, rmax)
    out["self_hits_lt_%.2f" % args.self_hit_range] = sum(1 for m in meas if math.isfinite(m) and rmin <= m < args.self_hit_range)
    if any(is_robot):
        sel = [i for i, f in enumerate(is_robot) if f]
        out["robot_beams"] = compare1([meas[i] for i in sel], [exp[i] for i in sel], rmin, rmax)
        errs = sorted(abs(meas[i] - exp[i]) for i in sel if math.isfinite(meas[i]) and rmin <= meas[i] <= rmax)
        if errs:
            out["robot_beams"]["max_abs_err"] = round(errs[-1], 4)
            out["robot_beams"]["frac_within_1cm"] = round(sum(e < 0.01 for e in errs) / len(errs), 3)
    return out


def compare1(meas, exp, rmin, rmax):
    errs, miss, ghost, gmin = [], 0, 0, math.inf
    for m, e in zip(meas, exp):
        mv = math.isfinite(m) and rmin <= m <= rmax
        ev = math.isfinite(e) and rmin <= e <= rmax
        if mv and ev:
            errs.append(abs(m - e))
        elif ev and not mv:
            miss += 1
        elif mv and not ev:
            ghost += 1
            gmin = min(gmin, m)
    if not errs:
        return {"n": 0, "miss": miss, "ghost": ghost, "ghost_min_range": round(gmin, 3) if ghost else None}
    errs.sort()
    return {"n": len(errs), "median_abs_err": round(errs[len(errs) // 2], 4), "p95_abs_err": round(errs[int(0.95 * (len(errs) - 1))], 4),
            "frac_within_3cm": round(sum(e < 0.03 for e in errs) / len(errs), 3), "miss": miss, "ghost": ghost,
            "ghost_min_range": round(gmin, 3) if ghost else None}


# ---------------------------------------------------------------- ROS
def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
execs = []
for r in ROB:
    ctx = Context()
    rclpy.init(context=ctx, domain_id=r["domain"])
    n = Node(f"verify_fleet_r{r['mid']}", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(n)
    execs.append(ex)
    r.update(node=n, ctx=ctx, log={k: [] for k in ("clock", "odom", "tf", "f_scan", "b_scan", "imu", "joint_states", "pose")},
             last={}, rec=True)

    def mk(r, key):
        def cb(m):
            r["last"][key] = m
            if r["rec"]:
                h = getattr(m, "header", None)
                if key == "clock":
                    st = m.clock.sec + m.clock.nanosec * 1e-9
                elif key in ("tf", "pose"):
                    st = stamp(m.transforms[0].header) if m.transforms else math.nan
                else:
                    st = stamp(h)
                r["log"][key].append((time.time(), st))
            if key == "tf":
                for t in m.transforms:
                    r.setdefault("tf_pairs", set()).add((t.header.frame_id, t.child_frame_id))
            if key == "pose":
                for t in m.transforms:
                    r.setdefault("pose_frames", set()).add((t.header.frame_id, t.child_frame_id))
        return cb

    n.create_subscription(Clock, "/clock", mk(r, "clock"), 10)
    n.create_subscription(Odometry, "/odom", mk(r, "odom"), rel)
    n.create_subscription(TFMessage, "/tf", mk(r, "tf"), rel)
    n.create_subscription(LaserScan, "/f_scan", mk(r, "f_scan"), qos_profile_sensor_data)
    n.create_subscription(LaserScan, "/b_scan", mk(r, "b_scan"), qos_profile_sensor_data)
    n.create_subscription(Imu, "/imu", mk(r, "imu"), qos_profile_sensor_data)
    n.create_subscription(JointState, "/joint_states", mk(r, "joint_states"), rel)
    n.create_subscription(TFMessage, f"/model/r{r['mid']}/pose", mk(r, "pose"), qos_profile_sensor_data)
    r["pub"] = n.create_publisher(Twist, "/cmd_vel", 10)


def spin(wall_s, cmds=None):
    t_end = time.time() + wall_s
    last_pub = 0.0
    while time.time() < t_end:
        if cmds is not None and time.time() - last_pub > 0.05:  # 20 Hz like velocity_modifier
            last_pub = time.time()
            for r in ROB:
                v, w = cmds.get(r["mid"], (0.0, 0.0))
                m = Twist()
                m.linear.x, m.angular.z = float(v), float(w)
                r["pub"].publish(m)
        for ex in execs:
            ex.spin_once(timeout_sec=0.0)
        time.sleep(0.001)


def sim_now():
    c = ROB[0]["last"].get("clock")
    return c.clock.sec + c.clock.nanosec * 1e-9 if c else None


def spin_sim(sim_s, cmds=None):
    while sim_now() is None:
        spin(0.1, cmds)
    t_end = sim_now() + sim_s
    while sim_now() < t_end:
        spin(0.02, cmds)


def truth(r):
    m = r["last"]["pose"].transforms[0].transform
    return (m.translation.x, m.translation.y, yaw_q(m.rotation))


def odom(r):
    o = r["last"]["odom"]
    p = o.pose.pose
    return (p.position.x, p.position.y, yaw_q(p.orientation), o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


RES = {"robots": {}}
# ---------------------------------------------------------------- 1. rates
print(f"[verify] collecting {args.rate_sec}s of topics on domains {[r['domain'] for r in ROB]}", flush=True)
spin(2.0)
for r in ROB:
    for k in r["log"]:
        r["log"][k] = []
spin(args.rate_sec)
for r in ROB:
    rr = RES["robots"][f"r{r['mid']}"] = {"domain": r["domain"], "rates": {}}
    for k, L in r["log"].items():
        if len(L) < 2:
            rr["rates"][k] = {"msgs": len(L)}
            continue
        wall_hz = (len(L) - 1) / (L[-1][0] - L[0][0])
        st = [x[1] for x in L if math.isfinite(x[1])]
        st_hz = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 1 and st[-1] > st[0] else None
        rr["rates"][k] = {"msgs": len(L), "wall_hz": round(wall_hz, 2), "stamp_hz": round(st_hz, 2) if st_hz else None}
        if k in ("f_scan", "b_scan") and len(st) > 2:  # header-stamp spacing (PhysX lidar quantisation at 30 Hz)
            dts = sorted(round(b - a, 4) for a, b in zip(st, st[1:]))
            rr["rates"][k]["stamp_dt_min_max"] = [dts[0], dts[-1]]
            rr["rates"][k]["stamp_dt_hist"] = {str(v): dts.count(v) for v in sorted(set(dts))[:6]}
    o = r["last"].get("odom")
    rr["odom_frames"] = [o.header.frame_id, o.child_frame_id] if o else None
    rr["tf_pairs"] = sorted(map(list, r.get("tf_pairs", [])))
    rr["pose_frames"] = sorted(map(list, r.get("pose_frames", [])))
    js = r["last"].get("joint_states")
    rr["joint_names"] = list(js.name) if js else None
    im = r["last"].get("imu")
    rr["imu"] = {"frame": im.header.frame_id, "acc": [round(im.linear_acceleration.x, 3), round(im.linear_acceleration.y, 3),
                 round(im.linear_acceleration.z, 3)]} if im else None
    for t in ("f_scan", "b_scan"):
        s = r["last"].get(t)
        if s:
            rr[t] = {"frame": s.header.frame_id, "n": len(s.ranges), "angle_min": round(s.angle_min, 5), "angle_max": round(s.angle_max, 5),
                     "inc": round(s.angle_increment, 6), "range_min": s.range_min, "range_max": s.range_max,
                     "scan_time": round(s.scan_time, 4), "intensities": len(s.intensities)}
    print(f"[verify] r{r['mid']} dom {r['domain']}: " + json.dumps({k: rr[k] for k in ("rates", "odom_frames", "tf_pairs", "pose_frames")}), flush=True)
    print(f"[verify] r{r['mid']} scans " + json.dumps({k: rr.get(k) for k in ("f_scan", "b_scan", "imu", "joint_names")}), flush=True)


# ---------------------------------------------------------------- 2. scan vs walls
def scan_check(tag):
    poses = {r["mid"]: truth(r) for r in ROB}
    for r in ROB:
        others = [p for m, p in poses.items() if m != r["mid"]]
        out = {}
        for t in ("f_scan", "b_scan"):
            if t not in r["last"]:  # RTX lidar publishes nothing when no beam has a return (open floor)
                out[t] = {"msgs": 0}
                continue
            s = r["last"][t]
            sc = {"topic": t, "n": len(s.ranges), "angle_min": s.angle_min, "inc": s.angle_increment}
            meas = list(s.ranges)
            out[t] = {"roll_pi": compare(meas, expected_scan(sc, poses[r["mid"]], others, -1), s.range_min, s.range_max),
                      "upright": compare(meas, expected_scan(sc, poses[r["mid"]], others, +1), s.range_min, s.range_max)}
        RES["robots"][f"r{r['mid']}"].setdefault("scan_vs_walls", {})[tag] = out
        print(f"[verify] r{r['mid']} scan_vs_walls[{tag}] pose={tuple(round(v, 3) for v in poses[r['mid']])} " + json.dumps(out), flush=True)


spin(0.5)
scan_check("spawn")

# ---------------------------------------------------------------- 3. drive
PHASES = [("fwd", 4.0, {1: (0.5, 0.0), 2: (0.3, 0.0), 3: (0.0, 0.8)}),
          ("stop1", 2.0, {}),
          ("turn", 3.0, {1: (0.0, 1.0), 2: (0.2, 0.3), 3: (0.0, 0.0)}),
          ("stop2", 2.0, {})]
if not args.no_drive:
    spin(0.5)
    o0 = {r["mid"]: odom(r) for r in ROB}
    g0 = {r["mid"]: truth(r) for r in ROB}
    for name, dur, cmds in PHASES:
        tsim0 = sim_now()
        gs = {r["mid"]: truth(r) for r in ROB}
        samples = {r["mid"]: [] for r in ROB}
        t_end = tsim0 + dur
        while sim_now() < t_end:
            spin(0.02, cmds)
            for r in ROB:
                js = r["last"].get("joint_states")
                samples[r["mid"]].append((sim_now(), truth(r), odom(r), list(js.velocity) if js else None))
        for r in ROB:
            mid = r["mid"]
            g1, o1 = truth(r), odom(r)
            # achieved speed from the 2nd half of the phase (after acceleration)
            S = samples[mid]
            h = [x for x in S if x[0] >= tsim0 + dur / 2]
            v_ach = w_ach = None
            if len(h) > 2 and h[-1][0] > h[0][0]:
                dt = h[-1][0] - h[0][0]
                (xa, ya, ta), (xb, yb, tb) = h[0][1], h[-1][1]
                hd = math.atan2(yb - ya, xb - xa)
                v_ach = math.hypot(xb - xa, yb - ya) / dt * (1 if abs(wrap(hd - ta)) < math.pi / 2 else -1)
                w_ach = wrap(tb - ta) / dt
            # odom vs truth, both relative to the spawn pose in the spawn frame
            x0, y0, t0 = g0[mid]
            c, s = math.cos(-t0), math.sin(-t0)
            gx, gy = c * (g1[0] - x0) - s * (g1[1] - y0), s * (g1[0] - x0) + c * (g1[1] - y0)
            ox, oy = o1[0] - o0[mid][0], o1[1] - o0[mid][1]
            rec = {"cmd": cmds.get(mid, (0.0, 0.0)), "sim_dur": round(sim_now() - tsim0, 2),
                   "v_achieved": round(v_ach, 3) if v_ach is not None else None, "w_achieved": round(w_ach, 3) if w_ach is not None else None,
                   "truth_world_delta": [round(g1[0] - gs[mid][0], 3), round(g1[1] - gs[mid][1], 3), round(wrap(g1[2] - gs[mid][2]), 3)],
                   "odom_twist_end": [round(o1[3], 3), round(o1[4], 3), round(o1[5], 3)],
                   "odom_vs_truth_err": [round(ox - gx, 4), round(oy - gy, 4), round(wrap((o1[2] - o0[mid][2]) - wrap(g1[2] - t0)), 4)],
                   "odom_abs": [round(o1[0], 3), round(o1[1], 3), round(o1[2], 3)],
                   "js_vel_end": [round(v, 3) for v in r["last"]["joint_states"].velocity] if r["last"].get("joint_states") else None}
            jv = [x[3] for x in h if x[3]]
            if jv:  # mean / std of each joint velocity over the 2nd half of the phase (single samples jitter)
                cols = list(zip(*jv))
                rec["js_vel_mean"] = [round(stats.fmean(c), 3) for c in cols]
                rec["js_vel_std"] = [round(stats.pstdev(c), 3) for c in cols]
            RES["robots"][f"r{mid}"].setdefault("drive", {})[name] = rec
            print(f"[verify] r{mid} drive[{name}] " + json.dumps(rec), flush=True)
    RES["odom_at_start"] = {f"r{m}": [round(v, 4) for v in o] for m, o in o0.items()}
    spin(0.5)
    scan_check("after_drive")

if args.hold > 0:
    print(f"[verify] holding subscriptions for {args.hold}s", flush=True)
    for r in ROB:
        r["rec"] = False
    spin(args.hold)
if args.out:
    json.dump(RES, open(args.out, "w"), indent=1)
for r in ROB:
    r["node"].destroy_node()
    rclpy.shutdown(context=r["ctx"])
print("[verify] done", flush=True)
