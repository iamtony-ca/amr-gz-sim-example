#!/usr/bin/env python3
"""[S6 c7] 구동 시험 (Nav2 없음, cmd_vel 직접). 로봇 하나의 도메인에서 /cmd_vel 을 20 Hz 로 내고 참값 (/model/r<MID>/pose) 과
/odom 을 받아 단계마다 비를 낸다 (설계 S6_DESIGN.md 4.3절). gz·Isaac 둘 다 (같은 토픽 계약).

  python3 drive_test.py --mid 1 --domain 195 --out <json> [--csv <csv>] [--phases rot,straight,decel,still]
단계 (sim 시간):
  rot   w = ±0.5, ±1.0, ±2.0 rad/s 각 10 s (사이 정지 2 s): 참값 yaw 율 / 명령 (뒤 6 s), 중심 이동 최대, odom yaw / 참값 yaw (뒤 6 s)
  straight v = 0.5, 1.0 m/s 각 8 s (사이 정지 3 s): 참값 속도 / 명령 (뒤 4 s), odom 거리 / 참값 거리 (단계 전체)
  decel 1.0 m/s 6 s → 0: 가속+급감속 전체의 odom 거리 / 참값 거리 (미끄럼 지표; 멈춤 구간만의 비는 30 Hz 표본 시각 차로
        +10 % 까지 흔들려 참고만), 멈춤 거리, 최대 pitch·roll, 정지까지 시간
  still 정지 20 s: roll·pitch 표준편차, base z 변화
합격 (설계 4.3): 회전 1 ± 2 %, 중심 이동 ≤ 2 cm, (gz) odom/참값 yaw 1 ± 1 %; 직진 1 ± 2 %; 급감속 바퀴(odom) 거리 대 참값 ≤ 2 %;
  정지 roll·pitch 표준편차 ≤ 0.05°, z 변화 ≤ 1 mm. 판정은 이 도구가 하지 않고 숫자만 낸다 (보고서가 한다).
"""
import argparse
import csv
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--mid", type=int, default=1)
ap.add_argument("--domain", type=int, required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--csv", default=None)
ap.add_argument("--phases", default="still,rot,straight,decel")
ap.add_argument("--wait", type=float, default=60.0, help="참값·odom·clock 첫 메시지를 기다리는 벽시계 초")
a = ap.parse_args()
if not 190 <= a.domain <= 199:
    raise SystemExit(f"도메인 {a.domain} 는 도구 구역 (190–199) 밖")

ctx = Context()
rclpy.init(context=ctx, domain_id=a.domain)
node = Node(f"s6_drive_test_r{a.mid}", context=ctx)
ex = SingleThreadedExecutor(context=ctx)
ex.add_node(node)
S = {"clock": None, "pose": None, "odom": None}
ROWS = []


def rpy(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def cb_clock(m):
    S["clock"] = m.clock.sec + m.clock.nanosec * 1e-9


def cb_pose(m):
    if m.transforms:
        t = m.transforms[0].transform
        S["pose"] = (t.translation.x, t.translation.y, t.translation.z, *rpy(t.rotation))


def cb_odom(m):
    p = m.pose.pose
    S["odom"] = (p.position.x, p.position.y, rpy(p.orientation)[2], m.twist.twist.linear.x, m.twist.twist.angular.z)


node.create_subscription(Clock, "/clock", cb_clock, 10)
node.create_subscription(TFMessage, f"/model/r{a.mid}/pose", cb_pose, qos_profile_sensor_data)
node.create_subscription(Odometry, "/odom", cb_odom, 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)
t0 = time.time()
while (S["clock"] is None or S["pose"] is None or S["odom"] is None) and time.time() - t0 < a.wait:
    ex.spin_once(timeout_sec=0.05)
if S["clock"] is None or S["pose"] is None or S["odom"] is None:
    raise SystemExit(f"첫 메시지 없음: {[k for k, v in S.items() if v is None]}")


def run(name, dur, v, w):
    """sim dur 초 동안 (v, w) 를 20 Hz (벽시계) 로 낸다. 30 Hz 쯤 표본 (sim t, 참값, odom) 을 모은다."""
    rows, last_pub, last_rec = [], 0.0, -1.0
    ts = S["clock"]
    while S["clock"] - ts < dur:
        now = time.time()
        if now - last_pub > 0.05:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            pub.publish(m)
            last_pub = now
        ex.spin_once(timeout_sec=0.005)
        if S["clock"] - last_rec >= 0.03:
            last_rec = S["clock"]
            rows.append((S["clock"] - ts, *S["pose"], *S["odom"]))
            ROWS.append((name, S["clock"], v, w, *S["pose"], *S["odom"]))
    return rows


def unwrap(vals):
    out, off = [vals[0]], 0.0
    for p, q in zip(vals[:-1], vals[1:]):
        d = q - p
        if d > math.pi:
            off -= 2 * math.pi
        elif d < -math.pi:
            off += 2 * math.pi
        out.append(q + off)
    return out


def seg(rows, t_from):
    return [r for r in rows if r[0] >= t_from]


RES = {"mid": a.mid, "domain": a.domain, "phases": {}}
for ph in a.phases.split(","):
    if ph == "still":
        rows = run("still", 20.0, 0.0, 0.0)
        h = seg(rows, 5.0)
        rr = [math.degrees(r[4]) for r in h]
        pp = [math.degrees(r[5]) for r in h]
        zz = [r[3] for r in h]
        mean = lambda x: sum(x) / len(x)  # noqa: E731
        sd = lambda x: math.sqrt(sum((v - mean(x)) ** 2 for v in x) / len(x))  # noqa: E731
        RES["phases"]["still"] = {"roll_mean_deg": round(mean(rr), 5), "pitch_mean_deg": round(mean(pp), 5),
                                  "roll_sd_deg": round(sd(rr), 5), "pitch_sd_deg": round(sd(pp), 5),
                                  "z_mean": round(mean(zz), 6), "z_range_mm": round((max(zz) - min(zz)) * 1e3, 4), "n": len(h)}
    elif ph == "rot":
        out = {}
        for w in (0.5, -0.5, 1.0, -1.0, 2.0, -2.0):
            rows = run(f"rot{w:+.1f}", 10.0, 0.0, w)
            h = seg(rows, 4.0)
            ty = unwrap([r[6] for r in h])
            oy = unwrap([r[9] for r in h])
            dt = h[-1][0] - h[0][0]
            x0, y0 = rows[0][1], rows[0][2]
            drift = max(math.hypot(r[1] - x0, r[2] - y0) for r in rows)
            out[f"{w:+.1f}"] = {"truth_rate": round((ty[-1] - ty[0]) / dt, 5), "truth_over_cmd": round((ty[-1] - ty[0]) / dt / w, 5),
                                "odom_over_truth": round((oy[-1] - oy[0]) / (ty[-1] - ty[0]), 5),
                                "center_drift_max_m": round(drift, 4), "dt": round(dt, 2),
                                "pitch_max_deg": round(max(abs(math.degrees(r[5])) for r in rows), 4),
                                "roll_max_deg": round(max(abs(math.degrees(r[4])) for r in rows), 4)}
            run("stop", 2.0, 0.0, 0.0)
        RES["phases"]["rot"] = out
    elif ph == "straight":
        out = {}
        for v in (0.5, 1.0):
            rows = run(f"lin{v:.1f}", 8.0, v, 0.0)
            h = seg(rows, 4.0)
            dt = h[-1][0] - h[0][0]
            ds = math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2])
            dtr = math.hypot(rows[-1][1] - rows[0][1], rows[-1][2] - rows[0][2])
            dod = math.hypot(rows[-1][7] - rows[0][7], rows[-1][8] - rows[0][8])
            hd = [r[6] for r in rows]
            out[f"{v:.1f}"] = {"truth_speed": round(ds / dt, 5), "truth_over_cmd": round(ds / dt / v, 5),
                               "odom_dist_over_truth": round(dod / dtr, 5), "truth_dist": round(dtr, 4),
                               "heading_change_deg": round(math.degrees(unwrap(hd)[-1] - unwrap(hd)[0]), 4),
                               "pitch_max_deg": round(max(abs(math.degrees(r[5])) for r in rows), 4)}
            run("stop", 3.0, 0.0, 0.0)
            run("back", 8.0, -v, 0.0)   # 제자리로 (빈 월드라 필수는 아님)
            run("stop", 3.0, 0.0, 0.0)
        RES["phases"]["straight"] = out
    elif ph == "decel":
        pa, oa = S["pose"], S["odom"]   # 가속 앞 (정지 상태) — 거리 비는 가속+급감속 전체로 (30 Hz 표본 시각 차가 멈춤 거리 비를 키운다)
        run("acc", 6.0, 1.0, 0.0)
        p0 = S["pose"]
        o0 = S["odom"]
        rows = run("decel", 4.0, 0.0, 0.0)
        stop = next((r[0] for r in rows if abs(r[10]) < 0.005), None)
        dtr = math.hypot(rows[-1][1] - p0[0], rows[-1][2] - p0[1])
        dod = math.hypot(rows[-1][7] - o0[0], rows[-1][8] - o0[1])
        dta = math.hypot(rows[-1][1] - pa[0], rows[-1][2] - pa[1])
        doa = math.hypot(rows[-1][7] - oa[0], rows[-1][8] - oa[1])
        RES["phases"]["decel"] = {"truth_stop_dist": round(dtr, 4), "odom_stop_dist": round(dod, 4),
                                  "stop_odom_over_truth": round(dod / dtr, 5) if dtr > 0 else None,
                                  "accdec_truth_dist": round(dta, 4), "accdec_odom_over_truth": round(doa / dta, 5) if dta > 0 else None,
                                  "ideal_stop_dist_2.1": round(1.0 ** 2 / (2 * 2.1), 4),
                                  "odom_stop_time_s": round(stop, 3) if stop is not None else None,
                                  "pitch_max_deg": round(max(abs(math.degrees(r[5])) for r in rows), 4),
                                  "roll_max_deg": round(max(abs(math.degrees(r[4])) for r in rows), 4),
                                  "z_min": round(min(r[3] for r in rows), 5), "z_max": round(max(r[3] for r in rows), 5)}
        run("back", 6.0, -1.0, 0.0)
        run("stop", 3.0, 0.0, 0.0)
    print(f"[drive_test] {ph} {json.dumps(RES['phases'].get(ph))}", flush=True)
for _ in range(10):
    pub.publish(Twist())
    ex.spin_once(timeout_sec=0.02)
json.dump(RES, open(a.out, "w"), indent=1)
if a.csv:
    with open(a.csv, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["phase", "sim_t", "cmd_v", "cmd_w", "x", "y", "z", "roll", "pitch", "yaw", "ox", "oy", "oyaw", "ov", "ow"])
        w.writerows(ROWS)
node.destroy_node()
rclpy.shutdown(context=ctx)
print("[drive_test] done", flush=True)
