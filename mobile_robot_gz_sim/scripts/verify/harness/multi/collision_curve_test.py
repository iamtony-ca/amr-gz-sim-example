#!/usr/bin/env python3
"""[09-27] 곡선 후진(BT 최상단 후진 가지 → ReverseReedsShepp/A* → YieldFollowPath MPPI) 충돌 안전 시험.

r1 은 노선을 받아 **주행(DRIVING)이 시작된 뒤** pause(/controller_pause_flag, 1회성 트리거 → TRANSIENT_LOCAL)로 세워
BT 가 돌되 제자리에 있게 한다. (09-27 1차: 노선 전에 pause 를 걸었더니 출발 대기(READY)에 머물러 BT 가 돌지 않았다 — 무효)
곡선 후진은 fleet_decision 시험 입력(/fleet_decision/test_retreat, kind=yield)으로 낸다 — 실제 규칙과 같은 입구
(_yield_publish → 하트비트 → BT)이다. 충돌 방지는 BT 후진 경로 계획(global costmap)과 MPPI(local costmap)가 맡는다.

    ROS_DOMAIN_ID=43 python3 collision_curve_test.py --run <판 폴더>

C1 곡선 후진(0.8 m) 2 s 뒤 뒷면 0.25 m 뒤에 상자 출현
C2 같은 방식으로 0.12 m 뒤에 출현
C3 r2 가 뒤에서 0.2 m/s 로 다가옴(간격 0.4 m 에서 스스로 정지 — gz 명령 도구 지연 0.3~0.5 s 를 감안) + r1 곡선 후진
gz 참값 자세로 간격을 20 Hz 로 잰다. 결과는 --run 폴더의 collision_curve.txt.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String
from rclpy.action import ActionClient
from rclpy.duration import Duration
from nav2_msgs.action import DriveOnHeading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_logger                                                       # noqa: E402
from collision_backup_test import (HALF, gz_spawn, gz_remove, gz_cmd_vel,  # noqa: E402
                                   pose, rear_gap_to_face)


def body_gap(p, q):
    """[09-27] 두 로봇 몸체(0.63 m 정사각형) 사이 거리 — 분리축(SAT). 겹치면 음수.
    '뒤쪽 방향 투영' 은 로봇이 방향을 틀면 의미가 없어진다(C3 1차의 −0.705 m 는 계산 오류였다)."""
    def corners(r):
        x, y, th = r
        c, s_ = math.cos(th), math.sin(th)
        return [(x + c * a - s_ * b, y + s_ * a + c * b) for a, b in ((HALF, HALF), (HALF, -HALF), (-HALF, -HALF), (-HALF, HALF))]
    A, B = corners(p), corners(q)
    best = -1e9
    for P, Q in ((A, B), (B, A)):
        for i in range(4):
            x1, y1 = P[i]
            x2, y2 = P[(i + 1) % 4]
            nx, ny = y2 - y1, -(x2 - x1)
            L = math.hypot(nx, ny)
            nx, ny = nx / L, ny / L
            pa = [px * nx + py * ny for px, py in P]
            qb = [qx * nx + qy * ny for qx, qy in Q]
            best = max(best, max(min(qb) - max(pa), min(pa) - max(qb)))
    return best


def status_from_recorder(run):
    """[09-27] 판 기록기(r1.jsonl)의 마지막 robot_status. 시험 노드의 /robot_status 구독은 발견 타이밍에 따라
    한 판 동안 한 번도 못 받은 적이 있다(4차 무효) — 기록기 파일은 안정적이라 함께 본다."""
    fn = os.path.join(run, "r1.jsonl")
    try:
        with open(fn, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 65536))
            tail = f.read().decode("utf-8", "ignore").splitlines()
        for line in reversed(tail):
            if '"robot_status"' in line:
                return json.loads(line).get("value", "")
    except Exception:                                    # noqa: BLE001
        pass
    return ""


class C(Node):
    def __init__(self):
        super().__init__("collision_curve_test")
        tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pause_pub = self.create_publisher(Bool, "/controller_pause_flag", tl)
        self.test_pub = self.create_publisher(String, "/fleet_decision/test_retreat", 10)
        self._sub_status = ""
        self.run_dir = None
        self.dr = ActionClient(self, DriveOnHeading, "drive_on_heading")

    @property
    def status(self):
        return self._sub_status or (status_from_recorder(self.run_dir) if self.run_dir else "")

    def forward(self, dist):
        """[09-27] 시험 사이에 r1 을 원래 자리로 되돌린다(DriveOnHeading 도 충돌 검사를 한다). pause 중이라 BT 는 제자리 유지 중."""
        if dist < 0.03:
            return
        self.dr.wait_for_server(timeout_sec=5.0)
        g = DriveOnHeading.Goal()
        g.target.x = float(dist)
        g.speed = 0.1
        g.time_allowance = Duration(seconds=30.0).to_msg()
        f = self.dr.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        gh = f.result()
        if gh is not None and gh.accepted:
            r = gh.get_result_async()
            rclpy.spin_until_future_complete(self, r, timeout_sec=35.0)
        self.create_subscription(String, "/robot_status", lambda m: setattr(self, "_sub_status", m.data), 10)

    def spin_for(self, sec):
        t = time.time() + sec
        while time.time() < t:
            rclpy.spin_once(self, timeout_sec=0.05)

    def yield_and_wait(self, dist, timeout=30.0):
        p0 = pose("r1")
        self.test_pub.publish(String(data=json.dumps({"kind": "yield", "dist": dist})))
        t0 = time.time()
        last, t_still, moved = p0, time.time(), False
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            q = pose("r1")
            if math.hypot(q[0] - last[0], q[1] - last[1]) > 0.005:
                last, t_still, moved = q, time.time(), True
            elif time.time() - t_still > (3.0 if moved else 10.0):
                break
        back = -((pose("r1")[0] - p0[0]) * math.cos(p0[2]) + (pose("r1")[1] - p0[1]) * math.sin(p0[2]))
        self.repause()
        return moved, back

    def repause(self):
        """fleet_decision 은 곡선 후진을 시작할 때 pause 를 푼다(_yield_publish). 끝나면 다시 세운다."""
        self.pause_pub.publish(Bool(data=True))
        t = time.time() + 20
        last, t_still = pose("r1"), time.time()
        while time.time() < t:
            rclpy.spin_once(self, timeout_sec=0.1)
            q = pose("r1")
            if math.hypot(q[0] - last[0], q[1] - last[1]) > 0.005:
                last, t_still = q, time.time()
            elif self.status == "PAUSED" and time.time() - t_still > 1.5:
                return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--only", default="", help="C1,C2,C3 중 일부만")
    ap.add_argument("--c3-dist", type=float, default=1.0, help="C3 곡선 후진 거리")
    ap.add_argument("--c3-stop", type=float, default=0.35, help="C3 r2 가 멈추는 몸체 간격")
    a = ap.parse_args()
    for r in ("r1", "r2"):
        threading.Thread(target=pose_logger.reader, args=(r,), daemon=True).start()
    rclpy.init()
    n = C()
    n.run_dir = a.run
    out = []

    def log(s):
        print(s, flush=True)
        out.append(s)

    t_end = time.time() + 240
    while time.time() < t_end and n.status != "DRIVING":   # 주행이 시작돼야 BT 가 돈다
        n.spin_for(0.2)
    log(f"# 주행 시작 확인: {n.status}")
    if n.status != "DRIVING":
        # [09-27] 주행이 안 시작되면 BT 가 돌지 않아 곡선 후진이 실행되지 않는다 — 결과를 '안 부딪힘' 으로 적지 않고 무효로 끝낸다
        log("# [무효] 240 s 안에 주행이 시작되지 않았다 — 시험하지 않는다")
        with open(os.path.join(a.run, "collision_curve.txt"), "w") as f:
            f.write("\n".join(out) + "\n")
        return
    n.repause()                                          # 제자리에 세운다 — BT 는 계속 돈다
    n.spin_for(2.0)
    log(f"# collision_curve_test {time.strftime('%H:%M:%S')} r1 상태 {n.status} 자세 "
        f"{pose('r1')[0]:.2f},{pose('r1')[1]:.2f} {math.degrees(pose('r1')[2]):.1f}°, r2 {pose('r2')[0]:.2f},{pose('r2')[1]:.2f}")

    def sampler(fn, ev, rec):
        while not ev.is_set():
            q = pose("r1")
            if q:
                g = fn(q)
                if g is not None:
                    rec.append(g)
            time.sleep(0.05)

    def popup(tag, gap_pop, dist=0.8, delay=2.0):
        holder = {}

        def popper():
            time.sleep(delay)
            q = pose("r1")
            bx, by = -math.cos(q[2]), -math.sin(q[2])
            face = (q[0] + (HALF + gap_pop) * bx, q[1] + (HALF + gap_pop) * by)
            holder["face"] = face
            gz_spawn(f"cc_{tag}", face[0] + 0.15 * bx, face[1] + 0.15 * by,
                     0.7 if abs(bx) < 0.5 else 0.3, 0.3 if abs(bx) < 0.5 else 0.7)
        rec, ev = [], threading.Event()
        fn = lambda q: rear_gap_to_face(q, holder["face"]) if "face" in holder else None   # noqa: E731
        ts = threading.Thread(target=sampler, args=(fn, ev, rec), daemon=True)
        ts.start()
        tp = threading.Thread(target=popper, daemon=True)
        tp.start()
        moved, back = n.yield_and_wait(dist)
        tp.join()
        if not moved:
            log(f"[{tag}] [무효] 곡선 후진이 실행되지 않았다(이동 0) — 판정하지 않는다")
            gz_remove(f"cc_{tag}")
            return
        n.spin_for(1.0)
        ev.set()
        n.forward(back)                                  # 다음 시험을 위해 원래 자리로
        n.spin_for(1.0)
        log(f"[{tag}] 곡선 후진 {dist} m, {delay:.0f} s 뒤 뒷면 {gap_pop:.2f} m 뒤에 상자 → 후진 {back:.2f} m, "
            f"최소 간격 {min(rec) if rec else float('nan'):.3f} m, 판정 {'충돌' if rec and min(rec) <= 0.005 else '안 부딪힘'}"
            f"{' (0.1 m 미만 — 갑작스러운 출현·접근은 충돌만 판정, 참고용)' if rec and 0.005 < min(rec) < 0.1 else ''}")
        gz_remove(f"cc_{tag}")
        n.spin_for(2.0)

    only = [x for x in a.only.split(",") if x]
    if not only or "C1" in only:
        popup("C1_popup_0.25", 0.25)
    if not only or "C2" in only:
        popup("C2_popup_0.12", 0.12)
    if only and "C3" not in only:
        n.pause_pub.publish(Bool(data=False))
        with open(os.path.join(a.run, "collision_curve.txt"), "w") as f:
            f.write("\n".join(out) + "\n")
        return

    # C3: r2 가 뒤에서 다가옴
    def gap12(q1):
        return body_gap(q1, pose("r2"))
    # [09-27] 후퇴 목표가 r2 와 겹치지 않게 간격을 먼저 확보한다(5차 C3 무효 원인)
    need = 1.1
    for _ in range(3):
        g = gap12(pose("r1"))
        if g >= need:
            break
        n.forward(need - g + 0.05)
        n.spin_for(1.0)
    log(f"# C3 준비: r1-r2 간격 {gap12(pose('r1')):.2f} m (필요 {need:.2f} m)")
    g0 = gap12(pose("r1"))
    # [09-27] r2 는 r2 도메인의 ROS /cmd_vel 을 20 Hz 로 내는 도우미가 몬다(gz CLI 는 0.3~0.5 s 늦어 못 세웠다).
    # r2 는 r1 의 후진 경로 안(몸체 간격 a.c3_stop m)에 멈춘다 → r1 은 목표에 닿기 전에 r2 를 보고 멈춰야 한다.
    import subprocess
    trig = os.path.join(a.run, "c3_go")
    if os.path.exists(trig):
        os.remove(trig)
    env = dict(os.environ, ROS_DOMAIN_ID="44")
    drv = subprocess.Popen([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "r2_driver.py"),
                            "--trigger", trig, "--speed", "0.2", "--stop-gap", str(a.c3_stop), "--timeout", "25",
                            "--log", os.path.join(a.run, "c3_r2_driver.log")], env=env)
    time.sleep(4.0)                                          # 도우미 기동·발견
    samples = []                                             # (t, gap, r1 자세)
    ev = threading.Event()

    def rec_loop():
        while not ev.is_set():
            q1, q2 = pose("r1"), pose("r2")
            if q1 and q2:
                samples.append((time.time(), body_gap(q1, q2), q1, q2))
            time.sleep(0.05)
    threading.Thread(target=rec_loop, daemon=True).start()
    open(trig, "w").close()                                  # r2 출발
    moved, back = n.yield_and_wait(a.c3_dist)
    n.spin_for(3.0)
    ev.set()
    drv.wait(timeout=30)
    if not moved:
        log("[C3_moving_r2] [무효] 곡선 후진이 실행되지 않았다(이동 0) — 판정하지 않는다")
    else:
        k = min(range(len(samples)), key=lambda i: samples[i][1])
        tmin, gmin, q1m, q2m = samples[k]
        # r2 가 멈춘 뒤(속도 0)에도 간격이 줄었는가 → r1 이 다가간 것
        r2_stop_t = None
        for i2 in range(1, len(samples)):
            if math.hypot(samples[i2][3][0] - samples[i2 - 1][3][0], samples[i2][3][1] - samples[i2 - 1][3][1]) < 0.001:
                if samples[i2][1] <= a.c3_stop + 0.1:
                    r2_stop_t = samples[i2][0]
                    break
        after = [smp for smp in samples if r2_stop_t and smp[0] >= r2_stop_t]
        r1_closed = (after[0][1] - min(smp[1] for smp in after)) if after else float('nan')
        verdict = '충돌' if gmin <= 0.005 else '안 부딪힘'
        log(f"[C3_moving_r2] 시작 간격 {g0:.3f} m, r2 0.2 m/s 접근(몸체 간격 {a.c3_stop} m 에서 정지, ROS 20 Hz) + r1 곡선 후진 {a.c3_dist} m "
            f"→ 후진 {back:.2f} m, 최소 몸체 간격 {gmin:.3f} m, 판정 {verdict}"
            f"{' (갑작스러운 접근 — 충돌만 판정, 간격 참고)' if 0.005 < gmin < 0.1 else ''}; "
            f"r2 정지 뒤 r1 이 좁힌 거리 {r1_closed:.3f} m")
    n.pause_pub.publish(Bool(data=False))
    with open(os.path.join(a.run, "collision_curve.txt"), "w") as f:
        f.write("\n".join(out) + "\n")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
