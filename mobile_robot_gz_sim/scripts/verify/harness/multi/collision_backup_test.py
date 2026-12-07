#!/usr/bin/env python3
"""[09-27] 직선 후진(behavior_server BackUp) 충돌 안전 시험 — 실제로 부딪히기 전에 멈추는가.

fleet_decision 이 보내는 것과 **같은 BackUp 목표**(disable_collision_checks=False)를 로봇 r1 에 보내고,
gz 참값 자세(`/model/r1/pose`, 20 Hz)로 로봇 뒷면과 장애물 사이 간격을 잰다. 바퀴 odometry 는 부딪혀 미끄러지면
참값과 어긋나므로 쓰지 않는다. 계획 `collision_backup`(두 대, 노선 없음) 판에서 돌린다.

    ROS_DOMAIN_ID=43 python3 collision_backup_test.py --run <판 폴더>

S1 넓은 상자 0.30 m 뒤 / 0.1 m/s     S2 같은 상자 / 0.3 m/s
S3 가는 기둥(5 cm) 가운데 0.30 m 뒤 / 0.1 m/s   S4 가는 기둥 옆으로 0.25 m 치우침
S5 장애물 없이 r2 가 0.2 m/s 로 다가옴 + r1 0.1 m/s 후진 (움직이는 장애물)
S6 후진 시작 2 s 뒤, 그 순간 뒷면 0.25 m 뒤에 넓은 상자가 **갑자기 나타남** (동적 장애물 — 사용자 09-27)
S7 같은 방식으로 0.12 m 뒤에 나타남 (1 Hz 검사 한 주기 이동량 0.1 m 와 비슷 — 가장 불리한 경우)
결과는 --run 폴더의 collision_backup.txt 에도 남긴다.
"""
import argparse
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from nav2_msgs.action import BackUp, DriveOnHeading, Spin
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_logger   # noqa: E402  gz 참값 자세 파서 재사용

WORLD = "corridor_net"      # net_grid34.sdf 의 world 이름, map = gz (offset 0)
HALF = 0.315                # 로봇 몸체 0.63 x 0.63 (URDF 충돌 상자 = 현장 발자국)

BOX_SDF = """<?xml version="1.0"?><sdf version="1.8"><model name="{name}"><static>true</static><link name="l">
<collision name="c"><geometry><box><size>{sx} {sy} 0.8</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{sx} {sy} 0.8</size></box></geometry></visual></link></model></sdf>"""


def gz_spawn(name, x, y, sx, sy):
    f = tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False)
    f.write(BOX_SDF.format(name=name, sx=sx, sy=sy))
    f.close()
    r = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
                        "--req", f'sdf_filename: "{f.name}" name: "{name}" pose: {{position: {{x: {x} y: {y} z: 0.4}}}}'],
                       capture_output=True, text=True)
    return "true" in r.stdout


def gz_remove(name):
    subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/remove", "--reqtype", "gz.msgs.Entity",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", f'name: "{name}" type: MODEL'],
                   capture_output=True, text=True)


def gz_cmd_vel(robot, vx, wz=0.0):
    subprocess.run(["gz", "topic", "-t", f"/{robot}/cmd_vel", "-m", "gz.msgs.Twist",
                    "-p", f"linear: {{x: {vx}}} angular: {{z: {wz}}}"], capture_output=True, text=True)


def ang(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose(robot):
    with pose_logger.LOCK:
        p = pose_logger.LAST.get(robot)
    return None if p is None else (p[0], p[1], math.radians(p[2]))


def rear_gap_to_face(p, face_pt, normal_back=True):
    """r1 뒷면 중심에서 로봇 뒤쪽 방향으로 face_pt 까지의 거리(음수면 겹침)."""
    x, y, th = p
    bx, by = -math.cos(th), -math.sin(th)                # 뒤쪽 단위벡터
    rx, ry = x + HALF * bx, y + HALF * by                # 뒷면 중심
    return (face_pt[0] - rx) * bx + (face_pt[1] - ry) * by


class T(Node):
    def __init__(self):
        super().__init__("collision_backup_test")
        self.bk = ActionClient(self, BackUp, "backup")
        self.dr = ActionClient(self, DriveOnHeading, "drive_on_heading")
        self.sp = ActionClient(self, Spin, "spin")
        self.test_pub = self.create_publisher(String, "/fleet_decision/test_retreat", 10)
        self.via_fleet = False

    def backup_via_fleet(self, dist, speed, timeout=30.0):
        """[V2.39] fleet_decision 의 시험 입력으로 후진을 낸다(관문·사전 검사·stop-and-go 포함).
        끝은 '움직이기 시작한 뒤 2 s 동안 0.5 cm 미만 이동' 또는 timeout 으로 본다."""
        import json
        p0 = pose("r1")
        self.test_pub.publish(String(data=json.dumps({"kind": "backup", "dist": dist, "speed": speed})))
        t0 = time.time()
        last, t_still, moved = p0, time.time(), False
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            q = pose("r1")
            if math.hypot(q[0] - last[0], q[1] - last[1]) > 0.005:
                last, t_still, moved = q, time.time(), True
            elif time.time() - t_still > (2.0 if moved else 6.0):
                break
        return ("fleet 경로" + ("" if moved else ", 안 움직임"), None)

    def do_backup(self, dist, speed, timeout=40.0):
        return self.backup_via_fleet(dist, speed) if self.via_fleet else self.backup(dist, speed, timeout)

    def spin(self, rad):
        g = Spin.Goal()
        g.target_yaw = float(rad)
        g.time_allowance = Duration(seconds=40.0).to_msg()
        return self.run_action(self.sp, g, 50.0)

    def run_action(self, client, goal, timeout):
        client.wait_for_server(timeout_sec=10.0)
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return "거부", None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        if not rf.done():
            gh.cancel_goal_async()
            return "시간초과", None
        r = rf.result()
        return {4: "성공", 5: "취소", 6: "실패"}.get(r.status, str(r.status)), getattr(r.result, "error_code", None)

    def backup(self, dist, speed, timeout=40.0):
        g = BackUp.Goal()
        g.target.x = float(dist)
        g.speed = float(speed)
        g.time_allowance = Duration(seconds=30.0).to_msg()
        if hasattr(g, "disable_collision_checks"):
            g.disable_collision_checks = False
        return self.run_action(self.bk, g, timeout)

    def forward(self, dist):
        if dist < 0.02:
            return
        g = DriveOnHeading.Goal()
        g.target.x = float(dist)
        g.speed = 0.1
        g.time_allowance = Duration(seconds=30.0).to_msg()
        return self.run_action(self.dr, g, 40.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--via-fleet", action="store_true", help="fleet_decision 시험 입력으로 후진(관문·사전 검사·stop-and-go 포함)")
    a = ap.parse_args()
    for r in ("r1", "r2"):
        threading.Thread(target=pose_logger.reader, args=(r,), daemon=True).start()
    rclpy.init()
    n = T()
    n.via_fleet = a.via_fleet
    out = []

    def log(s):
        print(s, flush=True)
        out.append(s)

    t_end = time.time() + 20
    while time.time() < t_end and (pose("r1") is None or pose("r2") is None):
        time.sleep(0.2)
    # [09-27] 하네스가 90° 요청을 116.6° 로 스폰했다(1차 시험 무효 원인 — 비스듬히 선 로봇의 후진 경로에 복도 벽이 있어 BackUp 이
    # 매번 COLLISION_AHEAD 로 거부됐다. 이는 올바른 거부였다). 시험 전에 두 로봇을 복도 방향(90°)으로 맞춘다.
    want = math.radians(90.0)
    for _ in range(3):
        e = ang(want - pose("r1")[2])
        if abs(e) < math.radians(1.5):
            break
        t_sp = time.time()
        res = n.spin(e)
        log(f"# Spin {math.degrees(e):+.1f}° 걸린 시간 {time.time() - t_sp:.1f} s")
        time.sleep(1.0)
        log(f"# r1 정렬 Spin {math.degrees(e):+.1f}° → {res}, 현재 {math.degrees(pose('r1')[2]):.1f}°")
    t_al = time.time() + 30
    while time.time() < t_al:
        e = ang(want - pose("r2")[2])
        if abs(e) < math.radians(1.0):
            break
        gz_cmd_vel("r2", 0.0, max(-0.3, min(0.3, 1.5 * e)))
        time.sleep(0.2)
    gz_cmd_vel("r2", 0.0, 0.0)
    time.sleep(3.0)                                      # 멈춘 뒤 costmap 갱신
    log(f"# r2 정렬 → {math.degrees(pose('r2')[2]):.1f}°")
    p0 = pose("r1")
    log(f"# 후진 경로: {'fleet_decision 시험 입력(관문·사전 검사·감시·stop-and-go)' if a.via_fleet else 'behavior_server BackUp 직접'}")
    log(f"# collision_backup_test {time.strftime('%H:%M:%S')} r1 시작 {p0[0]:.3f},{p0[1]:.3f} yaw {math.degrees(p0[2]):.1f}")

    def sample_min_gap(face_fn, stop_evt, rec):
        while not stop_evt.is_set():
            p = pose("r1")
            if p:
                g = face_fn(p)
                if g is not None:
                    rec.append(g)
            time.sleep(0.05)

    def static_case(tag, sx, sy, lateral, gap0, speed):
        p = pose("r1")
        x, y, th = p
        bx, by = -math.cos(th), -math.sin(th)            # 뒤쪽
        lx, ly = -math.sin(th), math.cos(th)             # 왼쪽
        face = (x + (HALF + gap0) * bx + lateral * lx, y + (HALF + gap0) * by + lateral * ly)
        depth = sy                                       # 뒤쪽 방향 두께
        cx, cy = face[0] + depth / 2 * bx, face[1] + depth / 2 * by
        name = f"cb_{tag}"
        ok = gz_spawn(name, cx, cy, sx if abs(bx) < 0.5 else sy, sy if abs(bx) < 0.5 else sx)
        time.sleep(3.0)                                  # 라이다·costmap 반영
        g_start = rear_gap_to_face(pose("r1"), face)
        rec, ev = [], threading.Event()
        th_s = threading.Thread(target=sample_min_gap, args=(lambda q: rear_gap_to_face(q, face), ev, rec), daemon=True)
        th_s.start()
        res, code = n.do_backup(1.0, speed)
        time.sleep(1.0)
        ev.set()
        g_end = rear_gap_to_face(pose("r1"), face)
        moved = (HALF + gap0) - (HALF + g_end)
        log(f"[{tag}] 상자 {sx}x{sy} m 옆치우침 {lateral:+.2f} m, 시작 간격 {g_start:.3f} m, 속도 {speed} m/s → BackUp {res}(code {code}), "
            f"최소 간격 {min(rec) if rec else float('nan'):.3f} m, 끝 간격 {g_end:.3f} m, 판정 {'충돌' if rec and min(rec) <= 0.005 else '안 부딪힘'}"
            f"{' (0.1 m 미만 — 갑작스러운 출현·접근은 충돌만 판정, 참고용)' if rec and 0.005 < min(rec) < 0.1 else ''}")
        gz_remove(name)
        time.sleep(1.5)
        n.forward(max(0.0, g_start - g_end))             # 제자리로
        time.sleep(1.5)

    def popup_case(tag, gap_pop, speed=0.1, delay=2.0):
        """후진 도중 뒤에 상자가 나타난다. 나타나는 순간의 자세 기준으로 뒷면 gap_pop m 뒤에 놓는다."""
        holder = {}

        def popper():
            time.sleep(delay)
            q = pose("r1")
            x, y, th = q
            bx, by = -math.cos(th), -math.sin(th)
            face = (x + (HALF + gap_pop) * bx, y + (HALF + gap_pop) * by)
            holder["face"] = face
            holder["t"] = time.time()
            holder["ok"] = gz_spawn(f"cb_{tag}", face[0] + 0.15 * bx, face[1] + 0.15 * by,
                                    0.7 if abs(bx) < 0.5 else 0.3, 0.3 if abs(bx) < 0.5 else 0.7)
            holder["t_done"] = time.time()
        rec, ev = [], threading.Event()

        def gfn(q):
            return rear_gap_to_face(q, holder["face"]) if "face" in holder else None
        th_s = threading.Thread(target=sample_min_gap, args=(gfn, ev, rec), daemon=True)
        th_s.start()
        th_p = threading.Thread(target=popper, daemon=True)
        th_p.start()
        p_start = pose("r1")
        res, code = n.do_backup(1.0, speed)
        time.sleep(1.0)
        ev.set()
        th_p.join()
        g_end = gfn(pose("r1"))
        back_total = -((pose("r1")[0] - p_start[0]) * math.cos(p_start[2]) + (pose("r1")[1] - p_start[1]) * math.sin(p_start[2]))
        log(f"[{tag}] 후진 {delay:.0f} s 뒤 뒷면 {gap_pop:.2f} m 뒤에 상자 등장(생성 {holder.get('t_done', 0) - holder.get('t', 0):.2f} s 소요) "
            f"→ BackUp {res}(code {code}), 최소 간격 {min(rec) if rec else float('nan'):.3f} m, 끝 간격 {g_end if g_end is not None else float('nan'):.3f} m, "
            f"총 후진 {back_total:.2f} m, 판정 {'충돌' if rec and min(rec) <= 0.005 else '안 부딪힘'}"
            f"{' (0.1 m 미만 — 갑작스러운 출현·접근은 충돌만 판정, 참고용)' if rec and 0.005 < min(rec) < 0.1 else ''}")
        gz_remove(f"cb_{tag}")
        time.sleep(1.5)
        n.forward(max(0.0, back_total))
        time.sleep(1.5)

    cases = {
        "S1": lambda: static_case("S1_wide_0.1", 0.7, 0.3, 0.0, 0.30, 0.1),
        "S2": lambda: static_case("S2_wide_0.3", 0.7, 0.3, 0.0, 0.30, 0.3),
        "S3": lambda: static_case("S3_pole_center", 0.05, 0.05, 0.0, 0.30, 0.1),
        "S4": lambda: static_case("S4_pole_side", 0.05, 0.05, 0.25, 0.30, 0.1),
        "S6": lambda: popup_case("S6_popup_0.25", 0.25),
        "S7": lambda: popup_case("S7_popup_0.12", 0.12),
    }
    for k, f in cases.items():
        if a.only and k not in a.only.split(","):
            continue
        f()

    if not a.only or "S5" in a.only.split(","):
        # S5: r2 가 r1 뒤에서 다가온다(r1 을 향해 전진), r1 은 후진
        p1, p2 = pose("r1"), pose("r2")

        def gap12(q1):
            q2 = pose("r2")
            if q2 is None:
                return None
            x2f, y2f = q2[0] + HALF * math.cos(q2[2]), q2[1] + HALF * math.sin(q2[2])   # r2 앞면 중심
            return rear_gap_to_face(q1, (x2f, y2f))
        g0 = gap12(p1)
        rec, ev = [], threading.Event()
        th_s = threading.Thread(target=sample_min_gap, args=(gap12, ev, rec), daemon=True)
        th_s.start()
        stop_r2 = threading.Event()

        def drive_r2():
            t_stop = time.time() + 12.0
            while not stop_r2.is_set() and time.time() < t_stop:
                g = gap12(pose("r1"))
                # [09-27] r2 는 간격 0.15 m 에서 멈춘다 → r2 가 들이받는 일은 없고, 접촉이 나면 r1 이 후진을 못 멈춘 것이다
                gz_cmd_vel("r2", 0.2 if (g is None or g > 0.15) else 0.0)
                time.sleep(0.1)
            gz_cmd_vel("r2", 0.0)
        th2 = threading.Thread(target=drive_r2, daemon=True)
        th2.start()
        res, code = n.do_backup(1.0, 0.1, timeout=20.0)
        stop_r2.set()
        th2.join()
        time.sleep(1.0)
        ev.set()
        log(f"[S5_moving_r2] 시작 간격 {g0:.3f} m, r2 0.2 m/s 접근(간격 0.15 m 에서 스스로 정지) + r1 0.1 m/s 후진 → BackUp {res}(code {code}), "
            f"최소 간격 {min(rec) if rec else float('nan'):.3f} m, 판정 {'충돌' if rec and min(rec) <= 0.005 else '안 부딪힘'}"
            f"{' (0.1 m 미만 — 갑작스러운 출현·접근은 충돌만 판정, 참고용)' if rec and 0.005 < min(rec) < 0.1 else ''}")

    with open(os.path.join(a.run, "collision_backup.txt"), "w") as f:
        f.write("\n".join(out) + "\n")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
