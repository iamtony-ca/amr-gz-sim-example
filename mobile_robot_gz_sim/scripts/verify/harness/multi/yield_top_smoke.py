#!/usr/bin/env python3
"""[09-26 V2.36] 한 대짜리 구성요소 시험 — BT 최상단 곡선 후진 가지가 실제로 실행되는가.

fleet_decision 이 쓰는 것과 같은 토픽으로 후진 요청을 직접 넣고, 뒤로 가는 cmd_vel 과 실제 이동을 잰다.
    ROS_DOMAIN_ID=43 python3 yield_top_smoke.py --run <판 폴더> [--robot r1]

단계:
  1) 주행 중 요청: 로봇 뒤 0.6 m 를 후진 목표로 20 s 요청 → 뒤로 움직였는가, 목표에 닿았는가
  2) 요청 해제 뒤 20 s: 원래 주행(앞으로)으로 돌아갔는가
  3) pause 로 세운 뒤 요청 (fleet_decision 처럼 pause 해제를 함께 보냄) → 멈춘 상태에서도 후진이 시작되는가
  4) 요청 중간 해제: 5 s 만에 요청을 내리면 후진이 곧바로 멈추는가
결과는 --run 폴더의 yield_top_smoke.txt 에도 남긴다.
"""
import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, String


def last_pose(run, robot):
    """pose_logger 가 남긴 poses.log 의 마지막 자세 (map 좌표, 도 단위 yaw)."""
    with open(os.path.join(run, "poses.log")) as f:
        lines = f.readlines()
    for l in reversed(lines):
        p = l.split()
        if len(p) >= 5 and p[1] == robot:
            return float(p[2]), float(p[3]), math.radians(float(p[4]))
    return None


class Smoke(Node):
    def __init__(self):
        super().__init__("yield_top_smoke")
        beat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        # [V2.36d] fleet_decision 과 **같은 QoS**: 후퇴 플래그·목표는 2 Hz 하트비트 → VOLATILE,
        # pause(1회성 트리거)·controller_selector 는 TRANSIENT_LOCAL.
        self.pub_flag = self.create_publisher(Bool, "/request_yield", beat)
        self.pub_goal = self.create_publisher(PoseStamped, "/yield_goal", beat)
        self.pub_ctrl = self.create_publisher(String, "controller_selector", latch)
        self.pub_pause = self.create_publisher(Bool, "/controller_pause_flag", latch)
        self.vx = []
        self.status = ""
        self.create_subscription(String, "/robot_status", lambda m: setattr(self, "status", m.data), 10)
        self.create_subscription(Twist, "/cmd_vel", lambda m: self.vx.append((time.time(), m.linear.x)), 50)

    def spin_for(self, sec, beat=None):
        t_end = time.time() + sec
        next_beat = 0.0
        while time.time() < t_end:
            if beat and time.time() >= next_beat:
                beat()
                next_beat = time.time() + 0.5
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--robot", default="r1")
    ap.add_argument("--back", type=float, default=0.6)
    a = ap.parse_args()
    rclpy.init()
    n = Smoke()
    out = []

    def log(s):
        print(s, flush=True)
        out.append(s)

    def request(goal_xy, yaw, sec, send_resume=False, reach_frac=0.3):
        """fleet_decision 처럼: 하트비트로 요청하다가 목표 거리의 reach_frac(최소 0.05 m) 안에 들면 끝낸다(V2.35).
        반환: 도달까지 걸린 시간 [s] (못 닿았으면 None)."""
        p0 = last_pose(a.run, a.robot)
        tol = max(0.05, reach_frac * math.hypot(goal_xy[0] - p0[0], goal_xy[1] - p0[1])) if p0 else 0.05
        t_start = time.time()
        reached = [None]
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.pose.position.x, ps.pose.position.y = goal_xy
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        n.pub_ctrl.publish(String(data="YieldFollowPath"))
        if send_resume:
            n.pub_pause.publish(Bool(data=False))

        def beat():
            ps.header.stamp = n.get_clock().now().to_msg()
            n.pub_goal.publish(ps)
            n.pub_flag.publish(Bool(data=True))
        t_end = time.time() + sec
        next_beat = 0.0
        while time.time() < t_end:
            if time.time() >= next_beat:
                beat()
                next_beat = time.time() + 0.5
                p = last_pose(a.run, a.robot)
                if p and math.hypot(p[0] - goal_xy[0], p[1] - goal_xy[1]) <= tol:
                    reached[0] = time.time() - t_start
                    break
            rclpy.spin_once(n, timeout_sec=0.05)
        n.pub_flag.publish(Bool(data=False))
        n.pub_ctrl.publish(String(data="FollowPath"))
        return reached[0], tol

    ACTIVE = ("DRIVING", "PAUSED", "RECOVERY_RUNNING", "RECOVERY_SUCCESS", "RECOVERY_FAILURE", "PLANNING")

    def wait_active(min_left_sec=35.0):
        """BT 는 주행 중에만 tick 한다 → 로봇이 주행 중일 때만 시험한다(09-26 4차: 노선 완주 뒤 공백에 요청해 무효).
        노선이 곧 끝나면(주행 시작 뒤 너무 오래) 다음 노선을 기다리지는 않고, 주행 중이기만 하면 진행한다."""
        t_end = time.time() + 150.0
        while time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.2)
            if n.status in ACTIVE:
                return True
        return False

    def step(name, sec_req, before_pause=0.0, drop_after=None):
        if not wait_active():
            log(f"[{name}] 150 s 안에 주행 상태가 아니었다 — 건너뜀 (상태 {n.status})")
            return None
        log(f"[{name}] 시작 시 상태 {n.status}")
        if before_pause > 0:
            n.pub_pause.publish(Bool(data=True))
            n.spin_for(before_pause)
        p0 = last_pose(a.run, a.robot)
        if p0 is None:
            log(f"[{name}] 자세 없음 — 건너뜀")
            return
        x0, y0, th = p0
        gx, gy = x0 - a.back * math.cos(th), y0 - a.back * math.sin(th)
        n.vx.clear()
        t0 = time.time()
        r_t, r_tol = request((gx, gy), th, drop_after if drop_after else sec_req, send_resume=before_pause > 0)
        t_req_end = time.time()
        p_mid = last_pose(a.run, a.robot)
        n.spin_for(3.0)                                   # 해제 직후 3 s
        p1 = last_pose(a.run, a.robot)
        back = [v for t, v in n.vx if t0 <= t <= t_req_end and v < -0.02]
        after = [v for t, v in n.vx if t_req_end + 1.0 <= t]
        along = lambda p: -((p[0] - x0) * math.cos(th) + (p[1] - y0) * math.sin(th))   # 뒤쪽(+) 이동량
        dist_goal = math.hypot(p_mid[0] - gx, p_mid[1] - gy)
        log(f"[{name}] 도달 {'%.1fs' % r_t if r_t is not None else '못 함'}(허용 {r_tol:.2f} m) / 요청 {t_req_end - t0:.0f}s: 후진 명령 {len(back)}회(최소 {min(back) if back else 0:+.2f} m/s), "
            f"뒤로 {along(p_mid):+.2f} m, 목표까지 {dist_goal:.2f} m | 해제 뒤 3 s: 뒤로 {along(p1) - along(p_mid):+.2f} m, "
            f"후진 명령 {sum(1 for v in after if v < -0.02)}회")
        return along(p_mid), dist_goal, len(back)

    log(f"# yield_top_smoke {time.strftime('%H:%M:%S')} run={a.run}")
    n.spin_for(2.0)
    r1 = step("1 주행 중 요청 20 s", 20.0)
    n.spin_for(20.0)
    p = last_pose(a.run, a.robot)
    log(f"[2 해제 뒤 20 s] 자세 {p[0]:.2f},{p[1]:.2f} (주행 재개 여부는 poses.log 이동량으로 판정)")
    r3 = step("3 pause 로 세운 뒤 요청 20 s", 20.0, before_pause=8.0)
    n.pub_pause.publish(Bool(data=False))
    n.spin_for(15.0)
    r4 = step("4 요청 5 s 만에 해제", 20.0, drop_after=5.0)
    ok = lambda r: r is not None and r[2] > 0 and r[1] <= 0.2
    log(f"판정: 주행 중 후진 {'OK' if ok(r1) else 'NG'} / 정지 중 후진 {'OK' if ok(r3) else 'NG'}")
    with open(os.path.join(a.run, "yield_top_smoke.txt"), "w") as f:
        f.write("\n".join(out) + "\n")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
