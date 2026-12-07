#!/usr/bin/env python3
"""[10-09 W1 큰 지도 시험] 판 도중 ① global costmap clear 응답 시간 ② planner 별 계획 시간 을 잰다 (로봇이 달리는 중에).

  ROS_DOMAIN_ID=<로봇> probe_bigmap.py --run-dir <판 폴더> [--clears 5] [--clear-gap 20] [--rounds 2]
결과: <판 폴더>/bigmap_probe.jsonl (한 줄 = 한 측정)
- clear: /global_costmap/clear_entirely_global_costmap 응답까지 wall 시간 (nav2 는 다음 갱신 주기에 지도 전체를 다시 계산한다)
- plan : /compute_path_to_pose (planner_server, planner_id 별) 과 /static_nav/compute_path_to_pose (StaticGridBased).
         use_start=False (현재 자세에서), goal 은 차선 점 중 로봇에서 가장 먼 곳 (poses.log 의 마지막 r1 자세 기준).
"""
import argparse, json, math, os, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap

PLANNERS = [('/compute_path_to_pose', p) for p in
            ('GridBased', 'RecoveryGridBased1', 'RecoveryGridBased2', 'ReverseReedsShepp', 'ReverseAStar', 'RecoveryGridBased2Plain')] + \
           [('/static_nav/compute_path_to_pose', 'StaticGridBased')]
GOALS = [(-8.40, 3.60, 0.0), (-17.60, 0.40, math.pi), (-8.40, 0.40, -math.pi / 2), (-17.60, 3.60, math.pi / 2)]


def last_pose(run_dir):
    try:
        with open(os.path.join(run_dir, 'poses.log'), 'rb') as f:
            f.seek(0, 2); f.seek(max(0, f.tell() - 20000))
            for l in reversed(f.read().decode(errors='replace').splitlines()):
                p = l.split()
                if len(p) >= 5 and p[1] == 'r1':
                    return float(p[2]), float(p[3])
    except (OSError, ValueError):
        pass
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-dir', required=True)
    ap.add_argument('--clears', type=int, default=5)
    ap.add_argument('--clear-gap', type=float, default=20.0)
    ap.add_argument('--rounds', type=int, default=2)
    ap.add_argument('--timeout', type=float, default=180.0)
    a = ap.parse_args()
    out = open(os.path.join(a.run_dir, 'bigmap_probe.jsonl'), 'a', buffering=1)
    rclpy.init()
    n = Node('bigmap_probe')

    def rec(d):
        d['t'] = time.time(); out.write(json.dumps(d, ensure_ascii=False) + '\n'); print(d, flush=True)

    # [10-10 W1-5] 빠른 전체 지우기 서비스가 떠 있으면 (navigation_manager·BT 가 쓰는 쪽) 그것을 잰다
    svc = '/global_costmap/clear_entirely_global_costmap'
    t_end = time.time() + 10
    while time.time() < t_end:
        names = [s for s, _ in n.get_service_names_and_types()]
        if '/global_costmap/fast_clear/clear_entirely' in names:
            svc = '/global_costmap/fast_clear/clear_entirely'; break
        rclpy.spin_once(n, timeout_sec=0.5)
    rec({'kind': 'clear_service', 'name': svc})
    cli = n.create_client(ClearEntireCostmap, svc)
    if not cli.wait_for_service(timeout_sec=60):
        rec({'kind': 'clear', 'error': 'service unavailable'})
    else:
        for i in range(a.clears):
            t0 = time.time(); fut = cli.call_async(ClearEntireCostmap.Request())
            rclpy.spin_until_future_complete(n, fut, timeout_sec=a.timeout)
            rec({'kind': 'clear', 'i': i, 'ok': fut.done(), 'wall_s': round(time.time() - t0, 3)})
            time.sleep(a.clear_gap)
    acs = {}
    for r in range(a.rounds):
        for srv, pid in PLANNERS:
            ac = acs.setdefault(srv, ActionClient(n, ComputePathToPose, srv))
            if not ac.wait_for_server(timeout_sec=30):
                rec({'kind': 'plan', 'planner': pid, 'error': 'server unavailable'}); continue
            me = last_pose(a.run_dir)
            gx, gy, gyaw = max(GOALS, key=lambda g: math.hypot(g[0] - me[0], g[1] - me[1])) if me else GOALS[0]
            g = ComputePathToPose.Goal(); g.planner_id = pid; g.use_start = False
            g.goal.header.frame_id = 'map'; g.goal.pose.position.x = gx; g.goal.pose.position.y = gy
            g.goal.pose.orientation.z = math.sin(gyaw / 2); g.goal.pose.orientation.w = math.cos(gyaw / 2)
            t0 = time.time(); fut = ac.send_goal_async(g)
            rclpy.spin_until_future_complete(n, fut, timeout_sec=a.timeout)
            gh = fut.result() if fut.done() else None
            if gh is None or not gh.accepted:
                rec({'kind': 'plan', 'round': r, 'planner': pid, 'error': 'not accepted'}); continue
            rf = gh.get_result_async()
            rclpy.spin_until_future_complete(n, rf, timeout_sec=a.timeout)
            wall = time.time() - t0
            if not rf.done():
                rec({'kind': 'plan', 'round': r, 'planner': pid, 'error': 'timeout', 'wall_s': round(wall, 3)}); continue
            res = rf.result().result
            pt = res.planning_time.sec + res.planning_time.nanosec * 1e-9
            rec({'kind': 'plan', 'round': r, 'planner': pid, 'goal': [gx, gy], 'from': me,
                 'status': rf.result().status, 'error_code': getattr(res, 'error_code', None),
                 'poses': len(res.path.poses), 'planning_time_s': round(pt, 3), 'wall_s': round(wall, 3)})
            time.sleep(2)
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
