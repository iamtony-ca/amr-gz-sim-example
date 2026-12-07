#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[복수대] 로봇별 스택 로그(r<mid>.log)와 릴레이 로그를 읽어 조정 로직 개입을 집계한다.
  python3 multi_report.py <폴더> [--since HH:MM:SS]
"""
import argparse, collections, glob, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # [11-05] 자정 넘김 공통 (unwrap)

PAT = {
    "HIT": r"\[AgentCollision\] HIT",
    "TYPE_9(양보 150s)": r"StopType: TYPE_9",
    "TYPE_10(2s)": r"StopType: TYPE_10",
    "TYPE_11(정적)": r"StopType: TYPE_11",
    "조기재개": r"Early Exit\] Agent path clear",
    "타임아웃→조치": r"Timeout reached",
    "agent replan 시도": r"agent replan 시도",
    "agent 상한보고": r"agent replan 상한 도달",
    "재시도 초기화": r"재시도 추적 초기화",
    "경로검증 403(Detour)": r"validation_error_code_id : 403",
    "플래너 실패(3xx)": r"Static planner failed \(Err: 3",
    "goal 점유": r"GoalOcc: TRUE",
    "BT recovery": r"Triggering recovery",
    "goal abort": r"\[navigate_through_poses\] \[ActionServer\] Aborting",
    "goal 성공": r"Goal succeeded|\[navigate_through_poses\].*Succeeded",
    "TTL 만료": r"소식 끊김",
}

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dir"); ap.add_argument("--since", default="00:00:00")
    a = ap.parse_args()
    # [11-05] 예전: HH:MM:SS 문자열 비교 — 자정 뒤 줄이 빠지고 자정을 낀 완주 소요가 음수가 됐다.
    #   --since 를 기준으로 편 초로 비교한다. 기본값 00:00:00 은 '거르지 않음' (예전과 같다).
    #   [11-05 fix] 기준은 --since 가 아니라 판 기준 (C.since_window) — --since 보다 1 h 넘게 이른 줄이 다음 날로 넘어가 다시 세어지던 문제.
    t_ref0, t_since = C.since_window(a.dir, a.since)
    def _before(hms):
        return t_since is not None and C.sod_at(hms, t_ref0) < t_since
    print("=" * 78); print(f" 복수대 집계  {a.dir}  (since {a.since})"); print("=" * 78)
    logs = sorted(l for l in glob.glob(os.path.join(a.dir, "r*.log")) if re.search(r"/r\d+\.log$", l))
    names = [os.path.basename(l)[:-4] for l in logs]
    counts = {n: collections.Counter() for n in names}
    for n, path in zip(names, logs):
        for line in open(path, errors="ignore"):
            m = re.search(r"(\d\d:\d\d:\d\d)", line)
            if m and _before(m.group(1)): continue
            for k, pat in PAT.items():
                if re.search(pat, line): counts[n][k] += 1
    print(f"  {'항목':22s}" + "".join(f"{n:>10s}" for n in names))
    for k in PAT:
        print(f"  {k:22s}" + "".join(f"{counts[n][k]:>10d}" for n in names))
    rl = os.path.join(a.dir, "relay.log")
    if os.path.exists(rl):
        seg = collections.defaultdict(collections.Counter); det = collections.Counter(); dur = collections.defaultdict(list)
        cmd_t = {}; t_ref = None
        for line in open(rl, errors="ignore"):
            m = re.match(r"\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] (.*)", line)
            if not m or _before(m.group(1)): continue
            t, r, msg = m.groups(); sec = sum(int(v) * k for v, k in zip(t.split(":"), (3600, 60, 1)))
            if t_ref is None:
                t_ref = t_ref0 if t_ref0 is not None else sec
            sec = int(C.unwrap(sec, t_ref))      # [11-05] 자정을 낀 완주 소요가 음수가 되지 않게
            if "명령 ->" in msg: cmd_t[r] = sec
            elif "[OK]" in msg: seg[r]["OK"] += 1; dur[r].append(sec - cmd_t.get(r, sec))
            elif "[FAIL:" in msg: seg[r][re.search(r"FAIL:(\w+)", msg).group(1)] += 1
            elif "[DETOUR]" in msg: det[r] += 1
        print("\n  [릴레이] 구간 결과 / 우회 재전송 / 완주 소요 중앙값")
        for r in names:
            d = sorted(dur[r]); med = d[len(d) // 2] if d else 0
            print(f"    {r}: {dict(seg[r])}  detour {det[r]}  중앙값 {med}s (n={len(d)})")
    return 0

if __name__ == "__main__": sys.exit(main())
