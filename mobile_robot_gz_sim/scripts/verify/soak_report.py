#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""롱런 사후 집계 - 각 수정분이 실제로 자극을 받았고 기대대로 동작했는지 본다.

세 기록을 시각으로 엮는다.
  - soak_scenario.py 로그  : 국면(P0~P5) 구간
  - fake_fleet_server 로그 : 구간 성공/실패/유도된 중단
  - sim_metrics_recorder   : 토픽 전이 + /rosout 마커 (jsonl)

**자극이 한 번도 안 걸린 항목은 PASS 가 아니라 SKIP 이다.** 롱런을 오래 돌렸다는
사실만으로 검증됐다고 볼 수 없다. (2026-09-17 에 이웃 발행 스레드가 조용히 죽어
2시간 넘게 이웃 없이 돈 적이 있다. 그때도 "구간 성공" 은 계속 쌓였다.)

  python3 soak_report.py --dir <scratchpad> --jsonl /tmp/soak_full.jsonl
"""
import argparse
import collections
import datetime
import json
import os
import re
import sys


def hms_to_sec(h, m, s):
    return int(h) * 3600 + int(m) * 60 + int(s)


def parse_log_times(path):
    """'[HH:MM:SS] ...' 형태의 줄을 (초, 원문) 으로 돌려준다."""
    out = []
    if not os.path.exists(path):
        return out
    for line in open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"\[(\d\d):(\d\d):(\d\d)\]", line)
        if m:
            out.append((hms_to_sec(*m.groups()), line.rstrip("\n")))
    return out


def build_phases(scen_lines):
    """국면 구간 [(시작, 끝, 이름)] 을 만든다. 마커가 바뀔 때만 경계를 둔다."""
    marks = []
    for t, line in scen_lines:
        m = re.search(r"\[(P\d)\]", line)
        if m:
            if not marks or marks[-1][1] != m.group(1):
                marks.append((t, m.group(1)))
    phases = []
    for i, (t, name) in enumerate(marks):
        end = marks[i + 1][0] if i + 1 < len(marks) else float("inf")
        phases.append((t, end, name))
    return phases


def phase_at(phases, t):
    for a, b, p in phases:
        if a <= t < b:
            return p
    return "-"


def load_jsonl(path):
    ev = []
    if not os.path.exists(path):
        return ev
    for line in open(path, encoding="utf-8", errors="replace"):
        try:
            ev.append(json.loads(line))
        except Exception:
            pass
    return ev


def sec_of_day(epoch):
    d = datetime.datetime.fromtimestamp(epoch)
    return d.hour * 3600 + d.minute * 60 + d.second


# (표시명, 마커키, 기대 국면, 설명)
CHECKS = [
    ("A-1  정지 통지",      "정지완료발행",      "P4", "main stop 마다 /nav_stop_complete 가 나와야"),
    ("A-1b watchdog",       "watchdog",          None, "발동 0 이어야 정상 (오탐 감시)"),
    ("B-2b 대상 재평가",    "재평가",            None, "막는 상대가 바뀔 때"),
    ("B-4  부동 상대 격하", "격하",              "P1", "ERROR phase 상대 -> TYPE_11"),
    ("B-5  캐시 만료 fd",   "캐시만료_fd",       "P5", "이웃 이탈 시에만 나와야"),
    ("B-5  캐시 만료 pv",   "캐시만료_pv",       "P5", "이웃 이탈 시에만 나와야"),
    ("AL-1 캐시 만료 al",   "캐시만료_al",       "P5", "이웃 이탈 시에만 나와야 (09-18 수정 후)"),
    ("B-7  agent replan 시도", "agent_replan시도", "",  "같은 상대 재시도 카운트 (09-18 추가)"),
    ("B-7  agent 이어받기",    "agent_이어받기",   "",  "Early Exit 뒤 같은 상대 재차단"),
    ("B-7  agent 추적 초기화", "agent_추적초기화", "",  "상대 변경/창 초과"),
    ("B-7  agent 상한 보고",   "agent_상한보고",   "",  "기본 30 이면 0 이어야 (발동 없음이 정상)"),
    ("C-1  goal 점유",      "goal점유pause",     "P2", "goal 위 박스"),
    ("진동 경과 이어받기",  "진동_이어받기",     "P3", "짧은 간격 재차단"),
    ("진동 replan 시도",    "진동_replan시도",   "P3", "누적이 15s 도달"),
    ("진동 추적 초기화",    "진동_초기화",       None, "간격이 창을 넘으면"),
    ("진동 에스컬레이션",   "진동_에스컬레이션", None, "replan 10회 실패 (평소 0 이어야)"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True, help="scratchpad 경로")
    ap.add_argument("--jsonl", default="/tmp/soak_full.jsonl")
    ap.add_argument("--scenario", default="soak2_scenario.log")
    ap.add_argument("--fleet", default="soak2_fleet.log")
    a = ap.parse_args()

    scen = parse_log_times(os.path.join(a.dir, a.scenario))
    fleet = parse_log_times(os.path.join(a.dir, a.fleet))
    phases = build_phases(scen)
    ev = load_jsonl(a.jsonl)

    if not fleet:
        print("관제 로그를 못 읽었다."); return 2

    t_start, t_end = fleet[0][0], fleet[-1][0]
    dur = (t_end - t_start) % 86400
    print("=" * 74)
    print(f" 롱런 집계   {dur // 3600}시간 {dur % 3600 // 60}분   "
          f"사이클 {sum(1 for _, l in scen if '시나리오 사이클' in l)}회")
    print("=" * 74)

    # ---- 구간 결과 ----
    ok = sum(1 for _, l in fleet if "[OK]" in l)
    induced = sum(1 for _, l in fleet if "[INDUCED:" in l)
    fails = [(t, l) for t, l in fleet if "[FAIL:" in l]
    print(f"\n[주행] 구간 성공 {ok} / 실패 {len(fails)} / 유도된 중단 {induced}")
    if fails:
        kinds = collections.Counter(re.search(r"\[FAIL:([a-z_]+)\]", l).group(1)
                                    for _, l in fails)
        for k, n in kinds.most_common():
            print(f"        실패 {k}: {n}건")
        print("        국면별:", dict(collections.Counter(
            phase_at(phases, t) for t, _ in fails)))
        print("        ↑ 자극 국면(P1~P3)에 몰려 있으면 유도된 것인지 먼저 확인할 것")

    # ---- 노드 생존 ----
    nodes = set(e["value"].get("node") for e in ev
                if e.get("topic", "").startswith("log:") and isinstance(e.get("value"), dict))
    print(f"\n[노드] /rosout 에서 관측된 노드: {len(nodes)}개")

    # ---- 수정분별 증거 ----
    by_key = collections.defaultdict(list)
    RE_ATTR = {"fleet_decision_node": "캐시만료_fd", "path_validator_node": "캐시만료_pv"}
    for e in ev:
        tp = e.get("topic", "")
        if tp.startswith("log:"):
            key = tp[4:]
            # [호환] 2026-09-18 이전 기록기는 세 노드의 "소식 끊김" 을 전부 캐시만료_fd 로
            # 잡았다. 노드 이름으로 다시 귀속한다 (costmap 것은 캐시만료_al).
            if key.startswith("캐시만료_") and isinstance(e.get("value"), dict):
                node = e["value"].get("node", "")
                key = RE_ATTR.get(node, "캐시만료_al" if "costmap" in node else key)
            by_key[key].append(sec_of_day(e["t"]))

    print(f"\n[수정분별 증거]")
    print(f"  {'항목':22s} {'관측':>5s}  {'국면분포':28s} 판정")
    print("  " + "-" * 70)
    skipped = []
    for label, key, want_phase, desc in CHECKS:
        ts = by_key.get(key, [])
        dist = collections.Counter(phase_at(phases, t) for t in ts)
        dist_s = ",".join(f"{p}:{n}" for p, n in sorted(dist.items()))[:28]
        if key in ("watchdog", "진동_에스컬레이션", "agent_상한보고"):
            verdict = "OK (발동 없음)" if not ts else f"확인필요 {len(ts)}건"
        elif not ts:
            verdict = "SKIP 자극 안 걸림"
            skipped.append(label)
        elif want_phase and want_phase not in dist:
            verdict = f"확인필요 ({want_phase} 밖에서만)"
        else:
            verdict = "OK"
        print(f"  {label:22s} {len(ts):5d}  {dist_s:28s} {verdict}")

    # ---- 이웃 흐름이 살아 있었나 ----
    agent_ev = [e for e in ev if e.get("topic") == "agent_collision"]
    hits = [e for e in agent_ev if not e["value"].get("clear")]
    ids = collections.Counter(i for e in hits for i in e["value"].get("ids", []))
    print(f"\n[이웃] agent 충돌 메시지 {len(agent_ev)}건 (그중 hit {len(hits)}건)")
    print(f"       귀속된 machine_id: {dict(ids)}")
    if not hits:
        print("       ** hit 이 0건이다. 이웃 발행이 죽었거나 경로가 안 겹친 것 —")
        print("          이 상태에서는 B-2a / PV-1 커버리지가 없다 **")

    # ---- STOP 경로 ----
    # [FIX] 단순히 두 수를 비교하면 안 된다. 로봇이 이미 SUCCEEDED/IDLE 이면
    # 취소할 goal 이 없어 통지가 안 나오는 것이 정상이다. **주행 중에 들어온
    # stop** 만 골라서 대조해야 A-1 을 제대로 본다.
    stops = [e for e in ev if e.get("topic") == "main_stop_command"]
    nsc_ev = [e for e in ev if e.get("topic") == "nav_stop_complete"]
    st_ev = [e for e in ev if e.get("topic") == "robot_status"]
    ACTIVE = {"RECEIVED_GOAL", "PLANNING", "DRIVING", "PAUSED",
              "RECOVERY_RUNNING", "RECOVERY_SUCCESS", "RECOVERY_FAILURE"}
    driving_stops = matched = 0
    for s_ in stops:
        prev = [x for x in st_ev if x["t"] <= s_["t"]]
        st = prev[-1]["value"] if prev else ""
        if st in ACTIVE:
            driving_stops += 1
            if any(s_["t"] <= n["t"] <= s_["t"] + 15 for n in nsc_ev):
                matched += 1
    idle_stops = len(stops) - driving_stops
    print(f"\n[정지] main_stop {len(stops)}회 "
          f"(주행 중 {driving_stops} / 비주행 {idle_stops})")
    if driving_stops:
        v = "OK" if matched == driving_stops else "** 확인필요 **"
        print(f"       주행 중 stop -> 15초 내 nav_stop_complete: "
              f"{matched}/{driving_stops}  {v}")
        print(f"       (비주행 stop 은 취소할 goal 이 없어 통지가 없는 것이 정상)")

    if skipped:
        print(f"\n[!] 자극이 한 번도 안 걸린 항목 {len(skipped)}개 — 검증됐다고 볼 수 없다:")
        for s in skipped:
            print(f"      {s}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
