#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-6 / B-7 집계 - 막힌 이웃 한 대 앞에서 실제로 무슨 일이 벌어지는가.

B-6: ID 가 작은 이웃(내가 양보) vs 큰 이웃(상대가 양보) 두 조건을 같은 기하로
     돌려 **한 번 막힐 때 실제로 버리는 시간**을 잰다. 150s / 2s 는 상한이고,
     Early Exit(3s) 가 있어서 실제 값은 다를 수 있다. 그 실제 값을 본다.

B-7: agent 쪽에는 replan 재시도 횟수를 세는 곳이 없다(정적 쪽 static_max_replan_retry
     대비). 같은 상대에게 replan 을 몇 번 쐈는지, 그때마다 **경로가 실제로
     바뀌었는지**(/plan 지문), 끝내 에스컬레이션이 있었는지를 센다.

  python3 report_b67.py --jsonl /tmp/b67_A.jsonl [--label A]
"""
import argparse
import collections
import datetime
import json
import re
import sys


def load(path):
    ev = []
    for line in open(path, encoding="utf-8", errors="replace"):
        try:
            ev.append(json.loads(line))
        except Exception:
            pass
    return ev


def hhmmss(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jsonl", required=True)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    ev = load(a.jsonl)
    if not ev:
        print("기록이 비었다."); return 2
    t0, t1 = ev[0]["t"], ev[-1]["t"]

    def of(topic):
        return [e for e in ev if e.get("topic") == topic]

    print("=" * 78)
    print(f" B-6 / B-7 집계   {a.label}   {hhmmss(t0)} ~ {hhmmss(t1)}"
          f"  ({(t1 - t0) / 60:.1f}분)")
    print("=" * 78)

    # ---- 어떤 이웃이 잡혔나 -------------------------------------------
    hits = [e for e in of("agent_collision") if not e["value"].get("clear")]
    ids = collections.Counter(i for e in hits for i in e["value"].get("ids", []))
    print(f"\n[이웃] agent 충돌 hit {len(hits)}건, 귀속 machine_id {dict(ids)}")
    if not hits:
        print("  ** hit 0건. 이웃이 경로에 안 걸렸다. 이 기록으로는 판정 불가 **")

    # ---- 결정 종류 ------------------------------------------------------
    st = collections.Counter()
    for e in of("decision_state"):
        m = re.match(r"(TYPE_\d+):\s*PAUSE\s*([\d.]+)", str(e["value"]))
        if m:
            st[(m.group(1), float(m.group(2)))] += 1
    print(f"\n[결정] decision_state 로 본 판정 종류")
    for (ty, sec), n in sorted(st.items(), key=lambda kv: -kv[1]):
        print(f"    {ty:9s} 대기목표 {sec:6.1f}s   {n:4d}회")

    # ---- 막힘 1회당 실제로 버린 시간 -----------------------------------
    starts = [(e["t"], e["value"]["msg"]) for e in of("log:agent_pause시작")]
    ends = sorted([(e["t"], "타임아웃후재개") for e in of("log:agent_재개")]
                  + [(e["t"], "조기재개") for e in of("log:agent_조기재개")])
    episodes = []
    for i, (ts, msg) in enumerate(starts):
        nxt = starts[i + 1][0] if i + 1 < len(starts) else float("inf")
        e = next(((te, how) for te, how in ends if ts < te < nxt), None)
        goal = re.search(r"PAUSE for ([\d.]+)s", msg)
        episodes.append({
            "t": ts,
            "goal": float(goal.group(1)) if goal else None,
            "dur": (e[0] - ts) if e else None,
            "how": e[1] if e else "미종결",
        })
    print(f"\n[B-6] 막힘 에피소드 {len(episodes)}건 — 목표 대기 vs 실제로 버린 시간")
    by_goal = collections.defaultdict(list)
    for ep in episodes:
        by_goal[ep["goal"]].append(ep)
    print(f"    {'목표(s)':>8s} {'건수':>5s} {'실제 중앙값':>11s} {'최대':>8s} "
          f"{'조기재개':>8s} {'타임아웃':>8s} {'미종결':>7s}")
    for goal in sorted(by_goal, key=lambda x: (x is None, x)):
        eps = by_goal[goal]
        durs = sorted(d["dur"] for d in eps if d["dur"] is not None)
        med = durs[len(durs) // 2] if durs else float("nan")
        mx = durs[-1] if durs else float("nan")
        early = sum(1 for d in eps if d["how"] == "조기재개")
        to = sum(1 for d in eps if d["how"] == "타임아웃후재개")
        un = sum(1 for d in eps if d["how"] == "미종결")
        gs = "?" if goal is None else f"{goal:.1f}"
        print(f"    {gs:>8s} {len(eps):>5d} {med:>11.1f} {mx:>8.1f} "
              f"{early:>8d} {to:>8d} {un:>7d}")
    tot = sum(d["dur"] for d in episodes if d["dur"])
    print(f"    막힘으로 버린 총 시간 {tot:.0f}s  "
          f"(기록 전체 {(t1 - t0):.0f}s 의 {100 * tot / max(t1 - t0, 1):.0f}%)")

    # ---- B-7: replan 을 몇 번 쐈고 경로가 바뀌었나 ---------------------
    acts = of("log:agent_조치발행")
    plans = of("plan")
    print(f"\n[B-7] agent 쪽 조치(replan/reroute) 발행 {len(acts)}회")
    kinds = collections.Counter(
        re.search(r"command\s*:\s*\S*?(\w+)$", e["value"]["msg"].strip()).group(1)
        if re.search(r"command\s*:\s*\S*?(\w+)$", e["value"]["msg"].strip()) else "?"
        for e in acts)
    for k, n in kinds.most_common():
        print(f"    {k:26s} {n:4d}회")

    changed = same = noplan = 0
    for e in acts:
        before = [p for p in plans if p["t"] <= e["t"]]
        after = [p for p in plans if e["t"] < p["t"] <= e["t"] + 5.0]
        if not after:
            noplan += 1
        elif before and after[-1]["value"]["sig"] == before[-1]["value"]["sig"]:
            same += 1
        else:
            changed += 1
    print(f"\n    조치 후 5초 안에 /plan 이…")
    print(f"      경로가 **바뀌었다**        {changed:4d}회")
    print(f"      지문이 같다(그대로)        {same:4d}회")
    print(f"      새 /plan 이 아예 없다      {noplan:4d}회")
    if len(plans) >= 2:
        sigs = collections.Counter(p["value"]["sig"] for p in plans)
        print(f"    /plan 총 {len(plans)}건, 서로 다른 경로 {len(sigs)}종")
        top = sigs.most_common(3)
        for sg, n in top:
            ex = next(p for p in plans if p["value"]["sig"] == sg)["value"]
            print(f"      {sg}  {n:4d}회  점 {ex['n']:4d}  길이 {ex['len']:6.2f}m")

    # ---- 에스컬레이션이 있었나 ------------------------------------------
    esc = of("log:진동_에스컬레이션")
    print(f"\n[B-7] 에스컬레이션(자력 우회 불가 보고) {len(esc)}회 "
          f"— 정적 쪽에만 있는 기능이다. agent 쪽 조치 {len(acts)}회에 대해 "
          f"{'0회가 맞다(카운터 자체가 없음)' if not esc else '정적 쪽에서 발생'}")

    # ---- 주행이 되긴 했나 ------------------------------------------------
    stat = [e["value"] for e in of("robot_status")]
    print(f"\n[주행] robot_status 전이 {len(stat)}건: "
          f"{dict(collections.Counter(stat).most_common(6))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
