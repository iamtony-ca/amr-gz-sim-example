#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 L1-H5] 관제 우선(OP)·nav_stuck(NS)·정적 재시도 초기화(RR) 판정 도구.

판 폴더 하나를 읽어 구간별로 판정한다 (verify/OP_TEST_SCENARIOS_0928.md 공통 판정 지표).
  입력: relay.log([OPS] 표시), poses.log(참값 자세 0.5 s), r<mid>.jsonl(기록기), robots.json
  구간:
    관제 pause   = /nav_pause_flag 가 true 인 동안 (ACS 짧은 pause 포함, 길이별로 따로 센다)
    종료 상태    = robot_status 가 IDLE/SUCCEEDED/CANCELED/FAILED 인 동안
    dwell·도킹   = relay [OPS] dwell/dock 표시 (없으면 도킹은 기록기 dock 이벤트)
    새 명령 직후 = 종료 상태 → 주행 계열 전환 뒤 60 s
  판정:
    금지 구간(관제 pause·종료 상태·dwell·도킹) 변위 < 2 cm (시작 1.5 s 뒤부터 — 감속 거리 제외)
    금지 구간 fleet 기동 시작 0 (decision_state 공지 + behavior_server goal)
    관제 pause 중 fleet 개입 0 (stop_command, request_replan, goal 제거, reroute, nav_stuck TIMEOUT)
    새 명령 직후 60 s 자기 구출 기동(unwedge·교차로 탈출·standoff) 0
    관제 pause·STOP 순간 진행 중이던 behavior goal 회수 지연 ≤ 0.3 s, 이후 변위 < 5 cm
    yaw 목표: success, 제자리 이동 < 5 cm
    정적 replan: 관제 보고(자력 우회 불가) 수, 바퀴(명령)별 첫 replan 시도 번호
사용:
    python3 op_check.py <판 폴더> [--mids 1,2] [--json out.json]
    python3 op_check.py --selftest
"""
import argparse
import bisect
import collections
import datetime
import json
import math
import os
import re
import sys

TERMINAL = ('IDLE', 'SUCCEEDED', 'CANCELED', 'FAILED')
ACTIVE = ('READY', 'RECEIVED_GOAL', 'PLANNING', 'DRIVING', 'PAUSED',
          'RECOVERY_RUNNING', 'RECOVERY_SUCCESS', 'RECOVERY_FAILURE')
MAN_START = ("RETREAT", "] escape", "BACKOFF ")
MAN_EXCL = ("failed", "FAILED", "skip")
# 자기 구출 기동별 발동 기준 [s] (amhs fleet_decision.yaml). OP 수정 뒤에는 무진전 시계가 새 명령에서 다시 시작하므로
# 새 명령 뒤 이 시간 전에 발동하면 "옛 시계로 곧바로 발동" (현장 사고 모양) 이다.
SELF_KINDS = {"unwedge": 75.0, "junction-escape": 20.0, "standoff": 25.0}
SETTLE = 1.5
MOVE_TOL = 0.02
REVOKE_TOL = 0.3
REVOKE_MOVE_TOL = 0.05


# ------------------------------------------------------------------ 읽기
def _hms_to_epoch(hms, ref_epoch):
    """'HH:MM:SS[.mmm]' → epoch. ref_epoch 의 날짜를 쓰고, 12 h 넘게 앞서면 다음 날로 본다(자정 넘김)."""
    h, m, s = hms.split(':')
    ref = datetime.datetime.fromtimestamp(ref_epoch)
    t = ref.replace(hour=int(h), minute=int(m), second=int(float(s)), microsecond=int((float(s) % 1) * 1e6))
    e = t.timestamp()
    if e < ref_epoch - 12 * 3600:
        e += 86400
    elif e > ref_epoch + 12 * 3600:
        e -= 86400
    return e


def load_jsonl(path):
    out = []
    if not os.path.exists(path):
        return out
    for line in open(path, encoding='utf-8'):
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def load_poses(path, names, ref):
    """name → ([t], [(x, y)])"""
    d = {n: ([], []) for n in names}
    if not os.path.exists(path):
        return d
    last_ref = ref
    for line in open(path):
        f = line.split()
        if len(f) < 4 or f[1] not in d:
            continue
        t = _hms_to_epoch(f[0], last_ref)
        last_ref = t
        d[f[1]][0].append(t)
        d[f[1]][1].append((float(f[2]), float(f[3])))
    return d


def load_ops(path, ref):
    """relay.log [OPS] 줄 → [(t, name, text)]"""
    out = []
    if not os.path.exists(path):
        return out
    last_ref = ref
    for line in open(path, encoding='utf-8', errors='replace'):
        m = re.match(r'\[(\d\d:\d\d:\d\d)\] \[OPS\] (\S+) (.*)', line)
        if m:
            t = _hms_to_epoch(m[1], last_ref)
            last_ref = t
            out.append((t, m[2], m[3].strip()))
    return out


# ------------------------------------------------------------------ 구간
def intervals(events, is_on, t_end):
    """[(t, value)] → is_on(value) 가 참인 [(t0, t1)]"""
    out, cur = [], None
    for t, v in events:
        on = is_on(v)
        if on and cur is None:
            cur = t
        elif not on and cur is not None:
            out.append((cur, t))
            cur = None
    if cur is not None:
        out.append((cur, t_end))
    return out


def max_disp(poses, t0, t1):
    ts, xy = poses
    i = bisect.bisect_left(ts, t0)
    j = bisect.bisect_right(ts, t1)
    if j - i < 2:
        return 0.0, j - i
    x0, y0 = xy[i]
    return max(math.hypot(x - x0, y - y0) for x, y in xy[i:j]), j - i


def inside(t, ivs):
    return any(a <= t <= b for a, b in ivs)


# ------------------------------------------------------------------ 판정
def check_robot(mid, name, rec, poses, ops, t_end):
    R = collections.OrderedDict()
    fails = []
    st_ev = [(e['t'], e['value']) for e in rec if e['topic'] == 'robot_status']
    np_ev = [(e['t'], bool(e['value'])) for e in rec if e['topic'] == 'nav_pause_flag']
    pause_iv = intervals(np_ev, bool, t_end)
    term_iv = intervals(st_ev, lambda v: v in TERMINAL, t_end)
    # 새 명령: 종료 → 주행 계열
    new_cmd = []
    prev = None
    for t, v in st_ev:
        if v in ACTIVE and (prev is None or prev in TERMINAL):
            new_cmd.append(t)
        prev = v
    # relay [OPS]
    mine = [(t, txt) for t, n, txt in ops if n == name]

    def ops_iv(start_pat, end_pat):
        out, cur = [], None
        for t, txt in mine:
            if re.search(start_pat, txt) and cur is None:
                cur = t
            elif re.search(end_pat, txt) and cur is not None:
                out.append((cur, t))
                cur = None
        if cur is not None:
            out.append((cur, t_end))
        return out
    dwell_iv = ops_iv(r'^dwell_start|step \S+ dwell start', r'^dwell_end|step \S+ dwell end')
    dock_iv = ops_iv(r'^dock_on', r'^dock_off')
    if not dock_iv:
        dock_iv = intervals([(e['t'], e['value']['docking']) for e in rec if e['topic'] == 'dock'], bool, t_end)
    # fleet 기동 시작. [L1 확인] 기동 규칙은 decision_state 공지를 먼저 내고 전송 단계에서 OP 관문에 막힐 수 있다
    # ("[OP] fleet 기동 불허"). 공지 뒤 1 s 안에 불허가 오면 실제로는 안 움직였다 — 기동으로 세지 않고 따로 센다.
    denies = [e['t'] for e in rec if e['topic'] == 'log:op_불허']
    man = []
    announced_denied = 0
    for e in rec:
        if e['topic'] == 'decision_state':
            v = e['value']
            if any(p in v for p in MAN_START) and not any(p in v for p in MAN_EXCL):
                if any(e['t'] - 0.2 <= td <= e['t'] + 1.0 for td in denies):
                    announced_denied += 1
                    continue
                kind = re.search(r'\[V2 ([a-z-]+)\]', v)
                man.append((e['t'], kind[1] if kind else 'other', v[:80]))
    beh = [(e['t'], e['value']) for e in rec if e['topic'] == 'behavior']
    beh_start = [(t, v) for t, v in beh if v['status'] in (1, 2)]
    for t, v in beh_start:
        man.append((t, 'behavior:' + v['action'], v['goal']))
    man.sort()

    # 1) 금지 구간
    zones = [('관제pause', pause_iv), ('종료상태', term_iv), ('dwell', dwell_iv), ('도킹', dock_iv)]
    for zname, ivs in zones:
        n = len(ivs)
        worst = 0.0
        bad_mv = []
        for a, b in ivs:
            if b - a <= SETTLE + 1.1:
                continue
            d, _ = max_disp(poses, a + SETTLE, b - 0.6)     # 끝 0.6 s 는 뺀다 (재개 순간, 자세 0.5 s 간격)
            worst = max(worst, d)
            if d >= MOVE_TOL:
                # 종료 상태 안의 yaw 목표·새 명령 전이 사이 짧은 흔들림이 아닌지 표시만 한다
                bad_mv.append((round(a, 1), round(b - a, 1), round(d, 3)))
        m_in = [(round(t, 1), k, s) for t, k, s in man if inside(t + 0.0, [(a + 0.3, b) for a, b in ivs])]
        R[f'{zname} 구간'] = {'개수': n, '최대 변위(m)': round(worst, 3), '기동 시작': len(m_in)}
        if bad_mv:
            fails.append(f'{zname}: 변위 ≥ {MOVE_TOL} m {bad_mv[:5]}')
        if m_in:
            fails.append(f'{zname}: fleet 기동 {m_in[:5]}')
    long_p = [(a, b) for a, b in pause_iv if b - a >= 60]
    R['관제pause 구간']['60s 이상'] = len(long_p)
    R['관제pause 구간']['최장(s)'] = round(max((b - a for a, b in pause_iv), default=0), 1)

    # 2) 관제 pause 중 fleet 개입
    iv_in = [(a + 0.3, b) for a, b in pause_iv]
    interv = collections.Counter()
    bt_stop = []
    for e in rec:
        t, tp, v = e['t'], e['topic'], e['value']
        if not inside(t, iv_in):
            continue
        if tp == 'stop_command':
            # [09-29 L5_dense] /stop_command 는 발행자가 여럿이다 — 값으로 가른다:
            #   1 = fleet_decision, 3 = nav_stuck_manager, 2 = BT(moduler32) 의 "403 Detour ping-pong" 경보(Uint8TopicPublisherAction).
            #   BT 자체 정지는 fleet 개입이 아니므로 실패로 세지 않고 참고로 따로 센다 (사용자 판단 대기, CHANGE_STATUS 09-29 04:10).
            if int(v) == 2:
                bt_stop.append(round(t, 1))
                continue
            interv['stop_command(fleet)' if int(v) == 1 else f'stop_command({v})'] += 1
        elif tp in ('request_replan', 'remove_first_goals', 'remove_passed_goals', 'request_reroute') and v is True:
            interv[tp] += 1
        elif tp == 'log:ns_timeout':
            interv['nav_stuck TIMEOUT'] += 1
    R['관제pause 중 fleet 개입'] = dict(interv) or 0
    R['관제pause 중 BT 자체 정지(참고)'] = len(bt_stop)
    if interv:
        fails.append(f'관제pause 중 fleet 개입 {dict(interv)}')

    # 3) 새 명령 직후 자기 구출 기동: 기준 시간 전에 발동 = 옛 시계 (실패), 60 s 안이지만 기준 뒤 = 참고
    #    [10-01 D11 (가)] 직전 종료가 CANCELED/FAILED 이고 그 뒤 180 s 안·0.3 m 안·도킹 없이 받은 새 명령은
    #    fleet 가 무진전 시계를 이어서 센다 (사용자 결정 09-30). 이때는 참값으로 잰 실제 정지 시간(관제 pause 뺀 것)이
    #    기준을 넘었으면 정상(D11 이어 세기)으로 본다. 기준을 못 넘었으면 그대로 실패다.
    pts_t0, pts_xy0 = poses
    dock_any = intervals([(e['t'], e['value']['docking']) for e in rec if e['topic'] == 'dock'], bool, t_end)

    def pose_at(tt):
        i = bisect.bisect_right(pts_t0, tt) - 1
        return pts_xy0[i] if i >= 0 else None

    def real_still(tt):
        i = bisect.bisect_right(pts_t0, tt) - 1
        if i < 0:
            return 0.0
        x0, y0 = pts_xy0[i]
        j = i
        while j > 0 and math.hypot(pts_xy0[j - 1][0] - x0, pts_xy0[j - 1][1] - y0) <= 0.3:
            j -= 1
        paused = sum(max(0.0, min(b, tt) - max(a, pts_t0[j])) for a, b in pause_iv)
        return (tt - pts_t0[j]) - paused

    def carry_ok(t0):
        prev_term = [(t, v) for t, v in st_ev if t < t0 and v in TERMINAL]
        if not prev_term or prev_term[-1][1] not in ('CANCELED', 'FAILED'):
            return False
        # 그 종료 상태에 처음 들어간 시각 (같은 종료 값이 이어지면 첫 것)
        k = len(prev_term) - 1
        t_end_st = prev_term[k][0]
        if t0 - t_end_st > 180.0:
            return False
        a, b = pose_at(t_end_st), pose_at(t0)
        if a is None or b is None or math.hypot(a[0] - b[0], a[1] - b[1]) > 0.3:
            return False
        return not any(x < t0 and y > t_end_st for x, y in dock_any + dock_iv)

    #    기동 하나는 그 직전의 마지막 새 명령 하나와만 대조한다 (fleet 시계를 정하는 것은 그 명령).
    #    fleet 는 위치 추정(TF)으로 무진전을 재고 여기는 gz 참값으로 잰다 — 잼 안에서 앞뒤로 0.3~0.5 m 흔들리면
    #    둘이 갈린다 (L5g_dense1 r2 fleet 102 s / 참값 67 s). 그래서 이어 센 경우의 참값 부족은 참고로만 센다.
    stale, info, carried, carried_short = [], [], [], []
    for t, k, s in man:
        if k not in SELF_KINDS:
            continue
        prior = [c for c in new_cmd if c <= t]
        if not prior or t - prior[-1] > 60:
            continue
        t0 = prior[-1]
        if t - t0 >= SELF_KINDS[k] - 1.0:
            info.append((round(t - t0, 1), k, s))
        elif carry_ok(t0):
            rs = real_still(t)
            (carried if rs >= SELF_KINDS[k] - 1.0 else carried_short).append((round(t - t0, 1), round(rs, 1), k))
        else:
            stale.append((round(t - t0, 1), k, s))
    R['새 명령'] = {'횟수': len(new_cmd), '기준 전 자기 구출(옛 시계)': len(stale), '60s 안 기준 뒤(참고)': len(info),
                  'D11 이어 세기': len(carried) + len(carried_short),
                  'D11 이어 세기 중 참값 정지 < 기준(참고)': carried_short[:5]}
    if stale:
        fails.append(f'새 명령 직후 옛 시계로 자기 구출 기동 {stale[:5]}')

    # 3b) [09-29] pause 해제 직후 옛 시계 자기 구출: 자기 구출 기동 순간의 "실제 정지 시간 − 그 안의 pause 시간" 이
    #     기준 시간보다 짧으면 pause 시간을 무진전으로 센 것 (op_bt_V1 04:31:43, L4·L5 에 19건). 참값 자세로 잰다.
    pts_t, pts_xy = poses
    rstale = []
    for t, k, s in man:
        if k not in SELF_KINDS or not pts_t:
            continue
        i = bisect.bisect_right(pts_t, t) - 1
        if i < 0:
            continue
        x0, y0 = pts_xy[i]
        j = i
        while j > 0 and math.hypot(pts_xy[j - 1][0] - x0, pts_xy[j - 1][1] - y0) <= 0.3:
            j -= 1
        t_leave = pts_t[j]
        paused = sum(max(0.0, min(b, t) - max(a, t_leave)) for a, b in pause_iv)
        eff = (t - t_leave) - paused
        if paused > 1.0 and eff < SELF_KINDS[k] - 1.0:
            rstale.append((round(eff, 1), round(paused, 1), k, s[:60]))
    R['pause 해제 직후 옛 시계 자기 구출'] = len(rstale)
    if rstale:
        fails.append(f'pause 시간을 무진전으로 센 자기 구출 (실제 정지−pause s, pause s, 종류) {rstale[:5]}')

    # 4) 회수 지연: 관제 pause 상승·CANCELED 진입 순간 진행 중이던 behavior goal
    goal_hist = collections.defaultdict(list)
    for t, v in beh:
        goal_hist[(v['action'], v['goal'])].append((t, v['status']))
    triggers = ([(a, '관제pause') for a, _ in pause_iv] + [(t, 'CANCELED') for t, v in st_ev if v == 'CANCELED']
                + [(a, '도킹') for a, _ in intervals([(e['t'], e['value']['docking']) for e in rec if e['topic'] == 'dock'],
                                                   bool, t_end)])
    revokes = []
    # [09-29 L4m_1] 회수 뒤 변위는 그 조건(관제 pause·도킹)이 이어지는 동안만 잰다. 0.1 s flow control pause 로 회수된 뒤
    #   pause 가 풀려 정상 주행하는 것을 "회수 뒤 이동" 으로 세던 오판을 막는다. CANCELED 는 3 s 그대로.
    dock_iv_all = intervals([(e['t'], e['value']['docking']) for e in rec if e['topic'] == 'dock'], bool, t_end)

    def hold_end(tt, why):
        ivs = pause_iv if why == '관제pause' else dock_iv_all if why == '도킹' else None
        if why == 'CANCELED':
            # [10-01 D14 검증] CANCELED 는 다음 새 명령(RECEIVED_GOAL)까지만 본다. Move 직후 Move 면 1.2 s 뒤 새 goal 로
            #   정상 출발하는데, 그 움직임을 "회수 뒤 이동" 으로 세던 오판을 막는다 (L5k_mm 5건, 0.10~0.135 m).
            return next((t for t, v in st_ev if t > tt + 0.05 and v == 'RECEIVED_GOAL'), float('inf'))
        if ivs is None:
            return float('inf')
        return next((b2 for a2, b2 in ivs if a2 - 0.05 <= tt <= b2), tt)

    def after_disp(x, tt, why):
        w1 = min(x + 3.0, hold_end(tt, why) - 0.1)
        return max_disp(poses, x + 0.5, w1)[0] if w1 > x + 0.5 else 0.0

    for tt, why in triggers:
        for key, h in goal_hist.items():
            running = [s for t, s in h if t <= tt]
            if running and running[-1] in (1, 2):
                end = next(((t, s) for t, s in h if t > tt and s in (4, 5, 6)), None)
                lag = (end[0] - tt) if end else None
                d = after_disp(end[0] if end else tt, tt, why)
                revokes.append({'why': why, 'action': key[0], 'lag': None if lag is None else round(lag, 2),
                                'status': end[1] if end else None, 'after_move': round(d, 3)})
    # 곡선 후진(BT)은 behavior goal 이 없다 — decision_state 의 [V2 yield] RETREAT ~ DONE/FAILED/회수 구간으로 본다
    ys, yiv = None, []
    for e in rec:
        if e['topic'] != 'decision_state':
            continue
        v = e['value']
        if '[V2 yield] RETREAT' in v and ys is None:
            ys = e['t']
        elif ys is not None and ('[V2 yield] DONE' in v or '[V2 yield] FAILED' in v or '[OP] maneuver revoked' in v):
            # [09-29] OP 회수는 같은 순간 `[V2 yield] FAILED (허가 상실 — …)` 가 `[OP] maneuver revoked` 보다 먼저 온다 — 둘 다 OP 회수로 본다
            yiv.append((ys, e['t'], '[OP] maneuver revoked' in v or '허가 상실' in v))
            ys = None
    for tt, why in triggers:
        for a, b, by_op in yiv:
            # [10-02] 스스로(DONE/FAILED) 끝난 뒤에 시작된 pause 는 회수 대상이 아니다 (D4_dense1 r1 01:09:50: DONE .766 → 흐름제어 0.1 s pause .811).
            #   +0.05 s 여유는 회수가 같은 순간 기록되는 경우(by_op)에만 둔다.
            if a < tt <= b + (0.05 if by_op else 0.0):
                d = after_disp(b, tt, why)
                revokes.append({'why': why, 'action': 'yield(BT)', 'lag': round(b - tt, 2) if by_op else None,
                                'status': 'revoked' if by_op else 'ended', 'after_move': round(d, 3)})
    R['기동 회수'] = revokes or 0
    for r in revokes:
        if r['lag'] is None or r['lag'] > REVOKE_TOL or r['after_move'] >= REVOKE_MOVE_TOL:
            fails.append(f'기동 회수 느림/이동 {r}')

    # 5) yaw 목표 — 제자리 이동은 참값 자세(poses.log)로 잰다. relay 의 xy_shift 는 위치 추정(amcl) 값이라
    #    회전 중 흔들림이 섞인다 (L1 실측: 추정 5.8 cm, 참값 0.000 m).
    sends = [(t, txt) for t, txt in mine if txt.startswith('yaw_goal_send')]
    yaws = [(t, txt) for t, txt in mine if txt.startswith('yaw_goal_result')]
    ybad, ymax = [], 0.0
    for (t1, y) in yaws:
        t0 = max((t for t, _ in sends if t <= t1), default=t1 - 90)
        d, _ = max_disp(poses, t0, t1 + 1.0)
        ymax = max(ymax, d)
        if 'result=success' not in y or d >= 0.05:
            ybad.append(f'{y} 참값이동={d:.3f}')
    R['yaw 목표'] = {'횟수': len(yaws), '실패·이동': len(ybad), '참값 최대 이동(m)': round(ymax, 3)}
    if ybad:
        fails.append(f'yaw 목표 {ybad[:3]}')

    # 6) 시나리오 단계 기대 결과
    unexp = [txt for t, txt in mine if 'UNEXPECTED' in txt]
    R['시나리오 단계'] = {'끝난 단계': sum(1 for t, txt in mine if re.search(r'step \S+ \w+ end', txt)),
                     '기대와 다름': len(unexp)}
    if unexp:
        fails.append(f'시나리오 기대와 다름 {unexp[:3]}')

    # 7) 정적 replan 재시도
    tries = [(e['t'], e['value']['msg']) for e in rec if e['topic'] == 'log:진동_replan시도']
    esc = [e['t'] for e in rec if e['topic'] == 'log:진동_에스컬레이션']
    firsts = []
    bounds = new_cmd + [t_end]
    for i in range(len(new_cmd)):
        k = [int(re.search(r'시도 (\d+)/', m)[1]) for t, m in tries
             if bounds[i] <= t < bounds[i + 1] and re.search(r'시도 (\d+)/', m)]
        if k:
            firsts.append(k[0])
    R['정적 replan'] = {'시도': len(tries), '관제 보고(자력 우회 불가)': len(esc),
                      '명령별 첫 시도 번호': firsts[:30],
                      'retry reset': sum(1 for e in rec if e['topic'] == 'log:retry_reset'),
                      '자리 벗어남': sum(1 for e in rec if e['topic'] == 'log:정적_자리벗어남')}
    R['nav_stuck TIMEOUT'] = sum(1 for e in rec if e['topic'] == 'log:ns_timeout')
    R['[OP] 회수·불허'] = (sum(1 for e in rec if e['topic'] == 'log:op_회수'), len(denies))
    R['공지 뒤 불허(안 움직임)'] = announced_denied
    # [09-28 1번 _op_may 적용 뒤] 공지를 내기 전에 불허된 기동 (공지·pause·시도 횟수 없음). 기록기 표지 op_사전불허.
    R['사전 불허(공지 없음)'] = sum(1 for e in rec if e['topic'] == 'log:op_사전불허')
    return R, fails


def run(d, mids=None, as_json=None):
    cfg = json.load(open(os.path.join(d, 'robots.json')))
    robots = [(r['mid'], r['name']) for r in cfg['robots'] if mids is None or r['mid'] in mids]
    recs = {mid: load_jsonl(os.path.join(d, f'r{mid}.jsonl')) for mid, _ in robots}
    allt = [e['t'] for rec in recs.values() for e in rec]
    if not allt:
        print('기록 없음')
        return 2
    ref, t_end = min(allt), max(allt)
    poses = load_poses(os.path.join(d, 'poses.log'), [n for _, n in robots], ref)
    ops = load_ops(os.path.join(d, 'relay.log'), ref)
    total_fail = 0
    report = {}
    print(f'== {d}  ({(t_end - ref) / 60:.1f} 분)')
    for mid, name in robots:
        R, fails = check_robot(mid, name, recs[mid], poses[name], ops, t_end)
        if R.get('사전 불허(공지 없음)') == 0 and os.path.exists(os.path.join(d, f'r{mid}.log')):
            # 표지가 없던 기록기로 돈 판(09-28 16:40 전) — launch 로그에서 센다 (참고용, throttle 10 s 로 줄어든 수)
            n = sum(1 for ln in open(os.path.join(d, f'r{mid}.log'), errors='replace') if '[OP] 기동 조건은 됐지만 불허' in ln)
            if n:
                R['사전 불허(공지 없음)'] = f'{n} (launch 로그)'
        report[name] = {'결과': R, '실패': fails}
        print(f'--- {name}')
        for k, v in R.items():
            print(f'  {k}: {v}')
        for f in fails:
            print(f'  ✗ {f}')
        total_fail += len(fails)
    print(f'== 판정: {"통과" if total_fail == 0 else f"실패 {total_fail}건"}')
    if as_json:
        json.dump(report, open(as_json, 'w'), ensure_ascii=False, indent=1)
    return 0 if total_fail == 0 else 1


# ------------------------------------------------------------------ 자체 시험
def selftest():
    import tempfile
    base = 1790000000.0

    def hms(t):
        return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]

    def build(dirp, move_in_pause=False, man_in_dwell=False, slow_revoke=False, unwedge_after_cmd=False, carry=None):
        json.dump({'robots': [{'mid': 1, 'name': 'r1'}]}, open(f'{dirp}/robots.json', 'w'))
        rec, poses, ops = [], [], []

        def w(t, tp, v):
            rec.append({'t': base + t, 'topic': tp, 'value': v})
        x = 0.0
        # 0~10 주행, 10~40 관제 pause, 40~60 주행, 60 SUCCEEDED, 60~120 dwell(60~90 도킹), 120 새 명령
        for k in range(0, 300):
            t = k * 0.5
            if t < 10 or 40 <= t < 60 or t >= 121:
                x += 0.25
            if move_in_pause and 20 <= t < 22:
                x += 0.05
            poses.append(f'{hms(base + t)} r1 {x:.3f} 0.000 0.0\n')
        w(0, 'robot_status', 'RECEIVED_GOAL'); w(1, 'robot_status', 'DRIVING')
        w(8, 'decision_state', '[V2 yield] RETREAT to (1,2) [바로 뒤]')
        w(8, 'behavior', {'action': 'backup', 'goal': 'aa', 'status': 2})
        w(10 + (1.0 if slow_revoke else 0.1), 'behavior', {'action': 'backup', 'goal': 'aa', 'status': 5})
        w(10, 'nav_pause_flag', True); w(40, 'nav_pause_flag', False)
        if carry:
            # [10-01 D11] 60 s 에 carry(CANCELED/SUCCEEDED) → 85 s 같은 자리 새 명령 → 88 s junction-escape (실제 정지 28 s)
            xs = {}
            for k in range(0, 300):
                t = k * 0.5
                xs[t] = min(t, 10) * 0.5 + max(0.0, min(t, 60) - 40) * 0.5
            poses[:] = [f'{hms(base + t)} r1 {xs[t]:.3f} 0.000 0.0\n' for t in sorted(xs)]
            w(60, 'robot_status', carry)
            w(85, 'robot_status', 'RECEIVED_GOAL'); w(86, 'robot_status', 'DRIVING')
            w(88, 'decision_state', '[V2 junction-escape] RETREAT 1.2 m (area 2)')
            w(149, 'robot_status', 'DRIVING')
            with open(f'{dirp}/r1.jsonl', 'w') as f:
                for e in rec:
                    f.write(json.dumps(e, ensure_ascii=False) + '\n')
            open(f'{dirp}/poses.log', 'w').writelines(poses)
            open(f'{dirp}/relay.log', 'w').close()
            return
        w(60, 'robot_status', 'SUCCEEDED')
        if man_in_dwell:
            w(80, 'decision_state', '[V2 push] RETREAT 0.5 m')
        w(120, 'robot_status', 'RECEIVED_GOAL'); w(121, 'robot_status', 'DRIVING')
        if unwedge_after_cmd:
            w(125, 'decision_state', '[V2 unwedge] escape 뒤 0.7 m')
        w(149, 'robot_status', 'DRIVING')
        ops += [(60, 'dwell_start loop=1 sec=60 dock=30'), (60, 'dock_on'), (90, 'dock_off'), (120, 'dwell_end loop=1')]
        with open(f'{dirp}/r1.jsonl', 'w') as f:
            for e in rec:
                f.write(json.dumps(e, ensure_ascii=False) + '\n')
        open(f'{dirp}/poses.log', 'w').writelines(poses)
        with open(f'{dirp}/relay.log', 'w') as f:
            for t, txt in ops:
                f.write(f'[{hms(base + t)[:8]}] [OPS] r1 {txt}\n')

    cases = [('정상', {}, 0), ('pause 중 이동', {'move_in_pause': True}, 1),
             ('dwell 중 기동', {'man_in_dwell': True}, 1), ('회수 느림', {'slow_revoke': True}, 1),
             ('새 명령 직후 unwedge', {'unwedge_after_cmd': True}, 1),
             ('D11 CANCELED 뒤 같은 자리 새 명령 → 이어 센 junction-escape', {'carry': 'CANCELED'}, 0),
             ('D11 SUCCEEDED 뒤 새 명령 → 옛 시계 junction-escape', {'carry': 'SUCCEEDED'}, 1)]
    bad = 0
    for name, kw, want_fail in cases:
        with tempfile.TemporaryDirectory() as td:
            build(td, **kw)
            rec = load_jsonl(f'{td}/r1.jsonl')
            ref = rec[0]['t']
            R, fails = check_robot(1, 'r1', rec, load_poses(f'{td}/poses.log', ['r1'], ref)['r1'],
                                   load_ops(f'{td}/relay.log', ref), max(e['t'] for e in rec) + 1)
            ok = (len(fails) > 0) == bool(want_fail)
            bad += not ok
            print(f"  {'OK ' if ok else 'NG '} {name}: 실패 {len(fails)}건 {fails[:2]}")
    print('== 자체 시험 ' + ('통과' if bad == 0 else f'실패 {bad}'))
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir', nargs='?')
    ap.add_argument('--mids', default=None)
    ap.add_argument('--json', default=None)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    mids = [int(x) for x in a.mids.split(',')] if a.mids else None
    return run(a.dir, mids, a.json)


if __name__ == '__main__':
    sys.exit(main())
