#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-07 PREFIELD 준비 5] 현장 전 sim 회귀 시험 판 하나의 관문 (PREFIELD_TEST_PLAN_1007.md §3).

    python3 pf_gate.py <판 폴더> <계획 이름> [--first-corner] [--no-overlap] [--quiet]

끝난 판 하나를 읽어 한국어 보고를 찍고 <판 폴더>/pf_gate.json 을 쓴다.
종료 코드: 0 = 통과 (soft 경고·미측정 항목이 있을 수 있음), 1 = hard fail (chain 을 멈춘다), 2 = 사용법·폴더 오류.
판 폴더의 다른 파일은 고치지 않는다 (op_check·body_overlap 의 JSON 은 임시 폴더에 쓰고 결과만 pf_gate.json 에 담는다).

기존 분석 도구의 결과를 쓴다 (다시 구현하지 않는다):
  op_check.py (--json, 판 폴더 직접 실행 — analysis.txt 는 tail -12 로 잘려 로봇별 값이 빠진다)
  mindist.py · bt_in_pause.py · longest_still.py · tangle_rate.py · ab_summary.py — analysis.txt (analyze_run.sh) 의 같은 절이
      있으면 그것을, 없거나 읽을 수 없으면 도구를 직접 돌린다
  active_still.py · experiments/body_overlap.py — 직접 돌린다 (analysis.txt 에 없음)

[기록기 번호 함정] run_ab.sh 는 기록기를 i = 1..N 으로 띄우고 ROS_DOMAIN_ID = 42 + i, 출력 r<i>.jsonl 로 쓴다. 로봇의 domain 은
  gen_robot_cfg 가 42 + mid 로 준다. mid 가 1..N 이 아닌 판 (예: corner_r23 = mid 2·3) 에서는 r1.jsonl 이 r2 의 기록,
  r2.jsonl 이 r3 의 기록이다 — op_check·bt_in_pause 는 r<mid>.jsonl 을 읽으므로 엉뚱한 로봇과 짝짓는다.
  이 관문은 그런 판이면 임시 폴더에 r<mid>.jsonl → r<domain-42>.jsonl 링크를 만들어 그 위에서 도구를 돌린다.
  pose_logger 도 --robot r1..rN 만 기록해 mid 가 N 보다 큰 로봇은 poses.log 에 없다 — 그 로봇의 자세 항목은 미측정으로 적는다.

hard (하나라도 실패면 exit 1):
  traceback      r<N>.log 의 'Traceback (most recent call last)' — 종료 순간의 무해한 것 ('rcl_shutdown already called'·
                 ExternalShutdownException, 파일 끝 300 줄 안의 KeyboardInterrupt) 만 뺀다. 10-07 까지의 op_* 판 r<N>.log 에는
                 그런 종료 traceback 이 한 건도 없었다 (기록기 rec_r*.log 의 종료 traceback 은 r<N>.log 가 아니라 세지 않는다).
                 참고로 ab_summary '노드사망' 과 watch.log '!! 노드 사망' 도 함께 적는다.
  node_death     launch 의 'process has died' — 파일 끝 300 줄 안의 신호 종료 (-2·-9·-15) 는 판 정리로 보고 뺀다.
                 path_validator_node 가 죽고 같은 이름으로 다시 뜬 것 (PV-2, respawn=True, 09-18 이후 알려진 세그폴트) 은
                 soft 로 내린다 — 그 밖의 노드 사망·respawn 안 된 사망은 hard.
  same_spot      'no valid path found' 줄 중 plugin 이 GridBased·StaticGridBased 이고 from (X) 와 to (X) 문자열이 같은 것
                 (op_batch5/chain_v.sh 와 같은 기준). 다른 plugin 의 같은 자리 실패·0.10 m 안 근접 실패는 soft 로 따로 센다.
  q40            (--first-corner) '[Q40] same-spot' 줄 > 0 — overlay 없이 amhs planner 가 올라왔다는 유일한 증거.
  mindist        mindist.py 최소 중심거리 < 0.63 m 이면 실패. poses.log 에 로봇이 2 대 미만이면 미측정 (1 대 판은 해당 없음).
  op_*           op_check.py --json 의 로봇별 결과:
                   op_pause_maneuver   '관제pause 구간'.'기동 시작' 합 = 0
                   op_pause_intervene  '관제pause 중 fleet 개입' = 0 (stop_command(fleet)·replan·goal 제거·reroute·nav_stuck TIMEOUT).
                                       §3 은 "fleet 기동" 만 적었지만 같은 관제 우선 묶음이고 op_check 가 실패로 세는 항목이라 hard 에 넣었다.
                   idle_maneuver       '종료상태'·'dwell'·'도킹' 구간 '기동 시작' 합 = 0 (명령 없는 상태)
                   pause_old_clock     'pause 해제 직후 옛 시계 자기 구출' 합 = 0
                   revoke_lag          '기동 회수' 의 lag 가 None (회수 안 됨) 이거나 > 0.3 s 인 것 = 0
                 관제 pause 구간이 하나도 없으면 pause 항목은, 종료 구간이 없으면 idle 은, 회수 기회가 없으면 revoke 는 미측정.
                 op_check 의 나머지 실패 (금지 구간 변위 ≥ 2 cm, 회수 뒤 이동 ≥ 5 cm, 새 명령 직후 옛 시계, yaw) 는 soft 로 모두 적는다.
  bt_override    bt_in_pause.py '관제우선무시' 합 = 0
  maneuver_dist  fleet 기동 1 회 > 0.47 m 없음. 두 가지로 잰다:
                   (가) 공지 거리: decision_state 의 'RETREAT x m'·'BACKOFF x m'·'escape … x m'·'[V2 swap] HOLD (step k/n, x m)'.
                        표기 자릿수의 반올림 폭을 뺀 값이 0.47 을 넘을 때만 실패 ('[V2 unwedge] escape 뒤 0.5 m' 는 {:.1f} 로 찍힌
                        0.45 m — 실패 아님, '[V2 swap] BACKOFF 0.65 m' 는 실패).
                   (나) 참값 후진 거리: 기동 공지 (op_check 와 같은 MAN_START, 1 s 안의 공지는 한 기동) 부터 명시적 끝 표지
                        (decision_state 의 DONE·FAILED·revoked·HOLD·'RUN (after retreat)', behavior status 3~6,
                        r<mid>.log 의 '[V2 junction-escape] 빠져나오기 완료/실패') + 0.5 s 까지, poses.log 0.5 s 표본에서
                        차체 yaw 기준 뒤쪽으로 움직인 구간 길이의 합 (한 표본 간격 뒤쪽 성분 < -5 mm 인 것만).
                        ('[V2 unwedge] escape 앞 …' 처럼 앞쪽 탈출이면 앞쪽 성분 > 5 mm 인 구간을 센다.)
                        앞쪽 주행은 세지 않는다 — 공지 직후 BT 가 계속 앞으로 몰아 생긴 이동을 기동으로 오인하지 않기 위해서다
                        (D14 r1 11:38:14: BackUp 0.30 이 DRIVING 중에 돌아 앞으로 0.49 m — 순 이동으로 재면 가짜 실패).
                        끝 표지가 60 s 안에 없거나 다음 기동이 먼저 오면 그 기동은 미측정으로 센다 (soft 에 수).
                 둘 중 하나라도 0.47 을 넘으면 실패. 순 이동 최대값은 참고로 soft 에 적는다.
  scenario       relay.log 'UNEXPECTED(' 줄 + 'scenario_invalid' 줄 + scenario_invalid_* 표지 파일 = 0
  op_resume      관제 resume 이 실제로 나갔는가 (Q45-2 교착 모양, §2 3번 "교착 없음"):
                   relay 'op resume 보류 Ns' 의 N ≥ 60 이거나, op_pause_start 뒤 dur + 60 s 가 relay 마지막 줄보다 앞서는데
                   op_pause_end 가 없으면 실패. 관제 pause 를 걸지 않은 판은 해당 없음.
  run_data       relay.log·poses.log·r<mid>.log 가 있고 relay 에 [OK]·[OPS] 줄이 있어야 한다 (판이 아예 안 돌았으면 실패).

soft (기록만):
  watch.log '!! 충돌 의심' (중심 < 0.73 m) 수, body_overlap.py 요약 줄, mindist 0.73 m 미만 진입 수, tangle_rate·longest_still·
  active_still, 처리량 = 로봇별 '[rK] [OK] loop N' 최대 N 의 합 (D14 105·D15 93 방식), relay [FAIL: 수 (op_stop 따로),
  'maneuver_seen -> op_pause' 수와 'op_pause 무시 why=maneuver' 수, '17 중' 수 (0 이면 미시험), 시나리오 미완료 로봇,
  CPU (res_monitor.log 의 판 구간: 1 분 평균 최대·60 % 이상 표본·FREQ_LOW 수), op_check 기타 실패, PV-2 respawn.
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import bisect
import collections
import datetime
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

X = os.path.dirname(os.path.abspath(__file__))           # experiments/
H = os.path.dirname(X)                                   # harness/multi/
RES_LOG = os.environ.get('PF_RES_LOG', _SP.SIM_RUNS + '/res_monitor.log')

ANSI = re.compile(r'\x1b\[[0-9;]*m')
LOGTS = re.compile(r'\[(?:INFO|WARN|ERROR|DEBUG|FATAL) (\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+) ')
PLAN_FAIL = re.compile(r'(\w+) plugin failed to plan from \(([^)]*)\) to \(([^)]*)\)')
MAN_START = ("RETREAT", "] escape", "BACKOFF ")          # op_check.py 와 같은 기동 시작 표지
MAN_EXCL = ("failed", "FAILED", "skip")
MAN_DIST = re.compile(r'(?:RETREAT|BACKOFF|escape\D{0,12}?)\s([0-9]+(?:\.[0-9]+)?) m\b')
HOLD_DIST = re.compile(r'\[V2 swap\] HOLD \(step \d+/\d+, ([0-9]+(?:\.[0-9]+)?) m\)')
END_MARKS = ('DONE', 'FAILED', 'revoked', 'HOLD', 'RUN (after')
MAN_LIMIT = 0.47
CENTER_LIMIT = 0.63
REVOKE_TOL = 0.3
TAIL_LINES = 300

PASS, FAIL, UNMEAS, NA = '통과', '실패', '미측정', '해당 없음'
# [11-05 롱런] 도구 timeout (300·600·900 s) 배율. 판이 60 분 이하면 1 (예전과 같다), 넘으면 판 시간 수 (올림) 만큼 늘린다
#   — 10 h 판의 op_check·body_overlap 이 900 s 에 끊겨 '미측정' 이 되지 않게. Gate.load 가 정한다. PF_TIMEOUT_SCALE=<배율> 로 덮어쓴다.
#   [11-05 fix] PF_TIMEOUT_SCALE<=0 은 '제한 없음' (analyze_run.sh 의 ANALYZE_TIMEOUT=0 과 같은 뜻 — 예전: 모든 도구가 즉시 시간 초과).
TO_SCALE = 1.0


# ------------------------------------------------------------------ 공통
def run_tool(args, timeout=900):
    timeout = timeout * TO_SCALE if TO_SCALE > 0 else None   # [11-05 롱런] <=0 = 제한 없음
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    try:
        p = subprocess.run([sys.executable] + args, capture_output=True, text=True, timeout=timeout, env=env)
        return p.returncode, p.stdout + (('\n' + p.stderr) if p.stderr.strip() else '')
    except subprocess.TimeoutExpired:
        return -1, f'시간 초과 ({timeout} s)'
    except OSError as e:
        return -1, str(e)


def read_lines(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8', errors='replace') as f:
        return [ANSI.sub('', ln.rstrip('\n')) for ln in f]


def hms_to_epoch(hms, ref):
    """'HH:MM:SS[.mmm]' → epoch. ref 의 날짜를 쓰고 12 h 넘게 어긋나면 하루를 더하거나 뺀다 (자정 넘김)."""
    h, m, s = hms.split(':')
    d = datetime.datetime.fromtimestamp(ref)
    t = d.replace(hour=int(h), minute=int(m), second=0, microsecond=0).timestamp() + float(s)
    if t < ref - 43200:
        t += 86400
    elif t > ref + 43200:
        t -= 86400
    return t


def sections(text):
    out, cur = {}, None
    for ln in text.splitlines():
        if ln.startswith('## '):
            cur = ln[3:].split()[0]
            out[cur] = []
        elif cur:
            out[cur].append(ln)
    return {k: '\n'.join(v) for k, v in out.items()}


def _rec_by_mid(d):
    """[S5 b2] RUN_INFO 에 rec_by=mid 줄이 있으면 기록기 출력이 r<mid>.jsonl (도메인과 무관). 없으면 옛 규칙 (domain-42)."""
    try:
        return any(ln.strip() == 'rec_by=mid' for ln in open(os.path.join(d, 'RUN_INFO'), errors='replace'))
    except OSError:
        return False


class Gate:
    def __init__(self, run_dir, plan, first_corner, overlap=True):
        self.d = os.path.abspath(run_dir.rstrip('/'))
        self.plan = plan
        self.first_corner = first_corner
        self.overlap = overlap
        self.hard = []          # dict(key, label, status, value, detail)
        self.soft = []          # dict(key, label, value, warn)
        self.notes = []
        self.tmp = tempfile.mkdtemp(prefix='pf_gate_')
        self.view = self.d

    # -------------------------------------------------------------- 기록
    def H(self, key, label, status, value, detail=''):
        self.hard.append({'key': key, 'label': label, 'status': status, 'value': value, 'detail': detail})

    def S(self, key, label, value, warn=False):
        self.soft.append({'key': key, 'label': label, 'value': value, 'warn': bool(warn)})

    # -------------------------------------------------------------- 준비
    def load(self):
        cfgp = os.path.join(self.d, 'robots.json')
        self.robots = []
        if os.path.exists(cfgp):
            cfg = json.load(open(cfgp))
            for r in cfg.get('robots', []):
                rec = int(r.get('domain', 42 + int(r['mid']))) - 42
                # [S5 b2] rec_by=mid 판 (도메인 150+/170+) 은 r<mid>.jsonl. 표식 없는 옛 Isaac 판도 domain-42 파일이 없고 r<mid> 가 있으면 mid
                if _rec_by_mid(self.d) or (not os.path.exists(os.path.join(self.d, f'r{rec}.jsonl'))
                                           and os.path.exists(os.path.join(self.d, f"r{int(r['mid'])}.jsonl"))):
                    rec = int(r['mid'])
                self.robots.append({'mid': int(r['mid']), 'name': r['name'], 'rec': rec})
        self.relay = read_lines(os.path.join(self.d, 'relay.log'))
        self.ana = sections(open(os.path.join(self.d, 'analysis.txt'), errors='replace').read()) \
            if os.path.exists(os.path.join(self.d, 'analysis.txt')) else {}
        # 기준 시각: jsonl 첫 표본, 없으면 START 파일 수정 시각
        self.jsonl = {}
        for r in self.robots:
            p = os.path.join(self.d, f"r{r['rec']}.jsonl")
            ev = []
            if os.path.exists(p):
                for ln in open(p, errors='replace'):
                    try:
                        ev.append(json.loads(ln))
                    except ValueError:
                        pass
            self.jsonl[r['name']] = ev
        allt = [e['t'] for ev in self.jsonl.values() for e in ev if 't' in e]
        st = os.path.join(self.d, 'START')
        self.ref = min(allt) if allt else (os.path.getmtime(st) if os.path.exists(st) else os.path.getmtime(self.d))
        self.t_last_rec = max(allt) if allt else None
        global TO_SCALE                      # [11-05 롱런] 판 길이 (기록기 첫~끝 표본) 에 맞춘 도구 timeout 배율
        span_min = (self.t_last_rec - self.ref) / 60 if self.t_last_rec else 0.0
        try:
            TO_SCALE = float(os.environ['PF_TIMEOUT_SCALE'])
        except (KeyError, ValueError):
            TO_SCALE = float(math.ceil(span_min / 60)) if span_min > 60 else 1.0
        if TO_SCALE != 1.0:
            self.notes.append(f'판 길이 약 {span_min:.0f} 분 — 도구 timeout 을 '
                              + (f'{TO_SCALE:g} 배로' if TO_SCALE > 0 else '제한 없음으로') + ' (11-05 롱런)')
        # 자세
        self.poses = collections.defaultdict(list)       # name → [(t, x, y, yaw)]
        pp = os.path.join(self.d, 'poses.log')
        if os.path.exists(pp):
            last = self.ref
            for ln in open(pp, errors='replace'):
                f = ln.split()
                if len(f) < 5:
                    continue
                try:
                    t = hms_to_epoch(f[0], last)
                    last = t
                    self.poses[f[1]].append((t, float(f[2]), float(f[3]), float(f[4])))
                except ValueError:
                    continue
        # 기록기 번호 ≠ mid 이면 임시 view
        if any(r['rec'] != r['mid'] for r in self.robots):
            v = os.path.join(self.tmp, 'view')
            os.makedirs(v)
            for fn in os.listdir(self.d):
                if re.fullmatch(r'r\d+\.jsonl', fn):
                    continue
                os.symlink(os.path.join(self.d, fn), os.path.join(v, fn))
            for r in self.robots:
                src = os.path.join(self.d, f"r{r['rec']}.jsonl")
                if os.path.exists(src):
                    os.symlink(src, os.path.join(v, f"r{r['mid']}.jsonl"))
            self.view = v
            self.notes.append('기록기 번호와 mid 가 다르다 (' + ', '.join(f"{r['name']}←r{r['rec']}.jsonl" for r in self.robots)
                              + ') — 임시 폴더에서 다시 짝지어 op_check·bt_in_pause·active_still 을 돌렸다. analysis.txt 의 그 절은 쓰지 않는다.')
        self.no_pose = [r['name'] for r in self.robots if r['name'] not in self.poses]
        if self.no_pose:
            self.notes.append(f"poses.log 에 없는 로봇: {self.no_pose} — 그 로봇의 변위·간격·기동 거리는 미측정 "
                              "(pose_logger 가 r1..rN 만 기록한다)")

    def relay_t(self):
        """relay 줄 → [(epoch, text)]"""
        out, last = [], self.ref
        for ln in self.relay:
            m = re.match(r'\[(\d\d:\d\d:\d\d)\] (.*)', ln)
            if m:
                t = hms_to_epoch(m[1], last)
                last = t
                out.append((t, m[2]))
        return out

    # -------------------------------------------------------------- [10-09 Q62] 명령 중 장시간 정지 (끼임·교착)
    STUCK_ACTIVE = ('RECEIVED_GOAL', 'PLANNING', 'DRIVING', 'PAUSED', 'READY',
                    'RECOVERY_RUNNING', 'RECOVERY_SUCCESS', 'RECOVERY_FAILURE')
    STUCK_SOFT_S, STUCK_HARD_S, STUCK_MOVE_M = 180.0, 600.0, 0.05

    def check_stuck(self, rt):
        """[10-09 Q62] 명령을 처리 중인 상태 (RECEIVED_GOAL·PLANNING·DRIVING·PAUSED·READY·RECOVERY_*) 에서 자세가 0.05 m 안에 머문
        최장 시간. 관제 pause (relay op_pause_start~end) 와 dwell (도킹·이적재 흉내) 구간은 뺀다. 예전 active_still 은 PAUSED·RECOVERY
        를 정지로 안 세어, W2-L c_fix 의 상자 옆 끼임 (RECOVERY 반복 26 분) 을 놓쳤다. ≥ 3 분 soft, ≥ 10 분 hard."""
        excl = collections.defaultdict(list)          # name → [(t0, t1)] 관제 pause·dwell
        open_ = {}
        for t, txt in rt:
            m = re.search(r'\[OPS\] (r\d+) (op_pause_start|op_pause_end|step \S+ dwell start|step \S+ dwell end)', txt)
            if not m:
                continue
            name, kind = m[1], m[2]
            key = (name, 'op' if 'op_pause' in kind else 'dw')
            if kind.endswith('start'):
                open_[key] = t
            elif key in open_:
                excl[name].append((open_.pop(key), t))
        t_end = max([q[0] for v in self.poses.values() for q in v] or [self.ref])
        for (name, _), t0 in open_.items():
            excl[name].append((t0, t_end))
        worst = []
        for r in self.robots:
            name = r['name']
            P = self.poses.get(name)
            if not P:
                continue
            st = [(e['t'], e['value']) for e in self.jsonl.get(name, []) if e.get('topic') == 'robot_status' and 't' in e]
            st.sort()

            def status_at(t, _st=st):
                i = bisect.bisect_right([x[0] for x in _st], t) - 1
                return _st[i][1] if i >= 0 else None

            def excluded(t, _ex=excl[name]):
                return any(a <= t <= b for a, b in _ex)

            best = (0.0, None, None, None)
            seg_t0, ax, ay, sts = None, None, None, set()
            for t, x, y, _yaw in P:
                s_now = status_at(t)
                ok = s_now in self.STUCK_ACTIVE and not excluded(t)
                if ok and seg_t0 is not None and math.hypot(x - ax, y - ay) <= self.STUCK_MOVE_M:
                    sts.add(s_now)
                    dur = t - seg_t0
                    if dur > best[0]:
                        best = (dur, seg_t0, (round(ax, 2), round(ay, 2)), sorted(sts))
                    continue
                if ok:
                    seg_t0, ax, ay, sts = t, x, y, {s_now}
                else:
                    seg_t0 = None
            if best[1] is not None:
                worst.append((best[0], name, best[1], best[2], best[3]))
        if not worst:
            self.H('stuck', '명령 중 장시간 정지 (끼임·교착, 관제 pause·dwell 제외)', UNMEAS, '-', '자세·상태 자료 없음')
            return
        worst.sort(reverse=True)
        d, name, t0, xy, sts = worst[0]
        det = '; '.join(f"{n} {w / 60:.1f}분 @{p} {datetime.datetime.fromtimestamp(a):%H:%M:%S} {','.join(s)}"
                        for w, n, a, p, s in worst)
        status = FAIL if d >= self.STUCK_HARD_S else PASS
        self.H('stuck', f'명령 중 장시간 정지 < {self.STUCK_HARD_S / 60:.0f}분 (끼임·교착, 관제 pause·dwell 제외)', status,
               f'{d / 60:.1f}분', det)
        if d >= self.STUCK_SOFT_S:
            self.S('stuck_soft', f'명령 중 정지 ≥ {self.STUCK_SOFT_S / 60:.0f}분 (soft)', det, warn=True)

    # -------------------------------------------------------------- hard
    def check_data(self):
        miss = [n for n in ('relay.log', 'poses.log', 'robots.json') if not os.path.exists(os.path.join(self.d, n))]
        miss += [f"r{r['mid']}.log" for r in self.robots if not os.path.exists(os.path.join(self.d, f"r{r['mid']}.log"))]
        miss += [f"r{r['rec']}.jsonl" for r in self.robots if not self.jsonl.get(r['name'])]
        ran = sum(1 for ln in self.relay if '[OK]' in ln or '[OPS]' in ln)
        st = FAIL if (miss or ran == 0) else PASS
        self.H('run_data', '판 자료 (relay·poses·launch 로그, 주행·시나리오 줄)', st,
               f'[OK]/[OPS] 줄 {ran}', f'없음: {miss}' if miss else '')

    def r_logs(self):
        out = []
        for f in sorted(glob.glob(os.path.join(self.d, 'r*.log'))):
            if re.fullmatch(r'r\d+\.log', os.path.basename(f)):       # rec_r*.log (기록기) 는 뺀다
                out.append(f)
        return out

    def check_traceback(self):
        bad, benign = [], []
        deaths_hard, deaths_soft, deaths_shutdown = [], [], []
        for f in self.r_logs():
            lines = read_lines(f)
            n = len(lines)
            for i, ln in enumerate(lines):
                if 'Traceback (most recent call last)' in ln:
                    m = re.match(r'\[([^\]]+)\]', ln)
                    pre = m[1] if m else ''
                    blk = [x for x in lines[i + 1:i + 120] if not pre or x.startswith(f'[{pre}]')][:80]
                    txt = '\n'.join(blk)
                    tag = f'{os.path.basename(f)}:{i + 1} {pre}'
                    if 'rcl_shutdown already called' in txt or 'ExternalShutdownException' in txt or \
                            ('KeyboardInterrupt' in txt and i >= n - TAIL_LINES):
                        benign.append(tag)
                    else:
                        last = next((x for x in reversed(blk) if x.strip()), '')
                        bad.append(f'{tag} → {last[-120:]}')
                m = re.search(r'\[ERROR\] \[([A-Za-z0-9_]+)-(\d+)\]: process has died \[pid \d+, exit code (-?\d+)', ln)
                if m:
                    node, k, code = m[1], m[2], int(m[3])
                    tag = f'{os.path.basename(f)}:{i + 1} {node} exit {code}'
                    respawn = any(f'[{node}-{k}]: process started' in x for x in lines[i + 1:])
                    if code in (-2, -9, -15, 130, 143) and i >= n - TAIL_LINES:
                        deaths_shutdown.append(tag)
                    elif node == 'path_validator_node' and respawn:
                        deaths_soft.append(tag + ' (respawn 됨)')
                    else:
                        deaths_hard.append(tag + (' (respawn 됨)' if respawn else ' (respawn 없음)'))
        ab = self.ana.get('ab_summary', '')
        ab_dead = None
        m = re.search(r'^\S+\s+1\s.*\s(\d+)\s*$', ab, re.M)
        if m:
            ab_dead = int(m[1])
        watch = '\n'.join(read_lines(os.path.join(self.d, 'watch.log')))
        w_dead = len(re.findall(r'!! 노드 사망', watch))
        self.H('traceback', 'Traceback (r<N>.log, 종료 순간 무해한 것 제외)', FAIL if bad else PASS, len(bad),
               '; '.join(bad[:5]) + (f' | 제외(종료) {len(benign)}' if benign else '')
               + f' | 참고: ab_summary 노드사망 {ab_dead if ab_dead is not None else "-"}, watch 노드 사망 {w_dead}')
        self.H('node_death', '노드 사망 (launch process has died)', FAIL if deaths_hard else PASS, len(deaths_hard),
               '; '.join(deaths_hard[:5]) + (f' | 판 정리 때 종료 {len(deaths_shutdown)} 제외' if deaths_shutdown else ''))
        # [S5 e] winros shim 이 막은 명령 (amr_sim_bridge sim_bin: 8282 sudo reboot, 해석 못 한 8002 등) — 하나라도 있으면 FAIL
        import glob as _glob
        _blk = []
        for _f in sorted(_glob.glob(os.path.join(self.d, 'winros_shim_d*.log'))):
            _blk += [f'{os.path.basename(_f)}: {l.strip()[:120]}' for l in read_lines(_f) if 'BLOCKED' in l]
        self.H('shim_blocked', 'winros shim BLOCKED (sudo·해석 못 한 gnome-terminal)', FAIL if _blk else PASS, len(_blk), '; '.join(_blk[:3]))
        if deaths_soft:
            self.S('pv2_respawn', 'path_validator_node 세그폴트 → respawn (PV-2, 알려진 것)', '; '.join(deaths_soft), warn=True)

    def check_planner(self):
        same, other_same, near = [], collections.Counter(), collections.Counter()
        q40 = 0
        for f in self.r_logs():
            for ln in read_lines(f):
                if '[Q40] same-spot' in ln:
                    q40 += 1
                if 'no valid path found' not in ln:
                    continue
                m = PLAN_FAIL.search(ln)
                if not m:
                    continue
                pl, a, b = m[1], m[2].strip(), m[3].strip()
                if a == b:
                    if pl in ('GridBased', 'StaticGridBased'):
                        same.append(f'{os.path.basename(f)} {pl} ({a})')
                    else:
                        other_same[pl] += 1
                else:
                    try:
                        ax, ay = map(float, a.split(','))
                        bx, by = map(float, b.split(','))
                        if math.hypot(ax - bx, ay - by) <= 0.10:
                            near[pl] += 1
                    except ValueError:
                        pass
        cnt = collections.Counter(s.split()[1] for s in same)
        self.H('same_spot', '같은 자리 planner 실패 (GridBased·StaticGridBased, from == to)', FAIL if same else PASS,
               len(same), (dict(cnt).__repr__() + ' 예: ' + '; '.join(same[:3])) if same else '')
        if other_same or near:
            self.S('same_spot_other', '같은 자리 실패 (다른 plugin) · 0.10 m 안 근접 실패',
                   f'같은 좌표 {dict(other_same)}, 근접 {dict(near)}', warn=bool(other_same))
        if self.first_corner:
            self.H('q40', "[Q40] same-spot 줄 > 0 (amhs planner 가 overlay 없이 올라옴)", PASS if q40 > 0 else FAIL, q40)
        else:
            self.S('q40', '[Q40] same-spot 줄 (수정이 일한 기록)', q40)

    def check_mindist(self):
        names_in = [r['name'] for r in self.robots if r['name'] in self.poses]
        if len(self.robots) < 2:
            self.H('mindist', f'최소 중심거리 ≥ {CENTER_LIMIT} m', NA, '-', '로봇 1 대')
            return
        if len(names_in) < 2:
            self.H('mindist', f'최소 중심거리 ≥ {CENTER_LIMIT} m', UNMEAS, '-',
                   f'poses.log 에 로봇 {names_in} 만 있다 — 두 대 사이 거리를 잴 수 없다')
            return
        src, txt = 'analysis.txt', self.ana.get('mindist', '')
        m = re.search(r'최소중심거리 ([\d.]+) m\s+0\.73m 미만 진입 (\d+)회', txt)
        if not m:
            src = 'mindist.py'
            _, txt = run_tool([os.path.join(H, 'mindist.py'), self.d], 300)
            m = re.search(r'최소중심거리 ([\d.]+) m\s+0\.73m 미만 진입 (\d+)회', txt)
        if not m:
            self.H('mindist', f'최소 중심거리 ≥ {CENTER_LIMIT} m', UNMEAS, '-', f'mindist 출력 해석 실패: {txt[-200:]}')
            return
        v, ev = float(m[1]), int(m[2])
        part = f' (자세 없는 로봇 {self.no_pose} 제외)' if self.no_pose else ''
        self.H('mindist', f'최소 중심거리 ≥ {CENTER_LIMIT} m', FAIL if v < CENTER_LIMIT else PASS, v, f'{src}{part}')
        self.S('mindist_073', '0.73 m 미만 진입 수 (mindist)', ev, warn=ev > 0)

    def check_op(self):
        out = os.path.join(self.tmp, 'op_check.json')
        rc, txt = run_tool([os.path.join(H, 'op_check.py'), self.view, '--json', out], 900)
        if not os.path.exists(out):
            for k, lab in (('op_pause_maneuver', '관제 pause 중 fleet 기동'), ('op_pause_intervene', '관제 pause 중 fleet 개입'),
                           ('idle_maneuver', '명령 없는 상태 (종료·dwell·도킹) fleet 기동'),
                           ('pause_old_clock', '관제 pause 해제 직후 옛 시계 자기 구출'), ('revoke_lag', f'기동 회수 ≤ {REVOKE_TOL} s')):
                self.H(k, lab, UNMEAS, '-', f'op_check 실패 rc={rc}: {txt.strip()[-200:]}')
            return
        rep = json.load(open(out))
        self.op_json = rep
        n_pause = n_term = 0
        man_p, man_i, interv, old, rv_bad, rv_n = [], [], [], [], [], 0
        other = []
        for name, v in rep.items():
            R = v['결과']
            zp = R.get('관제pause 구간', {})
            n_pause += zp.get('개수', 0)
            if zp.get('기동 시작', 0):
                man_p.append(f"{name} {zp['기동 시작']}")
            for z in ('종료상태 구간', 'dwell 구간', '도킹 구간'):
                zz = R.get(z, {})
                if z == '종료상태 구간':
                    n_term += zz.get('개수', 0)
                if zz.get('기동 시작', 0):
                    man_i.append(f"{name} {z.split()[0]} {zz['기동 시작']}")
            it = R.get('관제pause 중 fleet 개입', 0)
            if it:
                interv.append(f'{name} {it}')
            if R.get('pause 해제 직후 옛 시계 자기 구출', 0):
                old.append(f"{name} {R['pause 해제 직후 옛 시계 자기 구출']}")
            rv = R.get('기동 회수', 0) or []
            for r in rv:
                rv_n += 1
                if r.get('lag') is None or r['lag'] > REVOKE_TOL:
                    rv_bad.append(f"{name} {r}")
            for f in v['실패']:
                if f.startswith('관제pause: fleet 기동') or f.startswith('관제pause 중 fleet 개입') or \
                        re.match(r'(종료상태|dwell|도킹): fleet 기동', f) or f.startswith('pause 시간을 무진전') or \
                        f.startswith('시나리오 기대와 다름'):
                    continue
                if f.startswith('기동 회수'):
                    m = re.search(r"'lag': ([\d.]+|None)", f)
                    if m and m[1] != 'None' and float(m[1]) <= REVOKE_TOL:
                        other.append(f'{name}: 회수 뒤 이동 {f[:150]}')
                    continue
                other.append(f'{name}: {f[:160]}')
        nop = f' (자세 없는 로봇 {self.no_pose} 은 변위 미측정)' if self.no_pose else ''
        if n_pause == 0:
            self.H('op_pause_maneuver', '관제 pause 중 fleet 기동', UNMEAS, '-', '관제 pause (/nav_pause_flag) 구간 없음')
            self.H('op_pause_intervene', '관제 pause 중 fleet 개입', UNMEAS, '-', '관제 pause 구간 없음')
            self.H('pause_old_clock', '관제 pause 해제 직후 옛 시계 자기 구출', UNMEAS, '-', '관제 pause 구간 없음')
        else:
            self.H('op_pause_maneuver', '관제 pause 중 fleet 기동', FAIL if man_p else PASS, len(man_p),
                   f'pause 구간 {n_pause}' + ('; ' + '; '.join(man_p) if man_p else ''))
            self.H('op_pause_intervene', '관제 pause 중 fleet 개입', FAIL if interv else PASS, len(interv), '; '.join(interv))
            self.H('pause_old_clock', '관제 pause 해제 직후 옛 시계 자기 구출', FAIL if old else PASS, len(old), '; '.join(old) + nop)
        if n_term == 0 and not man_i:
            self.H('idle_maneuver', '명령 없는 상태 (종료·dwell·도킹) fleet 기동', UNMEAS, '-', '종료 상태 구간 없음')
        else:
            self.H('idle_maneuver', '명령 없는 상태 (종료·dwell·도킹) fleet 기동', FAIL if man_i else PASS, len(man_i),
                   f'종료 구간 {n_term}' + ('; ' + '; '.join(man_i) if man_i else ''))
        if rv_n == 0:
            self.H('revoke_lag', f'기동 회수 ≤ {REVOKE_TOL} s', UNMEAS, '-', '회수할 일이 없었다 (기동 중 관제 pause·CANCELED·도킹 없음)')
        else:
            self.H('revoke_lag', f'기동 회수 ≤ {REVOKE_TOL} s', FAIL if rv_bad else PASS, f'{len(rv_bad)}/{rv_n}',
                   '; '.join(x[:200] for x in rv_bad[:3]))
        if other:
            self.S('op_check_other', 'op_check 기타 실패 (변위·회수 뒤 이동·새 명령 옛 시계·yaw)', other[:8], warn=True)
        verdict = re.search(r'== 판정: (.*)', txt)
        self.S('op_check', 'op_check 판정 (원문)', verdict[1] if verdict else txt.strip()[-120:])

    def check_bt(self):
        txt = None
        if self.view == self.d:
            txt = self.ana.get('bt_in_pause')
        src = 'analysis.txt'
        if not txt or '관제우선무시' not in txt:
            src = 'bt_in_pause.py'
            _, txt = run_tool([os.path.join(H, 'bt_in_pause.py'), self.view], 600)
        rows = [ln for ln in txt.splitlines() if ln.startswith('|')]
        head = next((ln for ln in rows if '관제우선무시' in ln), None)
        data = [ln for ln in rows if ln is not head and not ln.startswith('| ---') and not ln.startswith('| 판')]
        if not head or not data:
            self.H('bt_override', 'BT 관제우선무시 (bt_in_pause)', UNMEAS, '-', f'{src} 출력 해석 실패')
            return
        cols = [c.strip() for c in head.strip('|').split('|')]
        k = cols.index('관제우선무시')
        tot = 0
        npause = 0
        for ln in data:
            c = [x.strip() for x in ln.strip('|').split('|')]
            try:
                tot += int(c[k])
                npause += int(c[1])
            except (ValueError, IndexError):
                pass
        if npause == 0:
            self.H('bt_override', 'BT 관제우선무시 (bt_in_pause)', UNMEAS, '-', f'{src}: pause 구간 0')
        else:
            self.H('bt_override', 'BT 관제우선무시 (bt_in_pause)', FAIL if tot else PASS, tot, f'{src}, pause 구간 {npause}')

    def check_maneuver(self):
        announced_bad, announced = [], []
        measured, unmeas, net_info = [], 0, []
        nman = 0
        for r in self.robots:
            name = r['name']
            ev = [e for e in self.jsonl.get(name, []) if e.get('topic') in ('decision_state', 'behavior')]
            ev.sort(key=lambda e: e['t'])
            # (가) 공지 거리
            for e in ev:
                if e['topic'] != 'decision_state':
                    continue
                v = str(e['value'])
                if any(x in v for x in MAN_EXCL):
                    continue
                for m in list(MAN_DIST.finditer(v)) + list(HOLD_DIST.finditer(v)):
                    s = m[1]
                    dec = len(s.split('.')[1]) if '.' in s else 0
                    lo = float(s) - 0.5 * 10 ** (-dec)
                    announced.append(float(s))
                    if lo > MAN_LIMIT + 1e-9:
                        announced_bad.append(f"{name} {datetime.datetime.fromtimestamp(e['t']).strftime('%T')} {v[:70]}")
            # (나) 참값 후진 거리
            P = self.poses.get(name)
            jx = []
            for ln in read_lines(os.path.join(self.d, f"r{r['mid']}.log")):
                if '[V2 junction-escape] 빠져나오기' in ln:
                    m = LOGTS.search(ln)
                    if m:
                        jx.append(datetime.datetime.strptime(m[1], '%Y-%m-%d %H:%M:%S.%f').timestamp())
            starts = [(e['t'], str(e['value'])) for e in ev if e['topic'] == 'decision_state'
                      and any(p in str(e['value']) for p in MAN_START) and not any(x in str(e['value']) for x in MAN_EXCL)]
            grp = []
            for t, v in starts:
                if grp and t - grp[-1][0] < 1.0:
                    grp[-1][1].append(v)
                else:
                    grp.append((t, [v]))
            nman += len(grp)
            if not P:
                unmeas += len(grp)
                continue
            ts = [q[0] for q in P]
            for k, (t0, vs) in enumerate(grp):
                lim = min(grp[k + 1][0] if k + 1 < len(grp) else float('inf'), t0 + 60.0)
                ends = []
                for e in ev:
                    if e['t'] <= t0 + 0.05 or e['t'] >= lim:
                        continue
                    v = e['value']
                    if (e['topic'] == 'decision_state' and any(s in str(v) for s in END_MARKS)) or \
                            (e['topic'] == 'behavior' and isinstance(v, dict) and v.get('status') in (3, 4, 5, 6)):
                        ends.append(e['t'])
                        break
                if any('junction-escape' in v for v in vs):
                    ends += [t for t in jx if t0 + 0.05 < t < lim][:1]
                if not ends:
                    unmeas += 1
                    continue
                t1 = min(ends) + 0.5
                i0 = bisect.bisect_right(ts, t0) - 1
                i1 = bisect.bisect_right(ts, t1)
                if i0 < 0 or i1 - i0 < 2:
                    unmeas += 1
                    continue
                seg = P[i0:i1]
                # 앞쪽 탈출 공지 ('[V2 unwedge] escape 앞 …') 는 앞쪽 이동을, 나머지는 뒤쪽 이동을 기동 거리로 센다
                fwd = any(re.search(r'escape 앞', v) for v in vs)
                sign = 1.0 if fwd else -1.0
                rev, net = 0.0, 0.0
                x0, y0 = seg[0][1], seg[0][2]
                for a, b in zip(seg, seg[1:]):
                    dx, dy = b[1] - a[1], b[2] - a[2]
                    yaw = math.radians(a[3])
                    if sign * (dx * math.cos(yaw) + dy * math.sin(yaw)) > 0.005:
                        rev += math.hypot(dx, dy)
                    net = max(net, math.hypot(b[1] - x0, b[2] - y0))
                tag = (f"{name} {datetime.datetime.fromtimestamp(t0).strftime('%T')} {'전진' if fwd else '후진'} {rev:.2f} m "
                       f"(순 이동 {net:.2f}) {vs[0][:60]}")
                measured.append((rev, tag))
                net_info.append(net)
        measured.sort(reverse=True)
        bad_m = [t for v, t in measured if v > MAN_LIMIT]
        mx = measured[0][0] if measured else 0.0
        st = FAIL if (announced_bad or bad_m) else PASS
        self.H('maneuver_dist', f'fleet 기동 1 회 ≤ {MAN_LIMIT} m (공지·참값 후진)', st,
               f'공지 최대 {max(announced) if announced else 0:.2f}, 참값 후진 최대 {mx:.2f} (기동 {nman}, 잰 것 {len(measured)})',
               '; '.join((announced_bad + bad_m)[:5]))
        if unmeas:
            self.S('maneuver_unmeasured', '참값 기동 거리 미측정 (끝 표지 없음·자세 없음)', f'{unmeas}/{nman}', warn=False)
        if measured:
            self.S('maneuver_top', '참값 후진 상위 3', [t for _, t in measured[:3]])
            self.S('maneuver_net_max', '기동 창 안 순 이동 최대 (참고 — 앞쪽 주행 포함)', round(max(net_info), 2))

    def check_scenario(self, rt):
        unexp = [t for _, t in rt if 'UNEXPECTED(' in t]
        inv = [t for _, t in rt if 'scenario_invalid' in t]
        flags = glob.glob(os.path.join(self.d, 'scenario_invalid_*'))
        n = len(unexp) + len(inv) + len(flags)
        self.H('scenario', '시나리오 expect 불일치 (UNEXPECTED)·scenario_invalid', FAIL if n else PASS,
               f'UNEXPECTED {len(unexp)}, invalid {len(inv)}, 표지 {len(flags)}', '; '.join((unexp + inv)[:3])[:300])
        # soft: 시나리오 미완료
        has = {m[1] for _, t in rt for m in [re.search(r'^\s*(r\d+) 시나리오: 단계', t)] if m}
        done = {m[1] for _, t in rt for m in [re.search(r'\[OPS\] (r\d+) scenario_done', t)] if m}
        notdone = sorted(has - done)
        if notdone:
            last = {}
            for _, t in rt:
                m = re.search(r'\[OPS\] (r\d+) (step .*)', t)
                if m and m[1] in notdone:
                    last[m[1]] = m[2][:110]
            self.S('scenario_unfinished', '시나리오 미완료 로봇 (판 시간이 짧거나 멈춤 — 마지막 단계)', last, warn=True)

    def check_op_resume(self, rt):
        hold_max = 0
        starts = {}
        unpaired = []
        n_op = 0
        t_last = rt[-1][0] if rt else None
        for t, txt in rt:
            m = re.search(r'\[OPS\] (r\d+) op resume 보류 (\d+)s', txt)
            if m:
                hold_max = max(hold_max, int(m[2]))
            m = re.search(r'\[OPS\] (r\d+) op_pause_start why=(\S+) dur=(\d+)', txt)
            if m:
                n_op += 1
                starts.setdefault(m[1], []).append((t, int(m[3]), m[2]))
            m = re.search(r'\[OPS\] (r\d+) op_pause_end', txt)
            if m and starts.get(m[1]):
                starts[m[1]].pop(0)
        for rn, lst in starts.items():
            for t, dur, why in lst:
                if t_last is not None and t + dur + 60 < t_last:
                    unpaired.append(f"{rn} {datetime.datetime.fromtimestamp(t).strftime('%T')} why={why} dur={dur}")
        if n_op == 0 and hold_max == 0:
            self.H('op_resume', '관제 resume 송신 (Q45-2 교착 없음)', NA, '-', '관제 pause 를 걸지 않은 판')
            return
        bad = hold_max >= 60 or unpaired
        self.H('op_resume', '관제 resume 송신 (Q45-2 교착 없음)', FAIL if bad else PASS,
               f'관제 pause {n_op}, resume 보류 최대 {hold_max}s, 해제 안 됨 {len(unpaired)}', '; '.join(unpaired[:3]))

    # -------------------------------------------------------------- soft
    def soft_misc(self, rt):
        watch = read_lines(os.path.join(self.d, 'watch.log')) + read_lines(os.path.join(self.d, 'watch.out'))
        alarms = [ln for ln in watch if '!! 충돌 의심' in ln]
        self.S('collision_alarm', "watch '!! 충돌 의심' (중심 < 0.73 m)", len(alarms), warn=bool(alarms))
        # 처리량
        mx = collections.defaultdict(int)
        for _, t in rt:
            m = re.match(r'\[(r\d+)\] \[OK\] loop (\d+)', t)
            if m:
                mx[m[1]] = max(mx[m[1]], int(m[2]))
        self.S('throughput', "처리량 = 로봇별 '[OK] loop N' 최대 합", f'{sum(mx.values())} {dict(sorted(mx.items()))}')
        fails = collections.Counter(m[1] for _, t in rt for m in [re.search(r'\[FAIL:([^\]]+)\]', t)] if m)
        self.S('relay_fail', 'relay [FAIL:…] (op_stop 은 흉내 낸 관제 STOP)', dict(fails))
        ms = sum(1 for _, t in rt if 'maneuver_seen -> op_pause' in t)
        mskip = sum(1 for _, t in rt if 'maneuver_seen skip' in t)
        ign = sum(1 for _, t in rt if 'op_pause 무시 why=maneuver' in t)
        ign_all = sum(1 for _, t in rt if 'op_pause 무시' in t)
        self.S('maneuver_pause', "'maneuver_seen -> op_pause' / skip / 'op_pause 무시 why=maneuver' (전체 무시)",
               f'{ms} / {mskip} / {ign} ({ign_all})', warn=ign > 0)
        n17 = sum(1 for _, t in rt if '17 중' in t)
        self.S('flow17', "'17 중' 수 (흐름제어 대기 중 관제 pause)", n17 if n17 else '0 (미시험)')
        for k in ('허가 없이 진입 (현장', '대기 중 새 move'):
            n = sum(1 for _, t in rt if k in t)
            if n:
                self.S('relay_' + k.split()[0], f"relay '{k}'", n, warn=True)

    def soft_still(self):
        txt = self.ana.get('tangle_rate') or run_tool([os.path.join(H, 'tangle_rate.py'), '--label', 'x', self.d], 300)[1]
        m = re.search(r'- \S+\s+(정상|엉킴)\s+최장정지\s*(\d+)분\s+정지\s*(\d+)/(\d+)분', txt)
        few = len(self.robots) < 3
        self.S('tangle', '엉킴 (전원 정지 5 분+)' + (' — 1~2 대 시나리오 판은 dwell·sleep·pause 도 정지로 센다 (참고)' if few else ''),
               f'{m[1]} 최장 전원 정지 {m[2]}분 ({m[3]}/{m[4]}분)' if m else txt.strip()[-120:],
               warn=bool(m and m[1] == '엉킴' and not few))
        txt = self.ana.get('longest_still') or run_tool([os.path.join(H, 'longest_still.py'), self.d], 300)[1]
        self.S('longest_still', '로봇별 최장 무이동 (첫 2 분 제외)', ' '.join(txt.strip().splitlines()[-1].split()[1:]) if txt.strip() else '-')
        rc, txt = run_tool([os.path.join(H, 'active_still.py'), self.view], 300)
        rows = [ln for ln in txt.splitlines() if re.match(r'\| r\d+ \|', ln)]
        if rows:
            vals = []
            for ln in rows:
                c = [x.strip() for x in ln.strip('|').split('|')]
                vals.append(f'{c[0]} {c[1]}' + (f' @{c[3]} {c[4]}' if c[2] != '-' else ''))
            self.S('active_still', '활성·pause 아님 최장 정지 (부분 교착)', '; '.join(vals))
        else:
            self.S('active_still', '활성·pause 아님 최장 정지', f'측정 실패 rc={rc} {txt.strip()[-120:]}')

    def soft_overlap(self):
        if not self.overlap:
            return
        if sum(1 for r in self.robots if r['name'] in self.poses) < 2:
            self.S('body_overlap', '차체 다각형 겹침 (body_overlap.py)', '해당 없음 — poses.log 에 로봇 2 대 미만')
            return
        tool = os.path.join(X, 'body_overlap.py')
        if not os.path.exists(tool):
            self.S('body_overlap', '차체 다각형 겹침 (body_overlap.py)', '도구 없음 — 미측정', warn=True)
            return
        out = os.path.join(self.tmp, 'body_overlap.json')
        rc, txt = run_tool([tool, self.d, '--json', out], 900)
        m = re.search(r'^body_overlap: .*$', txt, re.M)
        if not m:
            self.S('body_overlap', '차체 다각형 겹침 (body_overlap.py)', f'요약 줄 없음 rc={rc}: {txt.strip()[-150:]}', warn=True)
            return
        line = m[0]
        # [10-08 통합 점검] body_overlap 은 실패해도 exit 0 + 'body_overlap: ERROR …' 를 찍는다 — 측정 실패를 경고로 올린다
        if 'ERROR' in line or 'min_gap=nan' in line:
            self.S('body_overlap', '차체 다각형 겹침 (body_overlap.py)', '측정 실패 — ' + line[:200], warn=True)
            return
        ov = re.search(r'overlaps=(\d+)', line)
        nr = re.search(r'near\(<[\d.]+\)=(\d+)', line)
        warn = bool((ov and int(ov[1]) > 0) or (nr and int(nr[1]) > 0))
        self.S('body_overlap', '차체 다각형 겹침 (body_overlap.py)', line + (f' (자세 없는 로봇 {self.no_pose} 제외)' if self.no_pose else ''),
               warn=warn)

    def soft_cpu(self):
        if not os.path.exists(RES_LOG):
            self.S('cpu', 'CPU (res_monitor.log)', '로그 없음 — 미측정', warn=True)
            return
        allp = [q[0] for v in self.poses.values() for q in v]
        t0 = min(allp) if allp else self.ref
        t1 = max(allp) if allp else (self.t_last_rec or self.ref)
        day, last, rows = None, None, []
        for ln in open(RES_LOG, errors='replace'):
            m = re.match(r'(\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d) res_monitor', ln)
            if m:
                day = datetime.datetime.strptime(m[1] + ' ' + m[2], '%Y-%m-%d %H:%M:%S').timestamp()
                last = day
                continue
            m = re.match(r'(\d\d:\d\d:\d\d) cpu1m\s+([\d.]+)%', ln)
            if not m or last is None:
                continue
            t = hms_to_epoch(m[1], last)
            if t < last - 60:           # 시각이 뒤로 가면 자정을 넘긴 것
                t += 86400
            last = t
            if t0 <= t <= t1 + 30:
                rows.append((float(m[2]), 'FREQ_LOW' in ln, 'OVER' in ln, 'HOT' in ln))
        if not rows:
            self.S('cpu', 'CPU (res_monitor.log 판 구간)', f"표본 없음 — 미측정 ({datetime.datetime.fromtimestamp(t0):%m-%d %T}~"
                   f"{datetime.datetime.fromtimestamp(t1):%T} 에 감시가 돌지 않았다)", warn=True)
            return
        mx = max(r[0] for r in rows)
        over = sum(1 for r in rows if r[0] >= 60.0)
        fl = sum(1 for r in rows if r[1])
        hot = sum(1 for r in rows if r[3])
        self.S('cpu', 'CPU 1 분 평균 최대 / ≥60 % 표본 / FREQ_LOW / HOT (res_monitor)',
               f'{mx:.1f}% / {over} / {fl} / {hot} (표본 {len(rows)})', warn=bool(mx >= 60 or fl or hot))

    # -------------------------------------------------------------- 실행
    def run(self):
        self.load()
        rt = self.relay_t()
        self.check_data()
        self.check_traceback()
        self.check_planner()
        self.check_mindist()
        self.check_op()
        self.check_bt()
        self.check_maneuver()
        self.check_scenario(rt)
        self.check_op_resume(rt)
        self.check_stuck(rt)
        self.soft_misc(rt)
        self.soft_still()
        self.soft_overlap()
        self.soft_cpu()
        nfail = sum(1 for h in self.hard if h['status'] == FAIL)
        nun = sum(1 for h in self.hard if h['status'] == UNMEAS)
        nwarn = sum(1 for s in self.soft if s['warn'])
        # [10-08] 시나리오가 의도해 건 관제 pause 가 relay (Q32-3 현장 흉내: 이미 15 면 무시) 에서 무시되면 그 판은 의도한 상황을
        #   못 만든 것 — '무효 (재실행)' 로 표시한다 (op_pf_02 01:03:45: on_fleet_pause 가 15 에 걸려 Q51 미확인인데 통과로 보였다).
        #   기동 중 관제 pause (why=maneuver) 무시는 무작위 표본이라 soft 로 둔다 (soft_misc).
        try:
            rl = open(os.path.join(self.d, 'relay.log'), encoding='utf-8', errors='replace').read()
        except OSError:
            rl = ''
        ign = [m for m in re.findall(r'op_pause 무시 why=(\S+)', rl) if m != 'maneuver']
        self.invalid = bool(ign)
        self.verdict = ((f'무효 (의도한 관제 pause 무시 {len(ign)}: {sorted(set(ign))}) · ' if ign else '') +
                        (f'실패 {nfail}건' if nfail else '통과') + (f' (미측정 {nun}건)' if nun else '') +
                        (f' · soft 경고 {nwarn}' if nwarn else ''))
        res = {'run': self.d, 'plan': self.plan, 'first_corner': self.first_corner,
               'time': datetime.datetime.now().strftime('%F %T'), 'verdict': self.verdict,
               'hard_fail': nfail, 'unmeasured': nun, 'soft_warn': nwarn, 'invalid': self.invalid,
               'notes': self.notes, 'hard': self.hard, 'soft': self.soft}
        with open(os.path.join(self.d, 'pf_gate.json'), 'w') as f:
            json.dump(res, f, ensure_ascii=False, indent=1, default=str)
        return nfail

    def report(self):
        print(f'== pf_gate {self.plan}  {self.d}')
        for n in self.notes:
            print(f'  ※ {n}')
        print('-- hard')
        mark = {PASS: 'O', FAIL: 'X', UNMEAS: '?', NA: '-'}
        for h in self.hard:
            print(f"  [{mark[h['status']]}] {h['label']}: {h['status']} — {h['value']}" + (f"  ({h['detail']})" if h['detail'] else ''))
        print('-- soft')
        for s in self.soft:
            print(f"  {'!' if s['warn'] else ' '} {s['label']}: {s['value']}")
        print(f'== 판정: {self.verdict}')


def main():
    ap = argparse.ArgumentParser(description='PREFIELD §3 판 관문')
    ap.add_argument('run_dir')
    ap.add_argument('plan')
    ap.add_argument('--first-corner', action='store_true', help="1 번 판: '[Q40] same-spot' > 0 을 hard 로 본다")
    ap.add_argument('--no-overlap', action='store_true', help='body_overlap.py 를 돌리지 않는다')
    ap.add_argument('--quiet', action='store_true', help='판정 한 줄만')
    a = ap.parse_args()
    if not os.path.isdir(a.run_dir):
        print(f'판 폴더 없음: {a.run_dir}')
        return 2
    sys.path.insert(0, H)
    try:                                # [11-05 이식] 판을 돌린 TZ 로 맞춘다 (RUN_INFO run_utc_offset)
        import run_tz
        run_tz.apply(a.run_dir)
    except ImportError:
        print('[run_tz] run_tz.py 없음 — TZ 를 맞추지 않는다 (판을 돌린 곳과 같은 TZ 에서 돌릴 것)', file=sys.stderr)
    g = Gate(a.run_dir, a.plan, a.first_corner, overlap=not a.no_overlap)
    try:
        nfail = g.run()
    finally:
        shutil.rmtree(g.tmp, ignore_errors=True)
    if a.quiet:
        print(f'pf_gate {a.plan}: {g.verdict}')
    else:
        g.report()
    return 1 if nfail else 0


if __name__ == '__main__':
    sys.exit(main())
