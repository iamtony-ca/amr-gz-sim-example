#!/usr/bin/env python3
"""정책 A/B 비교: 두 실행 폴더(v1 대조군, v2 실험군)의 핵심 지표를 나란히 찍는다.
  python3 ab_compare.py <v1 폴더> <v2 폴더> [--minutes 15]
since 는 각 폴더 launch.log 의 "릴레이 관제 기동" 시각. --minutes 를 주면 그 시간 창만 본다.
지표: 완주/실패(릴레이), 완주 소요 중앙값, HIT, 조정 시퀀스 수·정지 s·감속 s (pause_stats),
      agent replan, 관제 보고(ABORT/STOP), 최소 접근 거리·접촉(<0.7 m)·전원 정지 (poses.log/watch.log).
"""
import argparse, collections, datetime, glob, json, math, os, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))


def relay_start(d):
    for line in open(os.path.join(d, 'launch.log'), errors='replace'):
        m = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', line)
        if m:
            return m.group(1)
    return '00:00:00'


def sod(hms):
    h, m, s = hms.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)


# ------------------------------------------------------------------ [11-05 롱런] 자정 넘김 공통 처리
# 로그 시각은 날짜 없는 HH:MM:SS 라, 하루 안의 초 (sod) 로 바꿔 비교하면 자정을 넘긴 판 (10 h 롱런) 에서
# 자정 뒤 기록이 '판 시작보다 이른 것' 으로 빠졌다 (relay_results 의 t < t0 등). 도구마다 따로 고치지 않고 이 함수를 쓴다.
# 규칙은 tangle_rate·longest_still·retreat_attempts 와 같다: 기준보다 1 h 넘게 이르면 다음 날.
DAY = 86400.0
WRAP_SLACK = 3600.0


def unwrap(t, t0, slack=WRAP_SLACK):
    """t (하루 안의 초 또는 epoch) 를 기준 t0 에 맞춰 [t0 - slack, t0 - slack + 24 h) 로 편다.
    자정 뒤 시각은 +86400, 자정 직전 기준보다 하루 가까이 늦게 찍힌 것 (자정 전 기동 단계 줄) 은 -86400.
    판이 '기준 1 h 전 ~ 기준 23 h 뒤' 안에 있으면 맞다 (10 h 롱런 OK). 자정을 안 넘는 판은 값이 그대로다.
    t0 가 None 이면 그대로 돌려준다 (기준을 모르면 예전 동작)."""
    if t0 is None:
        return t
    lo = t0 - slack
    return lo + (t - lo) % DAY


def sod_at(hms, t0):
    """'HH:MM:SS[.f]' → 기준 t0 (하루 안의 초) 에 맞춰 편 초."""
    return unwrap(sod(hms), t0)


def epoch_sod(ep, t0=None):
    """epoch (r*.jsonl 의 t) → 하루 안의 초 (이 셸의 지역 시각 — 로그를 쓴 곳과 같은 TZ 에서 돌릴 것), t0 를 주면 편 값."""
    d = datetime.datetime.fromtimestamp(ep)
    return unwrap(d.hour * 3600 + d.minute * 60 + d.second + d.microsecond * 1e-6, t0)


BODY_W_DEFAULT = 0.63   # 옛 sim 접촉 몸체 폭 (m). [O45 12-07] 판 RUN_INFO 에 body_half= 줄이 있으면 그 값의 두 배


def body_w(d):
    """[O45 12-07] 판의 접촉 몸체 폭 (m): RUN_INFO 'body_half=<m>' (SIM_BODY_HALF 켬 판) 의 두 배, 없으면 0.63 (예전 그대로)."""
    try:
        for line in open(os.path.join(d, 'RUN_INFO'), errors='replace'):
            m = re.match(r'body_half=([0-9.]+)\s*$', line.strip())
            if m:
                return 2 * float(m.group(1))
    except OSError:
        pass
    return BODY_W_DEFAULT


def run_t0(d):
    """판의 기준 시각 (하루 안의 초): launch.log '릴레이 관제 기동' → START → poses.log 첫 줄. 없으면 None."""
    try:
        for line in open(os.path.join(d, 'launch.log'), errors='replace'):
            m = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', line)
            if m:
                return sod(m.group(1))
    except OSError:
        pass
    for fn in ('START', 'poses.log'):
        try:
            with open(os.path.join(d, fn), errors='replace') as f:
                m = re.match(r'\s*(\d\d:\d\d:\d\d(?:\.\d+)?)', f.readline())
            if m:
                return sod(m.group(1))
        except OSError:
            pass
    return None


def _ref(t0):
    """relay_start 가 못 찾으면 '00:00:00' (t0 = 0) 을 준다 — 그때는 기준을 모르는 것으로 보고 펴지 않는다 (예전 동작)."""
    return t0 if t0 else None


def run_t1(d, ref):
    """판 끝 (poses.log, 없으면 relay.log 마지막 시각줄) 을 ref 에 맞춰 편 초. 못 찾으면 None. 파일 끝 64 KB 만 읽는다."""
    for fn, pat in (('poses.log', r'\s*(\d\d:\d\d:\d\d(?:\.\d+)?)'), ('relay.log', r'\[(\d\d:\d\d:\d\d)\]')):
        try:
            with open(os.path.join(d, fn), 'rb') as f:
                f.seek(0, 2); n = f.tell(); f.seek(max(0, n - 65536))
                tail = f.read().decode(errors='replace')
        except OSError:
            continue
        for line in reversed(tail.splitlines()):
            m = re.match(pat, line)
            if m:
                return unwrap(sod(m.group(1)), ref)
    return None


def poses_ref_epoch(d, ev_t):
    """[11-05 fix] 사건 epoch 를 쓰는 도구 (d4/d14/op_edge_report) 의 poses.log 펴기 기준 = poses.log 첫 시각줄의 epoch.
    날짜는 첫 사건 ev_t 의 날짜를 쓰고, 그 시각이 사건보다 1 h 넘게 늦으면 전날로 본다 (자정 전 시작 판).
    예전 구현은 첫 사건 epoch 를 기준으로 써서, 첫 사건보다 1 h 넘게 이른 표본이 +24 h 로 넘어가 순서가 깨졌다.
    ev_t 가 None 이거나 poses.log 를 못 읽으면 ev_t 를 그대로 돌려준다."""
    if ev_t is None:
        return None
    try:
        with open(os.path.join(d, 'poses.log'), errors='replace') as f:
            for line in f:
                m = re.match(r'\s*(\d\d:\d\d:\d\d(?:\.\d+)?)\s', line)
                if m:
                    day = datetime.date.fromtimestamp(ev_t)
                    p0 = datetime.datetime.combine(day, datetime.time.fromisoformat(m.group(1))).timestamp()
                    if p0 > ev_t + WRAP_SLACK:
                        p0 -= DAY
                    return p0
    except (OSError, ValueError):
        pass
    return ev_t


def since_window(d, since):
    """[11-05 fix] --since 'HH:MM:SS' → (ref, t_since). 기록 시각은 unwrap(t, ref) 로 펴서 t_since 와 비교한다.
    기준 ref 는 --since 가 아니라 판 기준 (run_t0). 예전 구현은 --since 자체를 기준으로 펴서, --since 보다
    1 h 넘게 이른 기록이 '다음 날' 로 넘어가 다시 세어졌다 (10 h 판을 --since 판시작+5h 로 보면 전부 셈).
    since 가 판 앞뒤 어느 쪽인지 애매하면 (예: 10:00 판에 --since 08:00) 판 구간 [ref, 끝] 에 가까운 쪽을 고른다.
    since 기본값 00:00:00 (또는 빈 값) 은 '거르지 않음' → t_since None. 판 기준을 못 찾으면 since 자체를 기준으로 쓴다."""
    ref = run_t0(d)
    if since in (None, '', '00:00:00'):
        return ref, None
    s = sod(since)
    if ref is None:
        return s, s
    t = unwrap(s, ref)
    t1 = run_t1(d, ref)
    if t1 is not None and t > t1 and (t - t1) > (ref - (t - DAY)):
        t -= DAY          # 판 시작 전 시각 → 사실상 '전부 셈' (예전 문자열 비교와 같다)
    return ref, t


def relay_results(d, t0, t1):
    ok = collections.Counter(); fail = collections.Counter(); dur = []
    last_ok = {}
    ref = _ref(t0)
    for line in open(os.path.join(d, 'relay.log'), errors='replace'):
        m = re.match(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[(\w+)\]', line)
        if not m:
            continue
        t, r, res = unwrap(sod(m.group(1)), ref), m.group(2), m.group(3)   # [11-05] 자정 넘김
        if t < t0 or t > t1:
            continue
        if res == 'OK':
            ok[r] += 1
            if r in last_ok: dur.append(t - last_ok[r])
            last_ok[r] = t
        else:
            fail[r + ':' + res] += 1
    return ok, fail, dur


def pause_stats(d, since):
    out = subprocess.run([sys.executable, os.path.join(HERE, 'pause_stats.py'), d, '--since', since],
                         capture_output=True, text=True).stdout
    tot = {}
    for m in re.finditer(r'-- (r\d+): 시퀀스 (\d+)회 \(정지 포함 (\d+)회\), 합계 (\d+) s = 정지 (\d+) s \+ 감속 (\d+) s', out):
        tot[m.group(1)] = tuple(int(x) for x in m.groups()[1:])
    return tot, out


def multi_report(d, since):
    out = subprocess.run([sys.executable, os.path.join(HERE, 'multi_report.py'), d, '--since', since],
                         capture_output=True, text=True).stdout
    rows = {}
    for line in out.splitlines():
        m = re.match(r'\s{2}(\S.*?)\s{2,}(\d+)\s+(\d+)\s+(\d+)(?:\s+(\d+))?\s*$', line)
        if m:
            rows[m.group(1).strip()] = [int(x) for x in m.groups()[1:] if x is not None]
    return rows


def poses(d, t0, t1):
    by = collections.defaultdict(list)
    p = os.path.join(d, 'poses.log')
    if not os.path.exists(p):
        return None, None, None
    ref = _ref(t0)
    for line in open(p, errors='replace'):
        f = line.split()
        if len(f) < 4:
            continue
        try:
            t = unwrap(sod(f[0]), ref); x = float(f[2]); y = float(f[3])   # [11-05] 자정 넘김
        except ValueError:
            continue
        if t0 <= t <= t1:
            by[f[1]].append((t, x, y))
    robots = sorted(by)
    near = round(body_w(d) + 0.10, 4)   # [O45] 몸체 간격 0.1 m (옛 0.73 = 0.63 + 0.10)

    def _still(seq, idx, win=5.0, eps=0.06):
        """seq[idx] 시점에서 뒤로 win 초 동안 eps 안에 머물렀나 (정지 대치 판정)."""
        t, x, y = seq[idx]
        m = idx
        while m > 0 and t - seq[m - 1][0] <= win:
            m -= 1
            if math.hypot(seq[m][1] - x, seq[m][2] - y) > eps:
                return False
        return t - seq[m][0] >= win * 0.6

    mind = float('inf'); contact = 0; standoff = 0
    for i in range(len(robots)):
        for j in range(i + 1, len(robots)):
            a, b = by[robots[i]], by[robots[j]]
            k = 0
            for ia, (t, x, y) in enumerate(a):
                while k < len(b) - 1 and b[k + 1][0] <= t:
                    k += 1
                if k < len(b) and abs(b[k][0] - t) <= 1.5:
                    dd = math.hypot(x - b[k][1], y - b[k][2])
                    if dd < mind: mind = dd
                    if dd < near:
                        # [09-20 사용자] 몸체 간격 **0.1 m** 미만 표본 수 (중심거리 0.63+0.10). 가끔이면 허용, 빈도로 본다.
                        # [09-20 22:55] 두 가지를 갈라 센다: 교행하며 스친 것(정상 교통) 과 **멈춘 채 맞선 것**(대치 = 교착).
                        contact += 1
                        if _still(a, ia) and _still(b, k):
                            standoff += 1
    return mind, contact, standoff


def watch_alarms(d):
    p = os.path.join(d, 'watch.log')
    if not os.path.exists(p):
        return '-'
    c = collections.Counter()
    for line in open(p, errors='replace'):
        if '!!' not in line:
            continue                       # 경보 줄만 (요약 줄의 "0회" 는 세지 않는다)
        for k in ('충돌', '전원', '개별 잼', '완주 없음', '노드 사망'):
            if k in line: c[k] += 1
    return ', '.join(f'{k} {n}' for k, n in c.items()) or '0'


def abort_reports(d, since):
    n = 0
    t0 = _ref(sod(since))
    for f in glob.glob(os.path.join(d, 'r*.jsonl')):
        for line in open(f, errors='replace'):
            try: e = json.loads(line)
            except Exception: continue
            if e.get('topic') != 'decision_state': continue
            # [11-05] 예전: HH:MM:SS 문자열 비교 — 자정 뒤 공지가 빠졌다. 편 초로 비교한다.
            if t0 is not None and epoch_sod(e['t'], t0) < t0: continue
            v = e['value'] if isinstance(e['value'], str) else str(e['value'])
            if 'ABORT' in v or v.startswith('STOP'): n += 1
    return n


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b'); ap.add_argument('--minutes', type=float, default=0)
    ap.add_argument('--label', nargs=2, default=('v1', 'v2'))
    args = ap.parse_args()
    rows = []
    cols = []
    for d in (args.a, args.b):
        since = relay_start(d); t0 = sod(since); t1 = t0 + args.minutes * 60 if args.minutes else 1e9
        ok, fail, dur = relay_results(d, t0, t1)
        ps, ps_txt = pause_stats(d, since)
        mr = multi_report(d, since)
        mind, contact, _standoff = poses(d, t0, t1)
        col = collections.OrderedDict()
        col['릴레이 시작'] = since
        col['완주 (로봇별)'] = ' '.join(f'{r}:{ok[r]}' for r in sorted(ok)) + f'  합계 {sum(ok.values())}'
        col['실패'] = ', '.join(f'{k} {n}' for k, n in fail.items()) or '0'
        col['완주 소요 중앙값'] = f'{sorted(dur)[len(dur)//2]:.0f} s' if dur else '-'
        col['HIT'] = ' '.join(str(x) for x in mr.get('HIT', []))
        col['조정 시퀀스 (정지포함)'] = ' '.join(f'{r}:{v[0]}({v[1]})' for r, v in sorted(ps.items()))
        col['정지 s / 감속 s'] = ' '.join(f'{r}:{v[3]}/{v[4]}' for r, v in sorted(ps.items())) + f'  합계 {sum(v[3] for v in ps.values())}/{sum(v[4] for v in ps.values())}'
        col['agent replan 시도'] = ' '.join(str(x) for x in mr.get('agent replan 시도', []))
        col['BT recovery'] = ' '.join(str(x) for x in mr.get('BT recovery', []))
        col['경로검증 403'] = ' '.join(str(x) for x in mr.get('경로검증 403(Detour)', []))
        col['관제 보고(ABORT/STOP)'] = str(abort_reports(d, since))
        col['최소 접근 / 접촉<0.7m 표본'] = f'{mind:.2f} m / {contact}' if mind is not None else '-'
        col['감시 경보'] = watch_alarms(d)
        cols.append(col)
    keys = list(cols[0].keys())
    w = max(len(k) for k in keys) + 2
    print(f'{"지표":{w}s} {args.label[0]:40s} {args.label[1]}')
    print('-' * (w + 82))
    for k in keys:
        print(f'{k:{w}s} {str(cols[0][k]):40s} {cols[1][k]}')


if __name__ == '__main__':
    main()
