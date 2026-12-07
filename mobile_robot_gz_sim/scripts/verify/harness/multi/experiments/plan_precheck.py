#!/usr/bin/env python3
"""[10-30 이식] 치환이 끝난 계획 파일(plan.txt) 이 가리키는 파일·패키지가 이 PC 에 있는지 미리 확인한다.

run_plan.sh 가 판을 띄우기 전에 부른다. 하나라도 없으면 이유를 찍고 exit 1 → run_plan 이 그 계획을 건너뛴다
(예전에는 overlay·PV_OVERLAY 가 없으면 큐가 멈추거나, 죽은 스택으로 판 폴더만 만들어졌다).

확인하는 것
  - 실행 줄·#env·#bg 에 있는 절대경로 중 파일 확장자가 있는 것 (.yaml .yml .xml .json .sdf .py .sh .pgm .lua)
  - #env PV_OVERLAY=<dir> → <dir>/setup.bash
  - #env SIM_BT_THROUGH_POSES=<이름만> → amr_bringup share/behavior_trees/<이름> (field_stack.launch.py 와 같은 규칙)
  - POLICY 칸이 v2 (v2, v2l, v2@..., v2l@...) → ament 에 multi_agent_behavior_v2 패키지가 있어야 한다 (10-30 사본 삭제)
  - 남은 치환자 (@REPO@ 등) — 치환 안 된 것이 있으면 실패
  - [11-05] <분> 칸이 정수가 아니면 실패 (ab_queue.sh 의 $((MIN * 60)) 이 깨진다 — 600.0 도 안 된다)
[11-05 롱런] 경고 (PRECHECK WARN, 실패 아님 — run_plan.sh 가 화면에 보여만 준다):
  - <분> > 120 인데 끝이 있는 주행: relay --loops N (N > 0), 또는 --scenario 에서 로봇의 단계에 끝없는 loop
    (count·sec·until 이 없는 loop) 가 없는 것, 또는 --route·시나리오가 없는 로봇. 주행이 먼저 끝나도 큐는 <분> 을 그대로 기다린다.
  - (PRECHECK INFO) 지금 시작하면 판이 자정 (이 셸 TZ) 을 넘는다 — 11-05 부터 ab_queue·분석 도구가 처리하므로 참고만.
사용: python3 plan_precheck.py <치환된 plan.txt>
"""
import datetime
import json
import os
import re
import sys
import time

EXT = r'(?:yaml|yml|xml|json|sdf|py|sh|pgm|lua)'
PATH_RE = re.compile(r'(/[^\s+@%,;"\'<>|]+\.' + EXT + r')\b')
PLACEHOLDER_RE = re.compile(r'@(?:REPO|RUNS|WS|AMHS|MAPS_BIG|OVERLAYS)@')


def ament_has(pkg):
    for pre in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        if pre and os.path.exists(os.path.join(pre, 'share', 'ament_index', 'resource_index', 'packages', pkg)):
            return pre
    return None


def _infinite(steps):
    """[11-05] 시나리오 단계에 끝없는 loop (count·sec·until 이 모두 없는 loop) 가 있으면 True (fleet_relay_server scenario_runner 규칙)."""
    for st in steps or []:      # 어디든 끝없는 loop 가 하나라도 있으면 끝없는 것으로 본다 (경고만 하는 어림)
        if isinstance(st, dict) and st.get('step') == 'loop':
            if not any(k in st for k in ('count', 'sec', 'until')) or _infinite(st.get('steps')):
                return True
    return False


def long_run_warnings(no, minutes, line):
    """[11-05 롱런] 실행 줄 하나 → (로봇 수, [경고]). 판 길이 > 120 분인데 주행에 끝이 있으면 경고한다."""
    # [11-05 fix] ab_queue 와 같은 규칙으로 나눈다: 앞 6 칸, (있으면) '--', run_ab 인자 (--robot …) 는 다음 '--' 까지, 그 뒤가 릴레이.
    #   예전 (같은 날 첫 구현) 은 '--' 위치로만 나눠, 첫 '--' 를 뺀 줄 (ab_queue 는 허용) 에서 run_ab·릴레이 칸을 잘못 읽었다.
    toks = line.split()[6:]
    if toks and toks[0] == '--':
        toks = toks[1:]
    k = toks.index('--') if '--' in toks else len(toks)
    run_ab, relay = toks[:k], toks[k + 1:]
    mids = [int(run_ab[i + 1].split(':')[0]) for i, t in enumerate(run_ab[:-1]) if t == '--robot' and run_ab[i + 1].split(':')[0].isdigit()]
    if minutes <= 120:
        return len(mids), []
    out = []
    def opt(name):
        return [relay[i + 1] for i, t in enumerate(relay[:-1]) if t == name]
    loops = opt('--loops')
    if loops and loops[-1].lstrip('-').isdigit() and int(loops[-1]) > 0:
        out.append(f'{no}: {minutes} 분 판인데 relay --loops {loops[-1]} — 그 바퀴 수를 돌면 로봇이 서고 큐는 {minutes} 분을 그대로 기다린다 '
                   '(롱런은 --loops 0)')
    scn = opt('--scenario')
    if scn:
        try:
            data = json.load(open(scn[-1], encoding='utf-8'))
            per = data.get('robots', {}) if isinstance(data, dict) else {}
            for m in mids:
                steps = per.get(str(m))
                if steps is None:
                    out.append(f'{no}: {minutes} 분 판인데 시나리오에 로봇 {m} 단계가 없다 (그 로봇은 서 있는다)')
                elif not _infinite(steps):
                    out.append(f'{no}: {minutes} 분 판인데 시나리오의 로봇 {m} 단계에 끝없는 loop 가 없다 — 단계가 끝나면 그 로봇은 서 있는다')
        except (OSError, ValueError) as e:
            out.append(f'{no}: 시나리오를 읽지 못해 끝 여부를 못 봤다 ({e})')
    else:
        routed = {int(r.split(':')[0]) for r in opt('--route') if r.split(':')[0].isdigit()}
        idle = [m for m in mids if m not in routed]
        if idle:
            out.append(f'{no}: {minutes} 분 판인데 --route 가 없는 로봇 {idle} (그 로봇은 서 있는다)')
    return len(mids), out


def midnight_info(runs):
    """[11-05] 지금 시작하면 어느 판이 자정을 넘는지 (참고). 판마다 기동 약 12 + 20 N + 60 s, 판 사이 정리 약 40 s 로 어림한다."""
    out, t = [], time.time()
    for no, minutes, nrob in runs:
        t += 12 + 20 * max(1, nrob) + 60
        t1 = t + minutes * 60
        d0, d1 = datetime.date.fromtimestamp(t), datetime.date.fromtimestamp(t1)
        if d1 != d0:
            out.append(f'{no}: 지금 시작하면 이 판 ({minutes} 분) 이 자정을 넘는다 (약 {datetime.datetime.fromtimestamp(t):%H:%M} ~ '
                       f'{datetime.datetime.fromtimestamp(t1):%m-%d %H:%M}) — 11-05 부터 ab_queue·분석 도구가 처리한다 (참고). '
                       '분석은 판을 돌린 곳과 같은 TZ 에서')
        t = t1 + 40
    return out


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    plan = sys.argv[1]
    missing = []
    warns, runs = [], []          # [11-05] runs = [(줄 번호, 분, 로봇 수)]
    with open(plan, encoding='utf-8') as fh:
        lines = fh.read().splitlines()
    for no, raw in enumerate(lines, 1):
        line = raw.strip()
        if not line:
            continue
        is_env = line.startswith('#env')
        is_bg = line.startswith('#bg')
        if line.startswith('#') and not (is_env or is_bg):
            continue
        body = line
        if is_env:
            body = re.sub(r'^#env\s+', '', line)
            body = re.sub(r'\s+#.*$', '', body).strip()
        if PLACEHOLDER_RE.search(body):
            missing.append(f'{no}: 치환 안 된 자리표시 {PLACEHOLDER_RE.search(body).group(0)}')
        for p in PATH_RE.findall(body):
            if not os.path.exists(p):
                missing.append(f'{no}: 없음 {p}')
        if is_env and '=' in body:
            key, val = body.split('=', 1)
            if key == 'PV_OVERLAY' and val and not os.path.isfile(os.path.join(val, 'setup.bash')):
                missing.append(f'{no}: PV_OVERLAY setup.bash 없음 {val}')
            if key == 'SIM_BT_THROUGH_POSES' and val and '/' not in val:
                pre = ament_has('amr_bringup')
                bt = os.path.join(pre or '', 'share', 'amr_bringup', 'behavior_trees', val)
                if not pre or not os.path.isfile(bt):
                    missing.append(f'{no}: amr_bringup share 에 BT 없음 {val}')
        if not line.startswith('#'):
            cols = line.split()
            if len(cols) >= 3:
                pol = cols[2].split('@')[0].split('%')[0].split(':')[0]
                if pol.startswith('v2') and not ament_has('multi_agent_behavior_v2'):
                    missing.append(f'{no}: POLICY {cols[2][:40]} — multi_agent_behavior_v2 패키지 없음 (fleet_policy_v2 사본은 10-30 삭제)')
            if len(cols) >= 2:
                if not re.fullmatch(r'\d+', cols[1]):
                    missing.append(f'{no}: <분> 칸 {cols[1]!r} 이 정수가 아니다 (ab_queue.sh 의 $((MIN * 60)) 이 깨진다)')
                else:
                    nrob, w = long_run_warnings(no, int(cols[1]), line)
                    warns += w
                    runs.append((no, int(cols[1]), nrob))
    if missing:
        for m in missing:
            print(f'PRECHECK FAIL {plan}:{m}')
        return 1
    for w in warns:
        print(f'PRECHECK WARN {plan}:{w}')
    for w in midnight_info(runs):
        print(f'PRECHECK INFO {plan}:{w}')
    print(f'PRECHECK OK {plan}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
