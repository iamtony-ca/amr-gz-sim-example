#!/usr/bin/env python3
"""[isaac_fleet_ws Measure] gz 기준선 계획 op_aw1_pf13 (5대, grid34, lane-dense) 에서 로봇 N 대 계획을 만든다.

  python3 -I gen_plan.py <N> <분> <태그> [--name 이름] [--backend isaac|gz] [--plans-dir 폴더]
      → <plans-dir>/<이름>.txt   (이름 기본 isf_scale_n<N>_<태그>, backend 기본 isaac,
         plans-dir 기본 = 공통 하네스 mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/plans — S5 c4. 예전: isaac/harness/multi/...)
  돌리기 (컨테이너 안):  bash <SW>/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/run_plan.sh <이름>
  → 결과 $SIM_RUNS/isf_scale_n<N>_<태그>/n<N>/  (gz 기준선과 같은 호출 사슬: run_plan → ab_queue → run_ab → launch_multi,
     cmdvel_probe·deviation_probe 기록기도 같이 붙는다)

N <= 5: 기준선의 로봇 1..N 과 그 노선만 남긴다 (waypoint·junction·relay 옵션은 그대로).
N > 5 : grid34 (가로 통로 H1 y=4 / H2 y=0 / H3 y=-4, 세로 V1 x=-18 / V2 -13 / V3 -8 / V4 -3, 각 통로 우측통행 2차선 ±0.4 m)
        에서 기준선이 거의 안 쓰는 차선 (H3 서행 y=-3.6, V3 남행 x=-8.4, V1 북행 아래쪽, V4 남행 아래쪽) 을 주로 쓰는 작은 고리를 더한다.
  r6 = 오른쪽 아래 칸 시계 방향   H2E(-0.4) -7.6→-3.4, V4S(-3.4) -0.4→-3.6, H3W(-3.6) -3.4→-7.6, V3N(-7.6) -3.6→-0.4
  r7 = 왼쪽 아래 칸 시계 방향     H2E(-0.4) -17.6→-13.4, V2S(-13.4) -0.4→-3.6, H3W(-3.6) -13.4→-17.6, V1N(-17.6) -3.6→-0.4
  r8 = 오른쪽 위 칸 반시계 방향   H1W(4.4) -2.6→-8.4, V3S(-8.4) 4.4→-0.4, H2E(-0.4) -8.4→-2.6, V4N(-2.6) -0.4→4.4
  노드 이름·형식은 기준선과 같다 (_J = 차선 교차점, _S = 같은 자리 별명 = relay 의 고리 분할 자리). 교차로 (--junction) 목록은
  그대로 (새 고리의 꺾임은 모두 기존 교차로 안이거나, r3 의 모서리 꺾임 안쪽이라 서로 경로가 겹치지 않는다).
[F29 기본 11-24] SIM_LOCALIZATION=cartographer + SIM_CARTO_LUA_BASE 빈값|amhs 계획은 SIM_CARTO_TF 를 주지 않으면
  '#env SIM_CARTO_TF=field' 가 붙는다 (현장 TF·lua 그대로). 고치지 않은 판은 SIM_CARTO_TF=off 로 만든다.
[지도 고침 11-24] SIM_LOCALIZATION=cartographer 계획은 SIM_CARTO_PBSTREAM 을 주지 않으면 '#env SIM_CARTO_PBSTREAM=@WS@/maps/net_grid34_carto_fixA.bag.pbstream'
  (고친 지도 사본 A) 가 붙는다. 옛 지도는 SIM_CARTO_PBSTREAM=@WS@/maps/net_grid34_carto.bag.pbstream 으로 만든다.
[field-start 기본 12-03, 사용자 결정] 새 계획의 relay 실행 줄 끝에 '--field-start both' 가 붙는다 (현장 관제 PC 프로그램 출발 장치 흉내:
  시작 노드 Inposition 0.25 m 안·0.10 m 이하면 빼기, 첫 목표 45° 이상이면 출발 전 제자리 회전 — TODO_FIELD N19, OPEN_ITEMS O11).
  relay 의 기본은 여전히 off 라 옛 계획·옛 판은 그대로 재현된다. 예전 계획 (흉내 없음) 은 --field-start off 로 만든다 (인자 자체를 안 붙임).
[12-07 새 계획 기본] SIM_NAV2_COMPOSITION=1 (SIM_NAV2_LAUNCH 빈값|amhs), SIM_BODY_HALF=0.32 (SIM_ROBOT cad|simple) — 셸에 값이 없을 때만 줄.
  하네스 빈값은 둘 다 끔이라 옛 계획은 그대로. 끄고 만들려면 SIM_NAV2_COMPOSITION=0 / SIM_BODY_HALF=0.
[sw68 field 12-01 정리] SIM_FOOTPRINT 후보 모드 코드 지움 (마지막 git a109261, 현장 = sw68 = 기본). 셸의 끔 값 (0|off|false|no) 만 줄로 적고 그 밖 값은 거부.
"""
import argparse, os, sys


# [integ 2026-11-05] 모드 env (harness/multi/paths.sh ISF_MODE_VARS 와 같은 목록). 계획을 만드는 셸에 설정된 것만
#   계획 파일의 '#env KEY=VAL' 줄로 적는다 → run_plan.sh 가 그 계획을 도는 동안 export (docker exec 로 env 가 안 넘어가도 된다).
#   아무것도 설정하지 않으면 계획 파일은 예전과 같다 (레거시 측정 재현).
# [S5 c4] 계획에는 새 이름 SIM_X 로 쓴다 (셸의 ISF_X 또는 SIM_X 를 읽는다; 둘 다 있고 다르면 멈춘다). 하네스 paths.sh 가 ISF_X 별칭을 만든다.
MODE_VARS = ('ISF_ROBOT ISF_LIDAR ISF_SCAN ISF_CAD_ROCKERS ISF_CAD_VISUAL ISF_SCANBAND ISF_ODOM ISF_ODOM_2D ISF_CASTER_R ISF_RTX_FORCE SIM_LOCALIZATION '
             'ISF_WINROS_SHIM ISF_CARTO_RELOC_LAUNCH ISF_CARTO_RELOC_ARGS ISF_CARTO_PBSTREAM ISF_CARTO_LUA_EXTRA SIM_CARTO_LUA_BASE '
             'ISF_CARTO_SCAN_RESTAMP ISF_SIM_MONITOR ISF_SIM_MONITOR_SEC ISF_SIM_MONITOR_DELAY ISF_SIM_MONITOR_SKIP '
             'ISF_SIM_MONITOR_GROUPS SIM_SAFETY_PLC ISAAC_ARGS PROC_WATCH PROC_WATCH_PERIOD SIM_LONGRUN_QUIET '
             'SIM_GZ_CAD_COLLISION SIM_GZ_CAD_SCANBAND SIM_RSP SIM_CARTO_P2L SIM_FIELD_INCLUDE SIM_NAV2_LAUNCH SIM_CARTO_TF SIM_FOOTPRINT SIM_BODY_HALF SIM_NAV2_COMPOSITION SIM_CMD_TIMEOUT').split()   # [O45 12-07] SIM_BODY_HALF (공통, 기본 끔)
#   # [FP 11-26] SIM_FOOTPRINT ([sw68 field 12-01 정리] 모드 지움 — 끔 값만 받고 그 밖 값은 거부, 말없이 버리지 않게 목록에 남긴다)   # [F29 11-23] SIM_CARTO_TF (field, carto·amhs 판만, 빈값 = 줄 없음)   # [S9 항목 4] SIM_NAV2_LAUNCH (amhs, 공통 모드, 빈값 = 줄 없음)   # [S9 항목 3] SIM_FIELD_INCLUDE (0|ac|1, 공통 모드, 빈값 = 줄 없음)   # [S9 항목 2] SIM_CARTO_P2L (1|cm, carto 판만, 기본 빈값 = 줄 없음)   # [S7·S8 합침] SIM_RSP (sim|v5, 공통 모드, 기본 빈값 = 줄 없음)   # [S5 c4] 하네스 계측 스위치 3 개 (dev30)   # [reconcile 11-06] SIM_MONITOR_DELAY/SKIP/GROUPS 더함, [S3 11-17] SIM_CARTO_LUA_BASE

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PLANS = os.path.join(REPO, 'mobile_robot_gz_sim', 'scripts', 'verify', 'harness', 'multi', 'experiments', 'plans')   # [S5 c4] 공통 하네스
ISAAC_ONLY = {'ROBOT', 'LIDAR', 'SCAN', 'CAD_ROCKERS', 'CAD_VISUAL', 'SCANBAND', 'ODOM', 'CASTER_R', 'RTX_FORCE'}
PBS_DEFAULT = '@WS@/maps/net_grid34_carto_fixA.bag.pbstream'   # [지도 고침 11-24] 새 carto 계획 기본 지도 (SR isaac/maps → SW maps)
GZ_CAD_ONLY = {'SIM_GZ_CAD_COLLISION', 'SIM_GZ_CAD_SCANBAND'}   # [S7] gz A 전용 (SIM_ROBOT=cad + --backend gz 에서만)


def new_name(k):
    """ISF_X → SIM_X (ISF_SIM_MONITOR* → SIM_MONITOR*). SIM_* · ISAAC_ARGS 는 그대로."""
    if k.startswith('ISF_SIM_'):
        return k[4:]
    if k.startswith('ISF_'):
        return 'SIM_' + k[4:]
    return k

EXTRA = {
    6: {'spawn': '6:-5.5:-3.6:180',
        'wps': [('r6_H3W6', -5.5, -3.6, 180), ('r6_V3N6_J', -7.6, -3.6, 180), ('r6_V3N6', -7.6, -2.0, 90),
                ('r6_H2E6_J', -7.6, -0.4, 90), ('r6_H2E6', -5.5, -0.4, 0), ('r6_H2E6_S', -5.5, -0.4, 0),
                ('r6_V4S6_J', -3.4, -0.4, 0), ('r6_V4S6', -3.4, -2.0, -90), ('r6_H3W6_J', -3.4, -3.6, -90)],
        'route': 'r6_H3W6,r6_V3N6_J,r6_V3N6,r6_H2E6_J,r6_H2E6,r6_H2E6_S,r6_V4S6_J,r6_V4S6,r6_H3W6_J,r6_H3W6'},
    7: {'spawn': '7:-15.5:-3.6:180',
        'wps': [('r7_H3W7', -15.5, -3.6, 180), ('r7_V1N7_J', -17.6, -3.6, 180), ('r7_V1N7', -17.6, -2.0, 90),
                ('r7_H2E7_J', -17.6, -0.4, 90), ('r7_H2E7', -15.5, -0.4, 0), ('r7_H2E7_S', -15.5, -0.4, 0),
                ('r7_V2S7_J', -13.4, -0.4, 0), ('r7_V2S7', -13.4, -2.6, -90), ('r7_H3W7_J', -13.4, -3.6, -90)],
        'route': 'r7_H3W7,r7_V1N7_J,r7_V1N7,r7_H2E7_J,r7_H2E7,r7_H2E7_S,r7_V2S7_J,r7_V2S7,r7_H3W7_J,r7_H3W7'},
    8: {'spawn': '8:-5.5:4.4:180',
        'wps': [('r8_H1W8', -5.5, 4.4, 180), ('r8_V3S8_J', -8.4, 4.4, 180), ('r8_V3S8', -8.4, 2.0, -90),
                ('r8_H2E8_J', -8.4, -0.4, -90), ('r8_H2E8', -6.0, -0.4, 0), ('r8_H2E8_S', -6.0, -0.4, 0),
                ('r8_V4N8_J', -2.6, -0.4, 0), ('r8_V4N8', -2.6, 2.0, 90), ('r8_H1W8_J', -2.6, 4.4, 90)],
        'route': 'r8_H1W8,r8_V3S8_J,r8_V3S8,r8_H2E8_J,r8_H2E8,r8_H2E8_S,r8_V4N8_J,r8_V4N8,r8_H1W8_J,r8_H1W8'},
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('n', type=int); ap.add_argument('mins'); ap.add_argument('tag')
    ap.add_argument('--name', default=None, help='계획 이름 (기본 isf_scale_n<N>_<태그>)')
    ap.add_argument('--backend', choices=('isaac', 'gz'), default='isaac', help="'#env SIM_BACKEND=' 줄")
    ap.add_argument('--plans-dir', default=PLANS)
    # [field-start 기본 12-03, 사용자 결정] relay --field-start 값. off = 인자를 붙이지 않음 (relay 기본 off = 12-03 전 계획과 같은 줄)
    ap.add_argument('--field-start', choices=('off', 'skip', 'rotate', 'both'), default='both',
                    help="relay '--field-start' (기본 both = 현장 출발 장치 흉내; off = 인자 없음)")
    a = ap.parse_args()
    n, mins, tag = a.n, a.mins, a.tag
    if n > 5 + len(EXTRA):
        sys.exit(f'N <= {5 + len(EXTRA)}')
    src = os.path.join(PLANS, 'op_aw1_pf13.txt')   # 기준선은 늘 공통 하네스의 것
    line = [l for l in open(src) if l.strip() and not l.startswith('#')][0].split()
    name = a.name or f'isf_scale_n{n}_{tag}'
    line[0] = f'@RUNS@/n{n}'
    line[1] = mins
    out, i = [], 0
    while i < len(line):
        if line[i] in ('--robot', '--route') and int(line[i + 1].split(':')[0]) > n:
            i += 2; continue
        out.append(line[i]); i += 1
    # 로봇 칸 (첫 '--' 와 둘째 '--' 사이) 끝에 추가 로봇 스폰
    seps = [k for k, x in enumerate(out) if x == '--']
    spawn, relay = [], []
    for m in range(6, n + 1):
        e = EXTRA[m]
        spawn += ['--robot', e['spawn']]
        relay += sum([['--wp', f'{w}:{x:.2f}:{y:.2f}:{yaw}'] for w, x, y, yaw in e['wps']], [])
        relay += ['--route', f'{m}:{e["route"]}']
    out = out[:seps[1]] + spawn + out[seps[1]:seps[1] + 1] + relay + out[seps[1] + 1:]
    if '--field-start' in out:    # 기준선에 이미 있으면 (지금은 없음) 두 번 넣지 않는다
        sys.exit('기준선 op_aw1_pf13 에 이미 --field-start 가 있다 — gen_plan 의 기본 붙이기와 겹친다')
    if a.field_start != 'off':    # [field-start 기본 12-03] relay 인자는 실행 줄 끝 (relay 칸) 에 붙인다
        out += ['--field-start', a.field_start]
    hdr = (f'# [isaac_fleet_ws Measure] op_aw1_pf13 (gz 기준선, 5대 lane-dense grid34, POLICY v1, field relay) 의 로봇 {n} 대 판, {mins} 분.\n'
           f'# 생성: isaac/measure/gen_plan.py {" ".join(sys.argv[1:])}. N<=5 는 로봇 1..N 만, N>5 는 r6..r8 고리 추가 (gen_plan.py 설명).\n')
    hdr += f'#env SIM_BACKEND={a.backend}\n'
    for k in MODE_VARS:
        nk = new_name(k)
        vo, vn = os.environ.get(k, '').strip(), os.environ.get(nk, '').strip()
        if vo and vn and vo != vn:
            sys.exit(f'{k}={vo} 와 {nk}={vn} 가 다르다')
        v = vn or vo
        if v:
            if '\n' in v or '#' in v:
                sys.exit(f'{nk}: 줄바꿈·# 은 #env 줄에 쓸 수 없다')
            # [S6] gz 에서 SIM_ROBOT 은 gz·legacy·simple (B) 를 받는다. [S7] cad (A) 도 받는다. CAD 전용 Isaac 모드 (LIDAR·SCANBAND·CAD_*) 는 계속 거부
            if a.backend == 'gz' and (nk[4:] in ISAAC_ONLY or nk == 'ISAAC_ARGS') and not (nk == 'SIM_ROBOT' and v in ('gz', 'legacy', 'simple', 'cad')):
                sys.exit(f'--backend gz 에 Isaac 전용 모드 {nk}={v}')
            if nk in GZ_CAD_ONLY:
                robot = (os.environ.get('SIM_ROBOT') or os.environ.get('ISF_ROBOT') or '').strip()
                if a.backend != 'gz' or robot != 'cad':
                    sys.exit(f'{nk}={v} 는 --backend gz + SIM_ROBOT=cad 에서만')
            if nk == 'SIM_CARTO_P2L':   # [S9 항목 2] carto 판만 (launch_multi 도 멈추지만 계획을 만들 때 먼저)
                loc = (os.environ.get('SIM_LOCALIZATION') or '').split('#', 1)[0].strip().lower()
                if v.lower() not in ('0', 'off', 'false', 'no') and loc != 'cartographer':
                    sys.exit(f'{nk}={v} 는 SIM_LOCALIZATION=cartographer 계획에서만')
            if nk == 'SIM_CARTO_TF':    # [F29 11-23] carto + lua_base amhs 판만 (launch_multi 도 멈추지만 계획을 만들 때 먼저)
                loc = (os.environ.get('SIM_LOCALIZATION') or '').split('#', 1)[0].strip().lower()
                lb = (os.environ.get('SIM_CARTO_LUA_BASE') or 'amhs').split('#', 1)[0].strip().lower() or 'amhs'
                if v.lower() not in ('0', 'off', 'false', 'no', 'sim') and (loc != 'cartographer' or lb != 'amhs'):
                    sys.exit(f'{nk}={v} 는 SIM_LOCALIZATION=cartographer + SIM_CARTO_LUA_BASE=amhs 계획에서만')
            if nk == 'SIM_FOOTPRINT' and v.lower() not in ('0', 'off', 'false', 'no'):   # [sw68 field 12-01 정리] 끔 값만 (launch_multi·run_scale 도 멈춘다)
                sys.exit(f'{nk}={v} removed 12-01 — field = sw68, leave SIM_FOOTPRINT empty')
            hdr += f'#env {nk}={v}\n'
    # [F29 기본 11-24, 사용자 결정 (b)] 새 계획의 carto 기본 = 현장 TF·lua 그대로 (SIM_CARTO_TF=field). 계획 파일에만 적는다:
    #   하네스 (paths.sh sim_carto_tf_norm) 의 빈값은 여전히 끔이라 옛 계획·옛 판은 그대로 재현된다.
    #   SIM_LOCALIZATION=cartographer + SIM_CARTO_LUA_BASE 빈값|amhs 이고 셸에 SIM_CARTO_TF 가 없을 때만 줄을 더한다.
    #   예전 계획 (고치지 않은 판) 이 필요하면 SIM_CARTO_TF=off (또는 sim) 를 주고 만든다 → '#env SIM_CARTO_TF=off' 줄.
    if not (os.environ.get('SIM_CARTO_TF') or '').strip():
        loc = (os.environ.get('SIM_LOCALIZATION') or '').split('#', 1)[0].strip().lower()
        lb = (os.environ.get('SIM_CARTO_LUA_BASE') or 'amhs').split('#', 1)[0].strip().lower() or 'amhs'
        if loc == 'cartographer' and lb == 'amhs':
            hdr += '#env SIM_CARTO_TF=field\n'
    # [지도 고침 11-24, 사용자 결정] 새 carto 계획의 기본 지도 = 고친 사본 A (isaac/maps/README.md '고친 사본 A'). 계획 파일에만 적는다:
    #   하네스 기본 (launch_multi ISF_CARTO_PBSTREAM 빈값) 은 옛 지도 그대로라 옛 계획은 그대로 재현된다.
    #   SIM_LOCALIZATION=cartographer 이고 셸에 SIM_CARTO_PBSTREAM (ISF_CARTO_PBSTREAM) 이 없을 때만. @WS@ 는 run_plan.sh 가 바꾼다.
    #   옛 지도가 필요하면 SIM_CARTO_PBSTREAM=@WS@/maps/net_grid34_carto.bag.pbstream 을 주고 만든다.
    if not (os.environ.get('SIM_CARTO_PBSTREAM') or os.environ.get('ISF_CARTO_PBSTREAM') or '').strip():
        loc = (os.environ.get('SIM_LOCALIZATION') or '').split('#', 1)[0].strip().lower()
        if loc == 'cartographer':
            hdr += f'#env SIM_CARTO_PBSTREAM={PBS_DEFAULT}\n'
    # [12-07 사용자 "권장하는대로"] 새 계획 기본 둘 (하네스 빈값은 끔 그대로 → 옛 계획·옛 판 재현). 셸에 값이 없을 때만 줄을 더한다:
    #   SIM_NAV2_COMPOSITION=1 — SIM_NAV2_LAUNCH 빈값|amhs (현장처럼 Nav2 조합, amhs launch 의 조합 가지 그대로). 끄려면 SIM_NAV2_COMPOSITION=0.
    #   SIM_BODY_HALF=0.32     — SIM_ROBOT cad|simple (접촉 몸체 = 실측 0.64, O45). 끄려면 SIM_BODY_HALF=0.
    if not (os.environ.get('SIM_NAV2_COMPOSITION') or '').strip():
        n2l = (os.environ.get('SIM_NAV2_LAUNCH') or '').split('#', 1)[0].strip().lower()
        if n2l in ('', 'amhs'):
            hdr += '#env SIM_NAV2_COMPOSITION=1\n'
    if not (os.environ.get('SIM_BODY_HALF') or '').strip():
        robot = (os.environ.get('SIM_ROBOT') or os.environ.get('ISF_ROBOT') or '').split('#', 1)[0].strip().lower()
        if robot in ('cad', 'simple'):
            hdr += '#env SIM_BODY_HALF=0.32\n'
    p = os.path.join(a.plans_dir, name + '.txt')
    open(p, 'w').write(hdr + ' '.join(out) + '\n')
    print(p)


if __name__ == '__main__':
    main()
