"""[정리 11-18] 측정 도구 경로 기본값. 환경변수가 먼저, 없으면 이 파일 위치에서 찾는다 (옛 작업 공간 경로 굳힘 없음).

  SIM_WORK          작업 루트 W. 없으면 이 파일 경로의 '/v2_ws/src/' 또는 '/sim_ws/' 앞부분
                    (SR/isaac/measure/compare → W, SW 배포본 SW/measure/compare → W). 호스트·컨테이너 표기 둘 다 된다.
  SIM_SW            sim_ws (기본 W/sim_ws)
  SIM_SR            sim 저장소 (기본 W/v2_ws/src/amr-gz-sim-example) — git 읽기만
  SIM_MEASURE_OUT   측정 출력 뿌리 (기본 SW/results/measure). 단계마다 <뿌리>/<단계>/cmp 등
  SIM_DRY_ROOT      dry 판 뿌리 (기본 SW/results/dry)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def work():
    w = os.environ.get('SIM_WORK')
    if w:
        return os.path.normpath(w)
    for mark in ('/v2_ws/src/', '/sim_ws/'):
        i = HERE.find(mark)
        if i > 0:
            return HERE[:i]
    raise SystemExit(f'[measure_paths] 작업 루트를 못 찾는다 ({HERE}). SIM_WORK=<작업 루트> 로 준다')


def sw():
    return os.path.normpath(os.environ.get('SIM_SW') or os.path.join(work(), 'sim_ws'))


def sr():
    return os.path.normpath(os.environ.get('SIM_SR') or os.path.join(work(), 'v2_ws', 'src', 'amr-gz-sim-example'))


def results():
    return os.path.join(sw(), 'results')


def measure_out():
    return os.path.normpath(os.environ.get('SIM_MEASURE_OUT') or os.path.join(results(), 'measure'))


def dry_root():
    return os.path.normpath(os.environ.get('SIM_DRY_ROOT') or os.path.join(results(), 'dry'))
