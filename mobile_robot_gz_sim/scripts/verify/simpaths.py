"""[10-30 이식] 하네스 공통 경로 (python). harness/multi/paths.sh 와 같은 규칙 — 절대경로를 박지 않는다.

  VERIFY   = 이 파일이 있는 폴더 (.../mobile_robot_gz_sim/scripts/verify)
  PKG      = .../amr-gz-sim-example/mobile_robot_gz_sim
  REPO     = .../amr-gz-sim-example
  WS       = $MY_WS_DIR 또는 REPO/../..           (colcon 워크스페이스)
  AMHS     = $AMHS_DIR 또는 WS/src/amhs
  WORK     = WS 의 부모 폴더
  SIM_RUNS = $SIM_RUNS 또는 WORK/sim_runs           (판 결과)
  SIM_MAPS_BIG     = $SIM_MAPS_BIG 또는 WORK/sim_maps_big
  SIM_OVERLAY_ROOT = $SIM_OVERLAY_ROOT 또는 WORK     (옛 pv_*_ws overlay)

쓰는 쪽 (하위 폴더에서도 찾도록 위로 올라가며 찾는다):
    import os as _os, sys as _sys
    _d = _os.path.dirname(_os.path.abspath(__file__))
    while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
        _d = _os.path.dirname(_d)
    _sys.path.insert(0, _d)
    import simpaths as _SP
"""
import os

VERIFY = os.path.dirname(os.path.realpath(__file__))   # [11-05] install/ symlink 사본으로 불러도 src 기준
PKG = os.path.dirname(os.path.dirname(VERIFY))
REPO = os.path.dirname(PKG)
WS = (os.environ.get('MY_WS_DIR') or os.path.dirname(os.path.dirname(REPO))).rstrip('/')
AMHS = (os.environ.get('AMHS_DIR') or os.path.join(WS, 'src', 'amhs')).rstrip('/')
WORK = os.path.dirname(WS)
SIM_RUNS = os.environ.get('SIM_RUNS') or os.path.join(WORK, 'sim_runs')
SIM_MAPS_BIG = os.environ.get('SIM_MAPS_BIG') or os.path.join(WORK, 'sim_maps_big')
SIM_OVERLAY_ROOT = os.environ.get('SIM_OVERLAY_ROOT') or WORK

if __name__ == '__main__':
    for k in ('VERIFY', 'PKG', 'REPO', 'WS', 'AMHS', 'WORK', 'SIM_RUNS', 'SIM_MAPS_BIG', 'SIM_OVERLAY_ROOT'):
        print(f'{k:17s} {globals()[k]}')
