"""[11-03 SAFE2 R5] shot_metrics 를 B0 원자료에 다시 돌려 workflow 분석 (b0/synthesis.md A7·A8) 과 같은 분류가 나오는지.
원자료가 없으면 건너뛴다 (다른 PC)."""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import proximity_rig as P  # noqa: E402

_d = os.path.dirname(os.path.abspath(__file__))   # [11-05 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 기본값)
while not os.path.isfile(os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = os.path.dirname(_d)
sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
BASE = os.path.join(_SP.SIM_RUNS, 'prox_1102')   # $SIM_RUNS 또는 <WS 의 부모>/sim_runs


def recompute(run_dir, sid):
    d = os.path.join(BASE, run_dir, 'rig', sid)
    if not os.path.isdir(d):
        pytest.skip('no data')
    sh = json.load(open(os.path.join(d, 'shot.json')))
    rec = json.load(open(os.path.join(d, 'raw.json')))
    t_run = min(x['t'] for x in rec['status'] if x['s'] == 'RECEIVED_GOAL')
    st = sh['staging_true']
    st_pose = (st[0], st[1], math.radians(st[2]))
    w = sh['wall']
    wall_d = {'center_world': w['center_world'], 'yaw_deg': w.get('yaw_deg', st[2]), 'sx': w['sx'], 'sy': w['sy']}
    run = {k: sh['run'].get(k) for k in ('result', 'sec', 'err_msg')}
    env = json.load(open(os.path.join(BASE, run_dir, 'rig', 'rig_args.json'))).get('env', {})
    run['plc_mode'] = (env.get('SIM_SAFETY_PLC') or ('emu' if '_emu' in run_dir else 'stub')).lower()
    t_end = max(x[0] for x in rec['poses'])
    return P.shot_metrics(rec, run, st_pose, wall_d, w['side'], w['gap'], sh['mode'], t_run, t_run - 6.0, t_end), sh['run']


@pytest.mark.parametrize('run_dir,sid,cls', [
    ('safe2_B0_emu', 'B0e_L030_N_r2', 'narrow_plc_deadlock'),
    ('safe2_B0_emu', 'B0e_L030_N_r3', 'narrow_plc_deadlock'),
    ('safe2_B0_emu', 'B0e_R030_N_r3', 'narrow_plc_deadlock'),
    ('safe2_B0_emu', 'B0e_L040_S_r3', 'narrow_plc_deadlock'),
    ('safe2_B0_emu', 'B0e_L040_N_r3', 'rg1_livelock'),
    ('safe2_B0_stub', 'B0s_L020_S_r1', 'overlap_stay'),
    ('safe2_B0_stub', 'B0s_R020_S_r1', 'overlap_stay'),
    ('safe2_B0_stub', 'B0s_L040_S_r1', 'OK'),
    ('safe2_B0_emu', 'B0e_R040_N_r1', 'OK'),
    ('safe2_B1_stub', 'B1s_R030_S_p2', 'controller'),     # 11-03 B1: 스텁 판이 plc_sto 로 잘못 분류되던 것
    ('safe2_B1_emu', 'B1e_L030_N_p1', 'narrow_plc_deadlock'),
])
def test_terminal_class(run_dir, sid, cls):
    run, old = recompute(run_dir, sid)
    assert run['terminal'] == cls, (run['terminal'], run.get('timeline', [])[-5:])
    assert abs(run['min_box_gap_cm'] - old['min_box_gap_cm']) < 0.05      # 기존 지표 회귀 (t_run 을 상태 로그로 근사하므로 0.05 cm 허용)


def test_recovery_yaw_and_trip_gap_present():
    run, _ = recompute('safe2_B0_emu', 'B0e_R030_N_r3')
    assert run['recovery_peak_yaw_deg'] is not None and run['recovery_peak_yaw_deg'] > 1.0
    assert run['trip_box_gap_cm'] < 1.9 + 0.3          # Narrow 오른쪽 폭 1.9 근처에서 끊김 (synthesis A7: 1.74)
