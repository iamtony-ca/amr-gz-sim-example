"""[isaac_fleet_ws] fleet.py / monitor_checks.py / filters.py / launch_helpers.py 단위시험 (ROS 불필요).

  cd src/prev_sim_adopted/amr_sim_bridge && python3 -B -m pytest -q test
"""
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from amr_sim_bridge import fleet as F  # noqa: E402
from amr_sim_bridge import monitor_checks as MC  # noqa: E402
from amr_sim_bridge.filters import Biquad  # noqa: E402
from amr_sim_bridge import launch_helpers as LH  # noqa: E402


def _robots(tmp_path, n=3):
    robots = []
    for i in range(n):
        robots.append({'mid': i + 1, 'name': 'r%d' % (i + 1), 'gz_prefix': '/r%d' % (i + 1), 'domain': 150 + i,
                       'base_port': 6101 + 10 * i, 'x': -15.5 + i, 'y': 0.4, 'yaw': 180.0})
    p = tmp_path / 'robots.json'
    p.write_text(json.dumps({'robot_ip': '10.250.0.15', 'server_ip': '10.250.0.14', 'robots': robots}))
    return tmp_path


# ------------------------------------------------------------------ fleet
def test_robot_entry_by_name_and_mid(tmp_path):
    cfg = F.load_robots(str(_robots(tmp_path)))
    e = F.robot_entry(cfg, 'r2')
    assert e['domain'] == 151 and e['base_port'] == 6111 and e['robot_ip'] == '10.250.0.15'
    assert e['server_ip'] == '10.250.0.14'
    assert F.robot_entry(cfg, 3)['domain'] == 152
    assert F.robot_entry(cfg, '1')['name'] == 'r1'
    with pytest.raises(F.FleetError):
        F.robot_entry(cfg, 'r9')


def test_load_robots_from_file_path(tmp_path):
    d = _robots(tmp_path, 1)
    assert F.load_robots(str(d / 'robots.json'))['robots'][0]['domain'] == 150


def test_default_entry_and_ports():
    e = F.default_entry(3)
    assert e == {'mid': 4, 'name': 'r4', 'domain': 153, 'base_port': 6131,
                 'robot_ip': '10.250.0.15', 'server_ip': '10.250.0.14'}
    assert [F.channel_port(6131, p) for p in (5001, 5002, 5003, 5004)] == [6131, 6132, 6133, 6134]
    with pytest.raises(F.FleetError):
        F.channel_port(6101, 8282)


def test_domain_range():
    assert F.check_domain(150) == 150 and F.check_domain('199') == 199
    for bad in (0, 42, 149, 200):
        with pytest.raises(F.FleetError):
            F.check_domain(bad)


def test_gt_topic():
    assert F.gt_topic('r12') == '/model/r12/pose'


# ------------------------------------------------------------------ monitor checks
def _scan(n, half):
    inc = 2 * half / (n - 1)
    return -half, half, n, inc


def test_scan_profile_a_matches_isaac_physx_lidar():
    p = MC.scan_profile('a')
    assert p['hz'] == 12.5
    for t in ('/f_scan', '/b_scan'):
        ok, det = MC.check_scan(t, *_scan(541, 2.31), profile=p)
        assert ok, det


def test_scan_profile_b():
    p = MC.scan_profile('B', hz=25.0)
    assert p['hz'] == 25.0
    assert MC.check_scan('/f_scan', *_scan(1551, 2.30), profile=p)[0]
    assert MC.check_scan('/b_scan', *_scan(1571, 2.33), profile=p)[0]
    # A 스캔이 B 기대값과 섞이면 FAIL
    ok, det = MC.check_scan('/f_scan', *_scan(541, 2.31), profile=p)
    assert not ok and not det['ok_n']
    with pytest.raises(ValueError):
        MC.scan_profile('c')


def test_scan_header_increment_error_detected():
    # CAD_PLAN 4.9 예측: RTX helper 가 increment = span/N 으로 낼 수 있다 → (max-min)/(N-1) 와 다르면 FAIL
    amin, amax, n, _ = _scan(541, 2.31)
    ok, det = MC.check_scan('/f_scan', amin, amax, n, (amax - amin) / n, MC.scan_profile('a'))
    assert not ok and not det['ok_increment'] and det['ok_range'] and det['ok_n']


def test_scan_angle_tolerance():
    p = MC.scan_profile('a')
    n = 541
    assert MC.check_scan('/f_scan', -2.325, 2.325, n, 4.65 / (n - 1), p)[0]        # 0.015 rad off: OK
    assert not MC.check_scan('/f_scan', -2.36, 2.36, n, 4.72 / (n - 1), p)[0]      # 0.05 rad off: FAIL


def test_core_topics_rates_and_frames():
    t = {x[0]: x for x in MC.core_topics('a', robot='r3')}
    assert t['/f_scan'][2] == pytest.approx(10.0) and t['/f_scan'][3] == 'front_laser_link'
    assert t['/b_scan'][3] == 'back_laser_link'
    assert t['/imu'][3] == 'imu_link' and t['/imu'][2] == pytest.approx(40.0)
    assert t['/odom'][3:] == ('odom', 'base_footprint')
    assert '/model/r3/pose' in t and t['/clock'][2] == pytest.approx(80.0)
    t0 = {x[0] for x in MC.core_topics('b', imu_hz=0)}
    assert '/imu' not in t0
    assert {x[0]: x for x in MC.core_topics('b')}['/f_scan'][2] == pytest.approx(24.0)


def test_self_hits():
    inf = float('inf')
    assert MC.count_self_hits([inf, float('nan'), 0.5, 0.31, 20.0]) == 0
    assert MC.count_self_hits([0.29, 0.10, inf, 0.035]) == 3


def test_imu_az():
    assert MC.imu_az_ok(9.81) and MC.imu_az_ok(-9.81)
    assert MC.imu_az_ok(9.81, 'up') and not MC.imu_az_ok(9.81, 'down')
    assert MC.imu_az_ok(-9.81, 'down') and not MC.imu_az_ok(0.2)


def test_tf_edges():
    e = MC.TfEdges()
    e.add('map', 'odom')
    e.add('odom', 'base_footprint')
    e.add('base_footprint', 'base_link')
    ok, det = e.evaluate()
    assert ok, det
    e.add('/world', 'odom')            # map->odom 과 world->odom 이 동시에 = 이중 localization
    ok, det = e.evaluate()
    assert not ok and det['conflicts'] == {'odom': ['map', 'world']}
    e2 = MC.TfEdges()
    e2.add('odom', 'base_footprint')
    ok, det = e2.evaluate()
    assert not ok and det['missing'] == [['map', 'odom']]


def test_odom_child_field_mode():
    # [F29 11-23] SIM_CARTO_TF=field: /odom child base_link, 필수 간선 odom->base_link. 기본은 예전 그대로
    assert MC.ODOM_CHILD_DEFAULT == 'base_footprint'
    assert MC.required_tf_edges() == MC.REQUIRED_TF_EDGES == (('map', 'odom'), ('odom', 'base_footprint'))
    assert MC.required_tf_edges('base_link') == (('map', 'odom'), ('odom', 'base_link'))
    assert MC.core_topics('a', robot='r3') == MC.core_topics('a', robot='r3', odom_child='base_footprint')
    t = {x[0]: x for x in MC.core_topics('a', robot='r3', odom_child='base_link')}
    assert t['/odom'][3:] == ('odom', 'base_link')
    assert [x for x in MC.core_topics('a', robot='r3', odom_child='base_link') if x[0] != '/odom'] == \
        [x for x in MC.core_topics('a', robot='r3') if x[0] != '/odom']
    # 현장 트리 (carto odom->base_link, RSP 는 /tf_static 이라 /tf 에 없다): field 기대값으로 PASS, 기본 기대값으로 missing
    e = MC.TfEdges()
    e.add('map', 'odom')
    e.add('odom', 'base_link')
    ok, det = e.evaluate(required=MC.required_tf_edges('base_link'))
    assert ok, det
    ok, det = e.evaluate()
    assert not ok and det['missing'] == [['odom', 'base_footprint']]
    # 시뮬레이터 odom TF 가 새어 나오면 (odom->base_footprint 도 /tf 에) field 판정에서도 간선이 보인다 (tf_judge T3 가 FAIL 로 본다)
    e.add('odom', 'base_footprint')
    ok, det = e.evaluate(required=MC.required_tf_edges('base_link'))
    assert ok and 'odom->base_footprint' in det['edges']
    # base_link 에 /tf 부모가 둘 (odom 과 base_footprint) 이면 conflicts
    e.add('base_footprint', 'base_link')
    ok, det = e.evaluate(required=MC.required_tf_edges('base_link'))
    assert not ok and det['conflicts'] == {'base_link': ['base_footprint', 'odom']}


def test_sim_monitor_odom_child_defaults(monkeypatch):
    # [F29] sim_monitor 는 rclpy 를 main() 안에서만 부른다 → parser 만 시험 (ROS 불필요)
    from amr_sim_bridge import sim_monitor as SM
    monkeypatch.delenv('SIM_CARTO_TF', raising=False)
    a = SM.make_parser().parse_args([])
    assert (a.odom_child, a.base_frame) == ('base_footprint', 'base_footprint')
    for v in ('0', 'off', 'sim', ''):
        monkeypatch.setenv('SIM_CARTO_TF', v)
        a = SM.make_parser().parse_args([])
        assert (a.odom_child, a.base_frame) == ('base_footprint', 'base_footprint'), v
    monkeypatch.setenv('SIM_CARTO_TF', 'FIELD  # 설명')
    a = SM.make_parser().parse_args([])
    assert (a.odom_child, a.base_frame) == ('base_link', 'base_link')
    monkeypatch.delenv('SIM_CARTO_TF')
    a = SM.make_parser().parse_args(['--odom-child', 'base_link', '--base-frame', 'base_link'])
    assert (a.odom_child, a.base_frame) == ('base_link', 'base_link')



def test_sim_monitor_odom_child_from_run_info(monkeypatch, tmp_path):
    # [F29 11-23] env 없이도 --run 판의 RUN_INFO 가 carto_tf=field 면 기본 base_link (명시한 값은 그대로)
    SM = pytest.importorskip('amr_sim_bridge.sim_monitor')
    monkeypatch.delenv('SIM_CARTO_TF', raising=False)
    off = tmp_path / 'off'; off.mkdir(); (off / 'RUN_INFO').write_text('backend=isaac\nlocalization=cartographer lua_sha=x\n')
    on = tmp_path / 'on'; on.mkdir(); (on / 'RUN_INFO').write_text('backend=isaac\ncarto_tf=field sim_odom_tf=off odom_child=base_link\n')
    for run, want in ((str(tmp_path / 'none'), 'base_footprint'), (str(off), 'base_footprint'), (str(on), 'base_link'), ('', 'base_footprint')):
        a, _ = SM.parse_args(['--run', run] if run else [])
        assert (a.odom_child, a.base_frame) == (want, want), run
    a, _ = SM.parse_args(['--run', str(on), '--odom-child', 'base_footprint', '--base-frame', 'base_footprint'])
    assert (a.odom_child, a.base_frame) == ('base_footprint', 'base_footprint')
    a, _ = SM.parse_args(['--run', str(on), '--robot', 'r2', '--ros-x'])
    assert (a.odom_child, a.base_frame, a.robot, _) == ('base_link', 'base_link', 'r2', ['--ros-x'])


def test_loc_error_and_thresholds():
    dxy, dyaw = MC.loc_error((1.0, 2.0, 0.1), (1.0, 2.05, 0.1 + math.radians(1.0)))
    assert dxy == pytest.approx(0.05) and math.degrees(dyaw) == pytest.approx(1.0)
    assert MC.loc_ok('amcl', dxy, dyaw) and MC.loc_ok('cartographer', dxy, dyaw)
    assert not MC.loc_ok('truth', 0.06, 0.0) and not MC.loc_ok('truth', 0.0, math.radians(1.5))
    # offset: map = R(90°)·world + (1, 0)
    dxy, dyaw = MC.loc_error((1.0, 1.0, math.pi / 2), (1.0, 0.0, 0.0), (1.0, 0.0, math.pi / 2))
    assert dxy == pytest.approx(0.0, abs=1e-9) and dyaw == pytest.approx(0.0, abs=1e-9)
    # yaw 감김
    assert MC.loc_error((0, 0, math.pi - 0.01), (0, 0, -math.pi + 0.01))[1] == pytest.approx(0.02)


def test_rtf():
    assert MC.rtf([(0.0, 0.0)]) is None
    assert MC.rtf([(0.0, 10.0), (2.0, 11.9)]) == pytest.approx(0.95)


def test_quat_yaw():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.1):
        assert MC.yaw_from_quat_xyzw(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


# ------------------------------------------------------------------ IMU low-pass (prev_sim Biquad, 그대로)
def test_biquad_dc_and_attenuation():
    fs = 50.0
    f = Biquad(5.0, fs)
    y = [f(1.0) for _ in range(50)]
    assert y[0] == pytest.approx(1.0) and y[-1] == pytest.approx(1.0)     # 정상 상태로 시작, DC 이득 1
    for fc_ratio, max_amp in ((0.2, 1.05), (4.0, 0.08)):                   # 1 Hz 통과, 20 Hz 감쇠
        g = Biquad(5.0, fs)
        sig = [math.sin(2 * math.pi * 5.0 * fc_ratio * k / fs) for k in range(500)]
        out = [g(x) for x in sig]
        assert max(abs(v) for v in out[250:]) <= max_amp
    # Butterworth -3 dB @ fc
    g = Biquad(5.0, fs)
    out = [g(math.sin(2 * math.pi * 5.0 * k / fs)) for k in range(1000)]
    assert max(abs(v) for v in out[500:]) == pytest.approx(1 / math.sqrt(2), abs=0.02)


# ------------------------------------------------------------------ launch helpers
def test_shim_enabled_defaults():
    assert not LH.shim_enabled({})
    assert not LH.shim_enabled({'SIM_LOCALIZATION': 'amcl'})
    assert LH.shim_enabled({'SIM_LOCALIZATION': 'cartographer  # 주석'})
    assert LH.shim_enabled({'ISF_WINROS_SHIM': '1'})
    assert not LH.shim_enabled({'ISF_WINROS_SHIM': '0', 'SIM_LOCALIZATION': 'cartographer'})


def test_winros_shim_env():
    env = LH.winros_shim_env(share='/s', env={'PATH': '/usr/bin', 'ISF_CARTO_RELOC_LAUNCH': '/x.launch.py'})
    assert env['PATH'] == '/s/sim_bin:/usr/bin' and env['MY_AMR_BATCH'] == '/s/amr_batch'
    assert env['ISF_CARTO_RELOC_LAUNCH'] == '/x.launch.py' and 'ISF_CARTO_RELOC_ARGS' not in env
    assert set(LH.winros_shim_env(share='/s', env={})) == {'PATH', 'MY_AMR_BATCH'}


def test_package_files_present():
    for rel in ('sim_bin/gnome-terminal', 'sim_bin/sudo', 'amr_batch/kill_cartographer.sh',
                'scripts/sim_monitor', 'scripts/fake_windows_client', 'scripts/imu_filter', 'scripts/odom_relay'):
        p = os.path.join(PKG, rel)
        assert os.path.isfile(p) and os.access(p, os.X_OK), rel
