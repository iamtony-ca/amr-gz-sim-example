"""[isaac_fleet_ws] winros_bridge 전용 shim 시험 (ROS 불필요): sim_bin/gnome-terminal, sim_bin/sudo, amr_batch/kill_cartographer.sh.

kill_cartographer 시험은 /bin/sleep 사본을 tmp/.../cartographer_node 로 띄운 **이 시험의 자식 프로세스만** 대상으로 한다
(환경 표식 ISF_RUN=<tmp 고유 경로>). 끝나면 남은 자식은 시험이 직접 죽인다.
"""
import os
import shutil
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
GT = os.path.join(PKG, 'sim_bin', 'gnome-terminal')
SUDO = os.path.join(PKG, 'sim_bin', 'sudo')
KILL = os.path.join(PKG, 'amr_batch', 'kill_cartographer.sh')

RELOC = ("ros2 launch mobile_robot_bringup mobile_robot_localization_norviz.launch.py "
         "map_file_name:=/maps/x.pbstream use_init_pose:=true init_x:=1.500000 init_y:=-2.000000 init_yaw:=0.785398")


def _env(run, **kw):
    e = {k: v for k, v in os.environ.items() if not k.startswith(('ISF_', 'SIM_LOCALIZATION', 'AMR_SIM'))}
    e.update({'ISF_RUN': str(run), 'ROS_DOMAIN_ID': '185', 'ISF_SHIM_LOGDIR': str(run)})
    e.update({k: str(v) for k, v in kw.items()})
    return e


def _log(run, dom='185'):
    p = os.path.join(str(run), 'winros_shim_d%s.log' % dom)
    return open(p).read() if os.path.exists(p) else ''


# ------------------------------------------------------------------ gnome-terminal
def test_amcl_reloc_becomes_initialpose(tmp_path):
    r = subprocess.run([GT, '-e', RELOC], env=_env(tmp_path, ISF_SHIM_DRYRUN=1), timeout=20)
    assert r.returncode == 0
    log = _log(tmp_path)
    assert 'AMCL-MODE' in log and 'DRYRUN' in log
    assert '/initialpose' in log and 'x: 1.5, y: -2.0' in log
    assert 'z: 0.38268' in log and 'w: 0.92387' in log      # yaw 0.785398


def test_reboot_path_blocked(tmp_path):
    # winros 8282: "gnome-terminal -- echo <암호> | sudo -S reboot" (시험은 아무 문자열)
    r = subprocess.run(['sh', '-c', "gnome-terminal -- echo x | sudo -S reboot"],
                       env=dict(_env(tmp_path), PATH=os.path.join(PKG, 'sim_bin') + ':' + os.environ['PATH']),
                       capture_output=True, text=True, timeout=20)
    assert r.returncode == 1                # sudo shim 실패
    log = _log(tmp_path)
    assert 'BLOCKED (localization 재기동이 아님): echo x' in log
    assert 'BLOCKED sudo -S reboot' in log
    assert not any(n.endswith('.pids') for n in os.listdir(tmp_path))


def test_cartographer_without_launch_blocked(tmp_path):
    subprocess.run([GT, '-e', RELOC], env=_env(tmp_path, SIM_LOCALIZATION='cartographer', ISF_SHIM_DRYRUN=1),
                   timeout=20, check=True)
    log = _log(tmp_path)
    assert 'BLOCKED (ISF_CARTO_RELOC_LAUNCH 없음)' in log and 'DRYRUN' not in log


def test_cartographer_relaunch_command(tmp_path):
    subprocess.run([GT, '-e', RELOC], env=_env(tmp_path, SIM_LOCALIZATION='cartographer', ISF_SHIM_DRYRUN=1,
                                               ISF_CARTO_RELOC_LAUNCH='/ws/harness/launch/isaac_carto_loc.launch.py',
                                               ISF_CARTO_RELOC_ARGS='pbstream:=/m/g.pbstream'),
                   timeout=20, check=True)
    log = _log(tmp_path)
    assert ('DRYRUN title= cmd=ros2 launch /ws/harness/launch/isaac_carto_loc.launch.py use_init_pose:=true '
            'init_x:=1.500000 init_y:=-2.000000 init_yaw:=0.785398 use_sim_time:=true pbstream:=/m/g.pbstream') in log
    assert 'mobile_robot_bringup' not in log.split('DRYRUN')[1]     # 필드 launch 는 쓰지 않는다


def test_truth_mode_ignored(tmp_path):
    subprocess.run([GT, '-e', RELOC], env=_env(tmp_path, SIM_LOCALIZATION='truth'), timeout=20, check=True)
    assert 'IGNORED' in _log(tmp_path)


def test_bash_c_form_and_unknown_mode(tmp_path):
    subprocess.run([GT, '--', 'bash', '-c', RELOC + '; exec bash'],
                   env=_env(tmp_path, SIM_LOCALIZATION='slam', ISF_SHIM_DRYRUN=1), timeout=20, check=True)
    assert 'BLOCKED (알 수 없는 SIM_LOCALIZATION=slam)' in _log(tmp_path)


def test_real_spawn_records_pid(tmp_path):
    """DRYRUN 없이: 가짜 ros2 (인자를 파일에 쓰고 끝)로 실제 setsid 실행·pid 기록을 확인."""
    fake = tmp_path / 'bin'
    fake.mkdir()
    out = tmp_path / 'ros2_args.txt'
    (fake / 'ros2').write_text('#!/bin/sh\necho "$@" > %s\n' % out)
    (fake / 'ros2').chmod(0o755)
    env = _env(tmp_path, PATH=str(fake) + ':' + os.environ['PATH'])
    subprocess.run([GT, '-e', RELOC], env=env, timeout=20, check=True)
    for _ in range(100):
        if out.exists():
            break
        time.sleep(0.05)
    args = out.read_text()
    assert args.startswith('topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped')
    pids = (tmp_path / 'winros_shim_d185.pids').read_text().split()
    assert len(pids) == 1 and 'SPAWN pid=%s' % pids[0] in _log(tmp_path)


def test_sudo_shim(tmp_path):
    r = subprocess.run([SUDO, '-S', 'reboot'], env=_env(tmp_path, ROS_DOMAIN_ID='186'), capture_output=True,
                       timeout=10)
    assert r.returncode == 1 and 'BLOCKED sudo -S reboot' in _log(tmp_path, '186')


# ------------------------------------------------------------------ kill_cartographer.sh
@pytest.fixture
def fake_carto(tmp_path):
    exe_dir = tmp_path / 'lib' / 'cartographer_ros'
    exe_dir.mkdir(parents=True)
    exe = exe_dir / 'cartographer_node'
    shutil.copy('/bin/sleep', exe)
    procs = []

    def start(domain, run):
        e = {'PATH': os.environ['PATH'], 'ROS_DOMAIN_ID': str(domain), 'ISF_RUN': str(run)}
        p = subprocess.Popen([str(exe), '60'], env=e)
        procs.append(p)
        return p
    yield start
    for p in procs:             # 시험이 띄운 것만 정리
        if p.poll() is None:
            p.kill()
        p.wait(timeout=5)


def _wait_dead(p, t=6.0):
    end = time.monotonic() + t
    while time.monotonic() < end:
        if p.poll() is not None:
            return True
        time.sleep(0.05)
    return False


def test_kill_only_this_run_and_domain(tmp_path, fake_carto):
    run_x, run_y = tmp_path / 'runX', tmp_path / 'runY'
    a = fake_carto(185, run_x)          # 대상
    b = fake_carto(186, run_x)          # 다른 로봇 (도메인 다름)
    c = fake_carto(185, run_y)          # 다른 판
    time.sleep(0.3)
    env = _env(run_x, SIM_LOCALIZATION='cartographer', ISF_CARTO_RELOC_LAUNCH='/x.launch.py')
    r = subprocess.run(['sh', KILL], env=env, capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    assert 'Stopping ROS 2 node: /cartographer_node (pids: %d,' % a.pid in r.stdout
    assert _wait_dead(a)
    assert b.poll() is None and c.poll() is None


def test_kill_refused_without_relaunch_or_run(tmp_path, fake_carto):
    run_x = tmp_path / 'runX'
    a = fake_carto(185, run_x)
    time.sleep(0.3)
    r = subprocess.run(['sh', KILL], env=_env(run_x, SIM_LOCALIZATION='cartographer'),
                       capture_output=True, text=True, timeout=20)
    assert 'ISF_CARTO_RELOC_LAUNCH 없음' in r.stdout and a.poll() is None
    env = _env(run_x, SIM_LOCALIZATION='cartographer', ISF_CARTO_RELOC_LAUNCH='/x')
    env.pop('ISF_RUN')
    r = subprocess.run(['sh', KILL], env=env, capture_output=True, text=True, timeout=20)
    assert 'ISF_RUN 미설정' in r.stdout and a.poll() is None
    env = _env(run_x)
    env.pop('ROS_DOMAIN_ID')
    r = subprocess.run(['sh', KILL], env=env, capture_output=True, text=True, timeout=20)
    assert 'ROS_DOMAIN_ID 미설정' in r.stdout and a.poll() is None


def test_kill_amcl_mode_noop(tmp_path):
    r = subprocess.run(['sh', KILL], env=_env(tmp_path / 'runZ'), capture_output=True, text=True, timeout=20)
    assert r.returncode == 0 and 'is not running' in r.stdout


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
