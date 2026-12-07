"""[isaac_fleet_ws] 다중 로봇 하네스 값 해석 (ROS 의존 없음).

prev_sim 원본은 로봇 1대 고정(도메인 환경변수 하나, winros 5001-5003, 127.0.0.1 + netredirect)이다.
우리 하네스는 robots.json(harness/multi/gen_robot_cfg.py 출력)으로 로봇마다
  domain = 150 + i, winros 포트 base_port = 6101 + 10 i (+0 ONLINE, +1 GENERAL, +2 STCON, +3 TCP),
  robot_ip 10.250.0.15 (호스트 netns, winros_bridge 가 INADDR_ANY:포트 에 bind),
  server_ip 10.250.0.14 (netns isfleet, 관제 = fleet_relay_server.py)
를 쓴다. 이 모듈은 그 값을 한 곳에서 풀어 준다(sim_monitor, fake_windows_client 가 사용).
"""
import json
import os

# 하네스·이 작업에서 허용한 도메인 범위 (프로젝트 메모 / CAD_PLAN 6장, 비공개)
DOMAIN_MIN = 150
DOMAIN_MAX = 199
DEFAULT_BASE_DOMAIN = 150
DEFAULT_BASE_PORT = 6101
PORT_STRIDE = 10
DEFAULT_ROBOT_IP = '10.250.0.15'
DEFAULT_SERVER_IP = '10.250.0.14'

# winros 채널 (prev_sim winros_proto 의 5001/5002/5003/5004 → base + 0..3)
CHANNEL_OFFSET = {5001: 0, 5002: 1, 5003: 2, 5004: 3}


class FleetError(ValueError):
    pass


def check_domain(domain):
    d = int(domain)
    if not DOMAIN_MIN <= d <= DOMAIN_MAX:
        raise FleetError('ROS_DOMAIN_ID %d 는 허용 범위 %d-%d 밖' % (d, DOMAIN_MIN, DOMAIN_MAX))
    return d


def load_robots(run_or_json):
    """판 폴더(그 안의 robots.json) 또는 robots.json 경로 → dict."""
    p = run_or_json
    if os.path.isdir(p):
        p = os.path.join(p, 'robots.json')
    with open(p) as f:
        cfg = json.load(f)
    if 'robots' not in cfg:
        raise FleetError('robots.json 형식 아님: %s' % p)
    return cfg


def robot_entry(cfg, robot):
    """robot = 'r2' | '2' | 2 (mid) → robots.json 의 그 항목 + robot_ip/server_ip."""
    key = str(robot)
    mid = key[1:] if key.startswith('r') else key
    for r in cfg['robots']:
        if r.get('name') == key or str(r.get('mid')) == mid:
            out = dict(r)
            out.setdefault('robot_ip', cfg.get('robot_ip', DEFAULT_ROBOT_IP))
            out.setdefault('server_ip', cfg.get('server_ip', DEFAULT_SERVER_IP))
            out.setdefault('name', 'r%s' % r['mid'])
            return out
    raise FleetError('robots.json 에 %r 없음 (있는 것: %s)' % (
        robot, ', '.join(str(r.get('name')) for r in cfg['robots'])))


def default_entry(index=0, base_domain=DEFAULT_BASE_DOMAIN, base_port=DEFAULT_BASE_PORT):
    """robots.json 이 없을 때 하네스 규칙(i 번째 로봇 = mid i+1)으로 만든 항목."""
    return {'mid': index + 1, 'name': 'r%d' % (index + 1), 'domain': base_domain + index,
            'base_port': base_port + PORT_STRIDE * index,
            'robot_ip': DEFAULT_ROBOT_IP, 'server_ip': DEFAULT_SERVER_IP}


def channel_port(base_port, field_port):
    """prev_sim/필드 채널 포트(5001..5004) → 이 로봇의 실제 포트."""
    if field_port not in CHANNEL_OFFSET:
        raise FleetError('알 수 없는 winros 채널 %r' % field_port)
    return int(base_port) + CHANNEL_OFFSET[field_port]


def gt_topic(robot_name):
    """Isaac run_fleet.py 참값 자세 토픽 (tf2_msgs/TFMessage, child_frame_id = robot_name, world = map(grid34))."""
    return '/model/%s/pose' % robot_name
