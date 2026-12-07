#!/usr/bin/env python3
# [10-06 사용자 D26 (D)] fleet_decision_node 결함 2건 수정 단위 시험 — sim·ROS spin 없음.
#   NEW = amhs fleet_decision_node.py (D26-D 반영, 10-06 16:05), OLD = fleet_decision_node_bk261006g.py (반영 전 b76892e5)
#   OLD = amhs fleet_decision_node.py (b76892e5, 지금 sim 이 돌리는 것)
#   yaml = amhs config/fleet_decision.yaml (양쪽 같음)
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_dfix.py   (ROS 환경 source 필요: rclpy·robot_interfaces·nav2_msgs import)
#   방식은 test_d23_p7.py 와 같다: 노드 메서드를 가짜 self(Fake) 에 붙여 실제 코드 경로로 부른다.
#   (a) D-1 : 이전 TYPE_12(마지막 goal 점유) 의 _v2_last_goal_report·_v2_goal_occ_wait 가 immobile(TYPE_11)·manual(TYPE_1)·
#             대상 없음(target 0)·v1 트리 결정에 남지 않는다 → 시한 뒤 "STOP (last goal occupied)" 없음 (OLD 는 STOP).
#   (b) D-1 : 정상 TYPE_12 마지막 goal 경로는 그대로 (플래그 True, 시한 뒤 STOP 1회).
#   (c) D-2 : Nav2 goal 이 없는 상태(READY·IDLE·SUCCEEDED·CANCELED·FAILED) 에서 STOP 을 내면 정지 완료 대기를 걸지 않는다
#             (STOP 발행은 그대로, watchdog '통지 유실 의심' 없음). goal 이 있는 상태(DRIVING·PAUSED 등) 는 예전과 같이 건다.
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import ast, hashlib, importlib.util, math, sys, types
import yaml
from rclpy.time import Time
from rclpy.duration import Duration

sys.dont_write_bytecode = True        # amhs 아래에 __pycache__ 를 만들지 않는다
AMHS = _SP.AMHS + '/software/'
A = AMHS + 'multi_agent_behavior/multi_agent_behavior/'
C = AMHS + 'multi_agent_behavior/config/'
STAGED = _SP.VERIFY + '/staged_1006/'
NEW_P, OLD_P = A + 'fleet_decision_node.py', A + 'fleet_decision_node_bk261006g.py'   # [10-06 16:05] D 를 amhs 에 반영한 뒤: NEW = amhs, OLD = 반영 전 (b76892e5)
YML = C + 'fleet_decision.yaml'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(NEW_P, 'fd_new')
OLD = load(OLD_P, 'fd_old')
MST = NEW.MovingStopType


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


def node_params(src_path, yaml_path):
    """test_d23_p7.node_params 와 같다: 소스 declare_parameter 기본값 + yaml → `self.X = conv(gp("name"))` 대응대로."""
    tree = ast.parse(open(src_path, encoding='utf-8').read())
    defaults, attr_of = {}, {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'declare_parameter' \
                and len(n.args) >= 2 and isinstance(n.args[0], ast.Constant):
            try:
                defaults[n.args[0].value] = ast.literal_eval(n.args[1])
            except Exception:
                pass
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Attribute) \
                and isinstance(n.targets[0].value, ast.Name) and n.targets[0].value.id == 'self':
            conv = None
            v = n.value
            if isinstance(v, ast.Call) and isinstance(v.func, ast.Name) and v.func.id in ('float', 'int', 'bool', 'str'):
                conv = v.func.id
            for c in ast.walk(v):
                if isinstance(c, ast.Call) and c.args and isinstance(c.args[0], ast.Constant) and isinstance(c.args[0].value, str) \
                        and ((isinstance(c.func, ast.Name) and c.func.id == 'gp')
                             or (isinstance(c.func, ast.Attribute) and c.func.attr == 'get_parameter')):
                    attr_of[c.args[0].value] = (n.targets[0].attr, conv)
                    break
    y = yaml.safe_load(open(yaml_path))
    y = y[list(y)[0]]['ros__parameters']
    out = {}
    for pname, (attr, conv) in attr_of.items():
        if pname in y:
            val = y[pname]
        elif pname in defaults:
            val = defaults[pname]
        else:
            continue
        if conv in ('float', 'int', 'bool') and val is not None and not isinstance(val, (list, dict)):
            val = {'float': float, 'int': int, 'bool': bool}[conv](val)
        out[attr] = val
    for k, p in (('_immobile_phases', 'immobile_agent_phases'), ('_yielding_phases', 'yielding_phases'),
                 ('_working_phases', 'working_phases')):          # 노드는 set(int(v) for v in ...) 로 만든다
        val = y.get(p, defaults.get(p))
        if val is not None:
            out[k] = set(int(v) for v in val)
    return out


P_NEW = node_params(NEW_P, YML)
P_OLD = node_params(OLD_P, YML)
KEYS = ('goal_occupied_timeout_sec', 'wait_obstacle_sec', 'wait_detect_sec', 'nav_stop_complete_timeout', 'slow_wait_speed',
        'v2_enable', '_immobile_phases')
print('파라미터 NEW:', {k: P_NEW.get(k, '(없음)') for k in KEYS})
print('파라미터 OLD:', {k: P_OLD.get(k, '(없음)') for k in KEYS})


class Log:
    def __init__(self):
        self.msgs = []

    def __getattr__(self, n):
        if n in ('info', 'warn', 'warning', 'error', 'debug', 'fatal'):
            return lambda m, *a, **k: self.msgs.append((n, m))
        raise AttributeError(n)

    def has(self, lvl, sub):
        return any(l == lvl and sub in m for l, m in self.msgs)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m)


class Fake:
    """가짜 self. 인스턴스에 없는 이름은 노드 클래스에서 찾아 bind 한다 (test_d23_p7.py 와 같은 방식)."""

    def __init__(self, cls, params, **kw):
        object.__setattr__(self, '_cls', cls)
        self.t_ns = 1000 * 10**9
        self.pose = (0.0, 0.0, 0.0)
        self.log = Log()
        self.states = []
        self.my_id = 1
        self.__dict__.update(params)
        self.__dict__.update(kw)

    def __getattr__(self, n):
        a = getattr(self._cls, n)               # 없으면 AttributeError → 스텁 누락을 바로 드러낸다
        return types.MethodType(a, self) if isinstance(a, types.FunctionType) else a

    def get_clock(self):
        f = self
        return types.SimpleNamespace(now=lambda: Time(nanoseconds=f.t_ns))

    def get_logger(self):
        return self.log

    def _own_pose(self):
        return self.pose

    def _publish_state(self, s, *a, **k):
        self.states.append(s)

    def now(self):
        return Time(nanoseconds=self.t_ns)

    def adv(self, dt):
        self.t_ns += int(dt * 1e9)


RES = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'} {name}{'  — ' + detail if detail else ''}")


def NS(**k):
    return types.SimpleNamespace(**k)


def agent(mid, x, y, phase, mode='auto'):
    pose = NS(pose=NS(position=NS(x=x, y=y, z=0.0), orientation=NS(x=0.0, y=0.0, z=math.sin(math.pi / 2), w=math.cos(math.pi / 2))))
    return NS(machine_id=mid, mode=mode, status=NS(phase=phase), current_pose=pose, truncated_path=NS(poses=[]),
              reroute=False, cross_agent_id=0)


def fake(mod, P, status, **kw):
    f = Fake(node_cls(mod), P,
             current_robot_status=status, operator_priority=True, v2_enable=True, simple_mode=False, _nav_paused=False,
             _docking=False, nav_stop_complete_=True, _nav_stop_wait_start=None, pub_cmd_stop=Pub(), pub_cmd_pause=Pub(),
             pub_cmd_resume=Pub(), pub_speed_ctrl=Pub(),
             latest_agent_target_id=2, latest_agent_collision_xy=(2.6, 0.0),
             latest_agent_goal_occupied=False, latest_agent_last_goal_occupied=False,
             _v2_last_goal_report=False, _v2_goal_occ_wait=False, _v2_target_moving=False, _v2_mutual_applied=False,
             _v2_pending_mode='pause', _v2_pending_timeout=None, _v2_reason='', _v2_mode='pause', _v2_pause_since=None,
             _v2_prio_reeval_t=None, _agent_pause_since={}, _agent_hist={}, _cached_agents={}, _locked_target_id=None,
             current_agent_command=NEW.MovingCommand.WAIT, current_agent_stop_type=MST.TYPE_NONE,
             agent_pause_timeout_sec=0.0, _agent_pause_start_time=None, _agent_clear_start_time=None,
             is_processing_agent_pause=False, _backup_state='idle', _backup_started_at=None, _yield_active=False,
             _backoff_done_for=None, _speed_limited=False,
             _agent_last_release_t=None, _agent_last_elapsed=0.0, _agent_replan_retry=0, _agent_last_target_id=None,
             _static_last_release_t=None, _static_last_elapsed=0.0, _static_replan_retry=0)
    f.__dict__.update(kw)
    return f


def put_agent(f, a):
    """정지한 상대: 2 s 동안 같은 자리 이력 → _agent_speed 0 (moving 아님)."""
    t = f.now().nanoseconds * 1e-9
    p = a.current_pose.pose.position
    f._agent_hist[int(a.machine_id)] = [(t - 2.0 + 0.2 * k, p.x, p.y) for k in range(11)]
    f._cached_agents[int(a.machine_id)] = a


def lock(f, st, timeout):
    """Phase 0 가 하는 고정 (check_collision_agent 1990-2010 대응): 대상·타입·시한·시작 시각."""
    f._locked_target_id = 2
    f.current_agent_stop_type = st
    f.agent_pause_timeout_sec = float(timeout)
    f.is_processing_agent_pause = True
    f._agent_pause_start_time = f.now()


def stops(f):
    return [int(m.data) for m in f.pub_cmd_stop.sent]


def last_goal_stop_states(f):
    return [s for s in f.states if s.startswith('STOP (last goal occupied')]


# ======================================================================== (a) D-1 stale 플래그
print('\n=== (a) D-1: 이전 TYPE_12(마지막 goal) 플래그가 다음 결정에 남지 않는다')


def d1_stale(mod, P, second):
    """READY 로봇: 마지막 goal 을 정지 상대가 점유 (TYPE_12) → 상대가 다른 결정 대상으로 바뀜 → 그 결정의 시한 뒤 tick."""
    f = fake(mod, P, 'READY', latest_agent_goal_occupied=True, latest_agent_last_goal_occupied=True)
    a12 = agent(2, 2.6, 0.0, phase=4)                                   # 4 ARRIVED (immobile 아님) 정지
    put_agent(f, a12)
    cmd, st = f._cls._decide_v2(f, a12, f.latest_agent_collision_xy)
    first = (st, f._v2_last_goal_report, f._v2_goal_occ_wait)
    if second == 'immobile':                                           # relay 가 미주행 READY 를 phase 0 (INIT) 로 보낸 경우
        a2 = agent(2, 2.6, 0.0, phase=0)
        put_agent(f, a2)
        cmd, st = f._cls._decide_v2(f, a2, f.latest_agent_collision_xy)
    elif second == 'manual':
        a2 = agent(2, 2.6, 0.0, phase=4, mode='manual')
        put_agent(f, a2)
        cmd, st = f._cls._decide_v2(f, a2, f.latest_agent_collision_xy)
    elif second == 'target0':                                          # validator 가 target_id 0 을 보낸 경우 (재평가 경로)
        f.latest_agent_target_id = 0
        cmd, st = f._cls._decide_for_current_target(f)
    elif second == 'v1':                                               # simple_mode → v1 트리 (v2 결정 안 탐)
        f.simple_mode = True
        cmd, st = f._cls._decide_obstacle_action(f, 2, f.latest_agent_collision_xy)
        f.simple_mode = False
    flags = (f._v2_last_goal_report, f._v2_goal_occ_wait)
    timeout = f._v2_pending_timeout if second in ('immobile', 'manual') else P['wait_obstacle_sec']
    lock(f, st, timeout)
    f.adv(timeout + 0.5)
    r = f._cls._v2_phase1_tick(f, f.now())
    return dict(first=first, st=st, flags=flags, stops=stops(f), states=last_goal_stop_states(f), tick=r,
                errs=[m for l, m in f.log.msgs if l == 'error'])


for second, exp_st in (('immobile', MST.TYPE_11), ('manual', MST.TYPE_1), ('target0', MST.TYPE_11), ('v1', MST.TYPE_4)):
    n, o = d1_stale(NEW, P_NEW, second), d1_stale(OLD, P_OLD, second)
    ok = (n['first'] == (MST.TYPE_12, True, True) and o['first'] == (MST.TYPE_12, True, True)
          and n['st'] == exp_st and o['st'] == exp_st
          and n['flags'] == (False, False) and n['stops'] == [] and n['states'] == []
          and o['flags'] == (True, True) and o['stops'] == [1] and len(o['states']) == 1)
    check(f"(a) TYPE_12(last goal) → {second} {exp_st.name}: NEW 플래그 {n['flags']} STOP {n['stops']} / "
          f"OLD 플래그 {o['flags']} STOP {o['stops']}", ok,
          f"NEW first {n['first']} st {n['st'].name} | OLD st {o['st'].name} states {o['states']}")

# immobile 결정 뒤 OLD 의 stale _v2_goal_occ_wait 는 goal_occ_stalled 후진까지 열어 둔다 — NEW 는 False 라 조건 자체가 서지 않는다
n, o = d1_stale(NEW, P_NEW, 'immobile'), d1_stale(OLD, P_OLD, 'immobile')
check('(a) immobile 결정 뒤 _v2_goal_occ_wait: NEW False / OLD True (S17 goal_occ_stalled 후진 조건의 입력)',
      n['flags'][1] is False and o['flags'][1] is True)

# ======================================================================== (b) D-1 정상 경로 불변
print('\n=== (b) D-1: 정상 TYPE_12 마지막 goal 경로는 그대로')


def d1_normal(mod, P, status, last=True):
    f = fake(mod, P, status, latest_agent_goal_occupied=True, latest_agent_last_goal_occupied=last)
    a = agent(2, 2.6, 0.0, phase=4)
    put_agent(f, a)
    cmd, st = f._cls._decide_v2(f, a, f.latest_agent_collision_xy)
    res = dict(st=st, cmd=cmd, flags=(f._v2_last_goal_report, f._v2_goal_occ_wait), to=f._v2_pending_timeout,
               mode=f._v2_pending_mode)
    lock(f, st, f._v2_pending_timeout)
    f.adv(f._v2_pending_timeout - 1.0)
    r_before = f._cls._v2_phase1_tick(f, f.now())
    n_before = len(stops(f))
    f.adv(1.5)
    r_after = f._cls._v2_phase1_tick(f, f.now())
    res.update(before=n_before, stops=stops(f), states=last_goal_stop_states(f), r_after=r_after,
               report_after=f._v2_last_goal_report, sm=f.is_processing_agent_pause,
               nsc=f.nav_stop_complete_, wst=f._nav_stop_wait_start, t=f.now())
    return res


for status in ('READY', 'DRIVING'):
    n, o = d1_normal(NEW, P_NEW, status), d1_normal(OLD, P_OLD, status)
    same = all(n[k] == o[k] for k in ('st', 'cmd', 'flags', 'to', 'mode', 'before', 'stops', 'states', 'r_after',
                                      'report_after', 'sm'))
    check(f"(b) {status}: TYPE_12 last goal → 플래그 {n['flags']} 시한 {n['to']:.0f}s, 시한 전 STOP {n['before']}, 뒤 STOP {n['stops']} "
          f"— NEW == OLD", same and n['st'] == MST.TYPE_12 and n['flags'] == (True, True) and n['before'] == 0
          and n['stops'] == [1] and len(n['states']) == 1 and n['sm'] is False and n['report_after'] is False
          and n['to'] == P_NEW['goal_occupied_timeout_sec'],
          '' if same else f"NEW {n} | OLD {o}")

n, o = d1_normal(NEW, P_NEW, 'READY', last=False), d1_normal(OLD, P_OLD, 'READY', last=False)
check('(b) 중간 goal 점유 TYPE_12: 플래그 (False, True) · STOP 없음 — NEW == OLD',
      n['flags'] == o['flags'] == (False, True) and n['stops'] == o['stops'] == [] and n['st'] == o['st'] == MST.TYPE_12,
      f"NEW {n['flags']} {n['stops']} | OLD {o['flags']} {o['stops']}")

# ======================================================================== (c) D-2 STOP 뒤 정지 완료 대기
print('\n=== (c) D-2: Nav2 goal 없는 상태의 STOP 은 정지 완료 대기를 걸지 않는다')


def d2(mod, P, status):
    """READY 등에서 마지막 goal 시한 STOP → nav_stop_complete_ / watchdog 를 본다."""
    r = d1_normal(mod, P, status)
    f = fake(mod, P, status, nav_stop_complete_=r['nsc'], _nav_stop_wait_start=r['wst'])
    f.t_ns = r['t'].nanoseconds
    armed = (f.nav_stop_complete_ is False and f._nav_stop_wait_start == r['t'])
    f.adv(P['nav_stop_complete_timeout'] + 0.5)
    f._cls._check_nav_stop_watchdog(f, f.now())
    wd = f.log.has('error', '통지 유실 의심')
    return dict(stops=r['stops'], armed=armed, nsc=r['nsc'], wd=wd)


for status, exp_arm_new in (('READY', False), ('IDLE', False), ('SUCCEEDED', False), ('CANCELED', False), ('FAILED', False),
                            ('RECEIVED_GOAL', True), ('PLANNING', True), ('DRIVING', True), ('PAUSED', True),
                            ('RECOVERY_RUNNING', True)):
    n, o = d2(NEW, P_NEW, status), d2(OLD, P_OLD, status)
    ok = (n['stops'] == [1] and o['stops'] == [1] and n['armed'] == exp_arm_new and o['armed'] is True
          and n['wd'] == exp_arm_new and o['wd'] is True)
    check(f"(c) {status}: STOP 발행 NEW {n['stops']} / OLD {o['stops']}, 대기 무장 NEW {n['armed']} (기대 {exp_arm_new}) / "
          f"OLD {o['armed']}, watchdog '통지 유실' NEW {n['wd']} / OLD {o['wd']}", ok)

# 로그: READY 에서 대기를 건너뛴 이유를 남긴다
f = fake(NEW, P_NEW, 'READY')
f._cls._arm_nav_stop_wait(f, f.now(), 'unit')
check('(c) READY 건너뜀 로그 (warn, 이유 포함)', f.log.has('warn', '/nav_stop_complete 를 내지 않는다')
      and f.nav_stop_complete_ is True and f._nav_stop_wait_start is None, str(f.log.msgs))
f = fake(NEW, P_NEW, 'DRIVING')
f._cls._arm_nav_stop_wait(f, f.now(), 'unit')
check('(c) DRIVING 무장: nav_stop_complete_ False, 시작 시각 = now, 로그 없음',
      f.nav_stop_complete_ is False and f._nav_stop_wait_start == f.now() and not f.log.msgs)


# no-progress STOP (DRIVING 계열에서만 도는 경로) — NEW 도 예전처럼 무장
def np_case(mod, P):
    f = fake(mod, P, 'DRIVING', _np_anchor=(0.0, 0.0), no_progress_report_sec=max(P.get('no_progress_report_sec', 60.0), 1.0),
             no_progress_dist=max(P.get('no_progress_dist', 0.3), 0.1), is_processing_replan_pause=False, _pause_start_time=None)
    f._np_anchor_t = f.now()
    f.adv(f.no_progress_report_sec + 1.0)
    f._cls._check_no_progress(f)
    return stops(f), f.nav_stop_complete_, f._nav_stop_wait_start == f.now()


n, o = np_case(NEW, P_NEW), np_case(OLD, P_OLD)
check(f'(c) no-progress STOP (DRIVING): NEW {n} == OLD {o}', n == o == ([1], False, True))

# 정적 검사: STOP 뒤 '대기 무장' 은 helper 한 곳에서만 한다 (nav_stop_complete_ = False 상수 대입 1 곳, 그 함수 안)
src = open(NEW_P, encoding='utf-8').read()
tree = ast.parse(src)
sites = []
for fn in ast.walk(tree):
    if isinstance(fn, ast.FunctionDef):
        for c in ast.walk(fn):
            if isinstance(c, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr == 'nav_stop_complete_' for t in c.targets) \
                    and isinstance(c.value, ast.Constant) and c.value.value is False:
                sites.append(fn.name)
helper_calls = src.count('self._arm_nav_stop_wait(now,')
check(f"(c) NEW 의 'nav_stop_complete_ = False' 대입 위치 {sites} (helper 1곳), helper 호출 {helper_calls} 곳 (STOP 무장 5곳)",
      sites == ['_arm_nav_stop_wait'] and helper_calls == 5)
n_stop_new, n_stop_old = src.count('pub_cmd_stop.publish('), open(OLD_P, encoding='utf-8').read().count('pub_cmd_stop.publish(')
check(f'(c) STOP 발행 지점 수 불변: NEW {n_stop_new} / OLD {n_stop_old}', n_stop_new == n_stop_old)
# Phase 0 대상 없음(target 0) 분기도 플래그를 지운다 (check_collision_agent 안이라 정적 확인)
seg = src[src.index('if self.latest_agent_target_id == 0:\n                \n'):]       # Phase 0 의 분기 (빈 줄이 붙은 쪽)
seg = seg[:seg.index('[Phase 0] target_id is 0')]
check('(a) Phase 0 target_id 0 분기에 플래그 초기화 있음 (정적)',
      'self._v2_last_goal_report = False' in seg and 'self._v2_goal_occ_wait = False' in seg)

# ========================================================================
print()
print('md5 NEW', hashlib.md5(open(NEW_P, 'rb').read()).hexdigest()[:8], 'OLD', hashlib.md5(open(OLD_P, 'rb').read()).hexdigest()[:8])
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
