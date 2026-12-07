#!/usr/bin/env python3
# [10-07 Q42] 사용자 결정 "비켜 준 로봇은 최대 30sec 기다려 주는게 맞는거 같아." 단위 시험 — sim·ROS spin 없음.
#   NEW = staged_1006/AB5/fleet_decision_node.py + staged_1006/AB5/fleet_decision_ab_on.yaml (yield_hold_enable true)
#   OFF = NEW 노드 + 같은 yaml 에서 yield_hold_enable 만 false (= 코드 기본)
#   OLD = staged_1006/AB4/fleet_decision_node.py (cb6443e4) + staged_1006/AB4/fleet_decision_ab_on.yaml
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_q42.py   (ROS 환경 source 필요)
#   방식은 test_d26_q37.py / test_d26_ab3.py 와 같다 (가짜 self 에 노드 메서드를 붙여 실제 코드 경로로 부른다). 도우미는 그 파일에서 복사.
#   /controller_pause_flag 는 pause·resume 이 같은 토픽이라 두 발행자를 한 기록 (TOPIC) 에 모아 마지막 값 (True = pause) 을 본다.
#   (H1) 밀어내기 끝 → 우선 로봇 1.0 m 이동에 해제  (H2) 30 s 시한  (H3) 새 명령·명령 끝·같은 goal 내부 출발
#   (H4) 우선이 아닌 이웃·범위 밖·마주 보지 않음 → 유지 안 함  (H5) A 가 맡은 쌍 → 그대로  (H6) 꺼짐 == AB4 (동작·AST)
#   (H7) 관제 pause·IDLE → 움직임 만들지 않음  (H8) 유지가 움직임을 만들지 않음  (H9) 다른 후퇴 규칙 (unwedge·standoff·순환·TYPE_9)
#   (H10) sim ③ d38 on1 재현 자세  (H11) 파라미터·severity trap
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import ast, collections, hashlib, importlib.util, math, sys, types
import yaml
from rclpy.time import Time
from rclpy.duration import Duration

sys.dont_write_bytecode = True
AMHS = _SP.AMHS + '/software/'
STAGED = _SP.VERIFY + '/staged_1006/'
NEW_P = STAGED + 'AB5/fleet_decision_node.py'
OLD_P = STAGED + 'AB4/fleet_decision_node.py'
NEW_Y = STAGED + 'AB5/fleet_decision_ab_on.yaml'
OLD_Y = STAGED + 'AB4/fleet_decision_ab_on.yaml'
DEF_Y = AMHS + 'multi_agent_behavior/config/fleet_decision.yaml'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


def node_params(src_path, yaml_path):
    """test_d26_dfix.node_params 와 같다 (phase 집합 포함)."""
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
                 ('_working_phases', 'working_phases')):
        val = y.get(p, defaults.get(p))
        if val is not None:
            out[k] = set(int(v) for v in val)
    return out


NEW = load(NEW_P, 'fd_new')
OLD = load(OLD_P, 'fd_old')
MST = NEW.MovingStopType
P_NEW = node_params(NEW_P, NEW_Y)
P_OFF = dict(P_NEW, yield_hold_enable=False)
P_OLD = node_params(OLD_P, OLD_Y)
P_DEF = node_params(NEW_P, DEF_Y)
KEYS = ('yield_hold_enable', 'yield_hold_sec', 'yield_hold_pass_m', 'yield_hold_near_m', 'cycle_front_deg', 'cycle_swap_gate_enable',
        'push_yield_enable', 'yield_bt_enable', 'unwedge_enable', 'standoff_enable', 'dynamic_priority_enable')
print('파라미터 NEW:', {k: P_NEW.get(k, '(없음)') for k in KEYS})
print('파라미터 DEF:', {k: P_DEF.get(k, '(없음)') for k in KEYS[:4]})


class Log:
    def __init__(self):
        self.msgs = []

    def __getattr__(self, n):
        if n in ('info', 'warn', 'warning', 'error', 'debug', 'fatal'):
            return lambda m, *a, **k: self.msgs.append((n, m))
        raise AttributeError(n)

    def has(self, lvl, sub):
        return any(l == lvl and sub in m for l, m in self.msgs)

    def any(self, sub):
        return any(sub in m for _, m in self.msgs)

    def count(self, sub):
        return sum(1 for _, m in self.msgs if sub in m)


class Pub:
    def __init__(self, sink=None):
        self.sent = [] if sink is None else sink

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
        a = getattr(self._cls, n)
        return types.MethodType(a, self) if isinstance(a, types.FunctionType) else a

    def get_clock(self):
        f = self
        return types.SimpleNamespace(now=lambda: Time(nanoseconds=f.t_ns))

    def get_logger(self):
        return self.log

    def get_parameter(self, n):
        return types.SimpleNamespace(value={'yield_default_controller': 'FollowPath',
                                            'yield_reverse_controller': 'ReverseFollowPath'}.get(n, n))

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


def sec(t):
    return t.nanoseconds * 1e-9


def agent(mid, x, y, yaw, phase=3, path=None, cross=0):
    pose = NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))))
    tp = NS(poses=[NS(pose=NS(position=NS(x=px, y=py, z=0.0))) for px, py in (path or [])])
    return NS(machine_id=mid, mode='auto', status=NS(phase=phase), current_pose=pose, truncated_path=tp, reroute=False,
              cross_agent_id=cross, current_twist=NS(linear=NS(x=0.0), angular=NS(z=0.0)), area_id=0, occupancy=False)


SWAP_STATE = dict(_swap_pair=None, _swap_anchor=None, _swap_partner_anchor=None, _swap_steps=0, _swap_step_active=False,
                  _swap_step_xy=None, _swap_gate_ctx=None, _swap_freeze_since=None, _swap_hold_since=None,
                  _swap_hold_partner=None, _swap_seen_t=None, _swap_retry_at=None, _swap_hold_goals=None,
                  _swap_first_xy={}, _swap_start_block_since=None, _swap_start_block_paused=False,
                  _swap_start_block_expired=False)


def status_fields():
    """test_d26_ab3.status_fields 와 같다 (robot_status_callback 실제 경로용)."""
    return dict(_ready_since=None, _last_end=None, _active_since=None, _recov_step=0, _recov_last=None, _recov_xy=None,
                _bt_errs=collections.deque(maxlen=64), _planner_override_until=None, pub_planner_sel=Pub(),
                _static_replan_retry=0, _agent_replan_retry=0, _static_last_release_t=None, _agent_last_release_t=None,
                _backoff_done_for=None, _unwedge_last=None, _unwedge_active=False, _unwedge_tries=0, _jx_escape_active=False,
                _jx_escape_last=None, _push_paused=False, _push_last_mid=None, _push_done={}, _standoff_active=False,
                _speed_limited=False, _pre_slow_active=False, _external_speed_ctrl=None, _last_speed_cmd=None,
                _jclear_limited=False, _jclear_last=None, _junction_clear_since=None, _jclear_cmd=None,
                _maneuver_goal_handle=None, _goal_occupied_false_start_time=None, _last_goal_occupied_false_start_time=None,
                static_is_goal_occupied_=False, static_is_last_goal_occupied_=False, _pause_start_time=None,
                _np_anchor=None, _np_anchor_t=None, _agent_clear_start_time=None, _agent_pause_start_time=None,
                _agent_last_elapsed=0.0, _static_last_elapsed=0.0, _agent_last_target_id=None)


def mk(mod, P, my_id=2, status='RECEIVED_GOAL', partner=(1, 3.3, 0.0, math.pi), pose=(0.0, 0.0, 0.0), gate=True, **kw):
    """나 (my_id) 는 pose, 우선 상대 partner=(id, x, y, yaw) 는 기본 (3.3, 0) 에서 나를 마주 본다 (sim ③ d38 후퇴 끝 거리).
    /controller_pause_flag 기록은 f.topic (pause=True / resume=False). gate=True 면 노드 __init__ 처럼 _yh_install_gate 를 부른다
    (yield_hold_enable 이 false 면 감싸지 않는다)."""
    cls = node_cls(mod)
    topic = []
    f = Fake(cls, P, my_id=my_id, current_robot_status=status, operator_priority=True, v2_enable=True, simple_mode=False,
             _nav_paused=False, _nav_pause_since=None, _docking=False, nav_stop_complete_=True, _nav_stop_wait_start=None,
             pub_cmd_stop=Pub(), pub_cmd_pause=Pub(topic), pub_cmd_resume=Pub(topic), pub_speed_ctrl=Pub(),
             pub_yield_goal=Pub(), pub_yield_flag=Pub(), pub_ctrl_sel=Pub(),
             _agent_hist={}, _agent_pause_since={}, _cached_agents={}, _agent_still={}, _agent_stop_since={},
             is_processing_agent_pause=False, _v2_mode='pause', _v2_goal_occ_wait=False, _v2_last_goal_report=False,
             _locked_target_id=None, current_agent_stop_type=MST.TYPE_NONE, agent_collision_status=False,
             latest_agent_target_id=0, is_processing_last_goal_occupied_pause=False, is_processing_goal_occupied_pause=False,
             is_processing_replan_pause=False,
             _backup_state='idle', _cycle_backoff_active=False, _cycle_backoff_static=False, _cycle_sig=None,
             _cycle_since=None, _cycle_done={}, _cycle_failed_sig=None, _cycle_gate_retry_at=None,
             _v2_pause_since=None, _man_kind='yield', _man_ctx=None, _man_gen=0, _yield_active=False,
             _yield_target=None, _yield_start_t=None, _yield_start_xy=None, _yield_cands=[], _yield_idx=0, _yield_tol=None,
             _yield_src='', _yield_bt_fail_t=None, _backup_goal_handle=None, _backup_started_at=None, _backup_fail_why='',
             _rear_block_at=None, _swap_vacater={}, _swap_goal_mem={}, _agent_seen_at={}, _maneuver=None, _revoke_note=None,
             _prev_goals=[(-5.0, 0.0, math.pi)], _own_hist=collections.deque(maxlen=200),
             _yh_since=None, _yh_mid=None, _yh_ref=None, _yh_goals=None, _yh_kind=None, _yh_assert_t=None,
             _yh_assert_st=None, _yh_swallowed=0, **status_fields())
    f.__dict__.update(SWAP_STATE)
    f.__dict__.update(kw)
    f.topic = topic
    f.pose = pose
    pid, px, py, pyaw = partner
    f.pid = pid
    f._cached_agents[pid] = agent(pid, px, py, pyaw)
    f._cached_agents[my_id] = agent(my_id, pose[0], pose[1], pose[2])
    refresh(f)
    if gate:
        if hasattr(f._cls, '_yh_install_gate'):
            f._cls._yh_install_gate(f)
    return f


def refresh(f):
    """이웃 자세 이력 = 지금 자리에 2 s 정지 (속도 0)."""
    t = sec(f.now())
    for mid, a in f._cached_agents.items():
        p = a.current_pose.pose.position
        f._agent_hist[int(mid)] = [(t - 2.0 + 0.2 * k, p.x, p.y) for k in range(11)]


def move(f, mid, dx, dy=0.0):
    p = f._cached_agents[mid].current_pose.pose.position
    p.x += dx; p.y += dy
    refresh(f)


def hold_tick(f, secs, dt=0.1):
    for _ in range(int(round(secs / dt))):
        f.adv(dt)
        f._cls._v2_yield_hold_tick(f)


def last(f):
    return f.topic[-1].data if f.topic else None


def flags(f):
    return [m.data for m in f.topic]


def st(f, s, dt=0.1):
    f.adv(dt)
    f._cls.robot_status_callback(f, NS(data=s))


def push_bt_done(f, mid=1):
    """밀어내기 (BT 곡선 후퇴) 가 목표에 닿음: _yield_finish(True) → 1 Hz _v2_push_tick 마무리."""
    f._push_paused = True; f._push_last_mid = mid; f._yield_active = True; f._backup_state = 'running'
    f._yield_target = (f.pose[0] - 0.3, f.pose[1], f.pose[2])
    f._cls._yield_finish(f, True, '0.08 m 이내 도달')
    f.adv(0.5)
    f._cls._v2_push_tick(f)


# ======================================================================== (H1) 밀어내기 → 우선 로봇 1.0 m 이동에 해제
print('\n=== (H1) 밀어내기 (우선 로봇 1) 끝 → 정지 유지 → 1.0 m 이동에 해제')
f = mk(NEW, P_NEW)
gated = isinstance(f.pub_cmd_resume, NEW._YieldHoldResumeGate)
push_bt_done(f)
check('(H1) 켬: resume 관문 설치, BT 후퇴 끝에 pause → 유지 시작 (상대 1, push), push 의 resume 은 보류 (토픽 마지막 = pause)',
      gated and f._yh_since is not None and f._yh_mid == 1 and f._yh_kind == 'push' and last(f) is True
      and False not in flags(f) and f._yh_swallowed >= 1 and '[V2 yield-hold] HOLD vs 1 (push)' in f.states
      and '[V2 push] RUN (after retreat)' in f.states and not f._push_paused, str(flags(f)))
f.current_robot_status = 'DRIVING'                         # BT 가 평소 경로로 돌아감 (sim on1 11.47)
n0 = len(f.topic)
hold_tick(f, 0.1)
check('(H1) 상태 DRIVING 으로 바뀌면 다음 tick 에 pause 다시 냄', len(f.topic) == n0 + 1 and last(f) is True
      and f.log.any('상태 DRIVING — pause 다시 냄'), str(flags(f)[n0:]))
f.current_robot_status = 'PAUSED'
n0 = len(f.topic)
hold_tick(f, 10.0)
move(f, 1, -0.9)
hold_tick(f, 1.0)
check('(H1) PAUSED 동안 발행 없음, 우선 로봇 0.9 m 이동 → 아직 유지', len(f.topic) == n0 and f._yh_since is not None)
move(f, 1, -0.1)
hold_tick(f, 0.1)
check('(H1) 우선 로봇 1.0 m 이동 → 해제 + resume 1회 (PAUSED·다른 대기 없음)',
      f._yh_since is None and flags(f)[n0:] == [False] and f.log.has('warn', '우선 로봇 1 가 1.00 m 움직임')
      and f.log.any('resume 발행') and any(s.startswith('[V2 yield-hold] HOLD end') for s in f.states), str(flags(f)[n0:]))
hold_tick(f, 5.0)
check('(H1) 해제 뒤 추가 발행 없음', flags(f)[n0:] == [False])
# 해제 뒤에는 resume 이 다시 통과한다
f.pub_cmd_resume.publish(NEW.Bool(data=False))
check('(H1) 해제 뒤 fleet resume 은 관문 통과', flags(f)[-1] is False and len(flags(f)) == n0 + 2)

# ======================================================================== (H2) 30 s 시한
print('\n=== (H2) 30 s 시한')
f = mk(NEW, P_NEW)
push_bt_done(f)
f.current_robot_status = 'PAUSED'
t_start = sec(f._yh_since)
n0 = len(f.topic)
hold_tick(f, 29.4)
mid_ok = f._yh_since is not None and len(f.topic) == n0
hold_tick(f, 0.2)
held = sec(f.now()) - t_start
check(f'(H2) 29.9 s 까지 유지, 30 s 에 해제 + resume (경과 {held:.1f}s)',
      mid_ok and f._yh_since is None and flags(f)[n0:] == [False] and f.log.any('최대 30s 경과') and 29.9 <= held <= 30.11,
      str(flags(f)[n0:]))
# 해제 시점에 다른 pause 대기가 남았으면 resume 없음 (그 대기가 푼다)
f = mk(NEW, P_NEW)
push_bt_done(f)
f.current_robot_status = 'PAUSED'
f.is_processing_last_goal_occupied_pause = True
n0 = len(f.topic)
hold_tick(f, 30.1)
check('(H2) 시한 해제 때 정적 goal 점유 대기가 남음 → resume 없음 (대기 규칙이 푼다)',
      f._yh_since is None and flags(f)[n0:] == [] and f.log.any('대기 True'), str(flags(f)[n0:]))
f = mk(NEW, P_NEW)
push_bt_done(f)
f.current_robot_status = 'PAUSED'
f.is_processing_agent_pause = True; f._v2_mode = 'slow'
n0 = len(f.topic)
hold_tick(f, 30.1)
check('(H2) 남은 agent 대기가 감속 (slow, pause 아님) 이면 resume 낸다 (안 내면 영영 pause)', flags(f)[n0:] == [False])

# ======================================================================== (H3) 새 명령·명령 끝·같은 goal 내부 출발
print('\n=== (H3) 새 명령 (D23) — 해제, 같은 goal 내부 출발 — 유지')
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
n0 = len(f.topic)
st(f, 'CANCELED')
check('(H3) 명령 끝 (PAUSED → CANCELED) → 해제, resume 없음', f._yh_since is None and flags(f)[n0:] == []
      and f.log.any('명령 끝 (PAUSED -> CANCELED)') and f.log.any('resume 없음 (새 명령·명령 끝)'), str(flags(f)[n0:]))
st(f, 'READY'); st(f, 'RECEIVED_GOAL')
check('(H3) 그 뒤 새 명령 출발은 막지 않는다 (유지 없음·pause 없음)', f._yh_since is None and True not in flags(f)[n0:])
# 같은 goal 의 READY → RECEIVED_GOAL (navigation_manager 대기 루프 출발) — 유지 계속, [V2 reset] resume 보류, 출발 뒤 pause
f = mk(NEW, P_NEW, status='READY')
f._push_paused = True; f._push_last_mid = 1; f._backup_state = 'succeeded'       # READY 직선 기동 (yield_bt 는 READY 에서 안 씀)
f._cls._v2_push_tick(f)
started_ready = f._yh_since is not None and f.topic == []                       # READY 에서는 pause 를 내지 않는다 (출발 때 지워짐)
f.is_processing_agent_pause = True; f._v2_mode = 'pause'; f._locked_target_id = 1  # 남은 대기 → [V2 reset] 이 resume 을 내려 한다
st(f, 'RECEIVED_GOAL')
kept = f._yh_since is not None and False not in flags(f) and f.log.any('같은 명령의 내부 출발') and f.log.any('[V2 reset]')
f.topic.append(NEW.Bool(data=False))                                            # BT InitSequence 의 false (관문 밖)
hold_tick(f, 0.1)
a1 = last(f)
f.current_robot_status = 'PLANNING'; hold_tick(f, 0.1); a2 = last(f)
f.topic.append(NEW.Bool(data=False))                                            # 첫 PauseBranch tick 의 래치 초기화를 흉내
f.current_robot_status = 'DRIVING'; hold_tick(f, 0.1); a3 = last(f)
check('(H3) READY 에서 시작 (pause 없음) → 같은 goal 내부 출발: 유지 계속, [V2 reset] resume 보류, '
      'RECEIVED_GOAL·PLANNING·DRIVING 마다 pause 다시 냄',
      started_ready and kept and a1 is True and a2 is True and a3 is True, f'{flags(f)}')
hold_tick(f, 0.5)
n1 = len(f.topic)
hold_tick(f, 0.6)
check('(H3) 같은 상태가 이어지면 1 s 마다만 다시 낸다', len(f.topic) == n1 + 1, f'{len(f.topic) - n1}')
# goal 목록이 바뀐 READY → RECEIVED_GOAL 은 새 명령
f = mk(NEW, P_NEW, status='READY')
f._push_paused = True; f._push_last_mid = 1; f._backup_state = 'succeeded'
f._cls._v2_push_tick(f)
f._prev_goals = [(-9.0, 0.0, 0.0)]
st(f, 'RECEIVED_GOAL')
check('(H3) goal 목록이 바뀐 READY → RECEIVED_GOAL = 새 명령 → 해제', f._yh_since is None and f.log.any('새 명령 (READY -> RECEIVED_GOAL)'))
# 종료 상태 → 새 명령 (IDLE → RECEIVED_GOAL) 도 해제 (이미 IDLE 에서 해제)
f = mk(NEW, P_NEW, status='DRIVING')
push_bt_done(f)
st(f, 'IDLE')
check('(H3) IDLE (명령 끝) → 해제·resume 없음', f._yh_since is None and False not in flags(f))

# ======================================================================== (H4) 우선이 아닌 이웃 → 유지 안 함
print('\n=== (H4) 우선이 아닌 이웃·범위 밖·관계 없음 → 유지 안 함')
f = mk(NEW, P_NEW, my_id=1, partner=(2, 3.3, 0.0, math.pi))       # 내가 1 (우선), 상대 2
push_bt_done(f, mid=2)
check('(H4) 지목 상대 (2) 가 우선이 아님 (나 1) → 유지 안 함, push resume 그대로',
      f._yh_since is None and flags(f) == [False] and f.log.any('기다려 줄 우선 로봇 없음'), str(flags(f)))
f = mk(NEW, P_NEW, my_id=2, partner=(3, 2.0, 0.0, math.pi))       # 상대 3 (나 2 가 우선)
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
check('(H4) unwedge 끝, 근처 이웃 3 은 우선 아님 (마주 봄) → 유지 안 함', f._yh_since is None and flags(f) == [False])
f = mk(NEW, P_NEW, partner=(1, 4.5, 0.0, math.pi))
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
check('(H4) 우선 로봇 1 이 4.5 m (> 4.0) → 유지 안 함', f._yh_since is None and flags(f) == [False])
f = mk(NEW, P_NEW, partner=(1, 3.0, 0.0, 0.0))                    # 우선 1 이 나를 등지고 있음, 충돌 대상도 아님
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
no_face = f._yh_since is None and flags(f) == [False]
f = mk(NEW, P_NEW, partner=(1, 3.0, 0.0, 0.0), agent_collision_status=True, latest_agent_target_id=1)
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
check('(H4) unwedge (지목 없음): 등진 우선 로봇 → 유지 안 함 / 같은 로봇이 내 agent 충돌 대상이면 유지',
      no_face and f._yh_since is not None and f.log.any('내 agent 충돌 대상'), str(flags(f)))
f = mk(NEW, P_NEW, partner=(1, 2.0, 0.0, math.pi, ))
f._cached_agents[1].status.phase = 14                              # 스스로 못 움직이는 phase
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
check('(H4) 우선 로봇이 immobile phase (14) → 유지 안 함 (지나갈 수 없는 상대를 30 s 기다리지 않음)', f._yh_since is None)
f = mk(NEW, P_NEW)
f._agent_pause_since[2] = f.now() - Duration(seconds=200.0)       # 내가 오래 PAUSE (aging) → 이제 내가 우선
f._v2_pause_since = f.now() - Duration(seconds=200.0)
push_bt_done(f)
check('(H4) aging 으로 내가 우선이 됨 → 지목 상대라도 유지 안 함', f._yh_since is None and flags(f) == [False])

# ======================================================================== (H5) A 가 맡은 쌍
print('\n=== (H5) 맞바꿈 A 가 맡은 쌍 → A 규칙 그대로')
for tag, kw in (('A 후진 1회 뒤', dict(_swap_pair=(1, 2), _swap_steps=1)),
                ('A 정지 유지 중', dict(_swap_pair=(1, 2), _swap_steps=1, _swap_hold_since=Time(nanoseconds=999 * 10**9),
                                    _swap_freeze_since=Time(nanoseconds=990 * 10**9))),
                ('상대가 비키는 로봇 (vacater 기억)', dict(_swap_pair=(1, 2), _swap_vacater={(1, 2): 1}))):
    f = mk(NEW, P_NEW, **kw)
    before = (f._swap_hold_since, f._swap_freeze_since, f._swap_steps)
    push_bt_done(f)
    check(f'(H5) {tag} → Q42 유지 안 함, A 상태 그대로, push resume 그대로',
          f._yh_since is None and (f._swap_hold_since, f._swap_freeze_since, f._swap_steps) == before
          and flags(f) == [False] and f.log.any('맞바꿈 A 가 맡은 쌍'), str(flags(f)))
f = mk(NEW, P_NEW, _swap_pair=(1, 2), _swap_seen_t=Time(nanoseconds=999 * 10**9))     # A 판정 'hold' 만 (d38 r1 형)
push_bt_done(f)
check("(H5) A 판정 'hold' (쌍 기억만, 후진·유지 없음) → Q42 유지 건다", f._yh_since is not None and f._yh_mid == 1)
f = mk(NEW, P_NEW, _swap_pair=(2, 3), _swap_steps=1, partner=(1, 3.3, 0.0, math.pi))   # A 쌍은 나와 로봇 3
push_bt_done(f)
check('(H5) A 가 맡은 쌍이 나와 다른 로봇 3 (2,3) 이면, 밀어내기 상대 1 에 대한 Q42 유지는 건다', f._yh_since is not None and f._yh_mid == 1)
f = mk(NEW, P_NEW, _swap_step_active=True)
f._yield_active = True; f._backup_state = 'running'; f._yield_target = (-0.3, 0.0, 0.0)
f._cls._yield_finish(f, True, 'x')
check('(H5) A 후진 진행 중 (_swap_step_active) 의 곡선 후퇴 끝은 대상 아님', f._yh_since is None)
f = mk(NEW, dict(P_NEW, cycle_swap_gate_enable=False), _swap_pair=(1, 2), _swap_steps=1)
push_bt_done(f)
check('(H5) A 꺼짐 (cycle_swap_gate_enable false) 이면 A 기억은 무시하고 Q42 유지', f._yh_since is not None)

# ======================================================================== (H6) 꺼짐 == AB4
print('\n=== (H6) 꺼짐 (코드 기본) == AB4')


def scen_push(mod, P, status='RECEIVED_GOAL'):
    f = mk(mod, P, status=status)
    push_bt_done(f)
    f.current_robot_status = 'DRIVING'
    if hasattr(f._cls, '_v2_yield_hold_tick'):
        hold_tick(f, 35.0)
    return f


def scen_unwedge(mod, P):
    f = mk(mod, P, agent_collision_status=True, latest_agent_target_id=1)
    f._unwedge_active = True; f._backup_state = 'succeeded'
    f._cls._v2_unwedge_tick(f)
    return f


def scen_standoff(mod, P):
    f = mk(mod, P, _standoff_sig=1)
    f._standoff_active = True; f._backup_state = 'succeeded'
    f._cls._v2_standoff_tick(f)
    return f


def scen_status(mod, P):
    f = mk(mod, P, status='READY')
    f._push_paused = True; f._push_last_mid = 1; f._backup_state = 'succeeded'
    f._cls._v2_push_tick(f)
    f.is_processing_agent_pause = True; f._v2_mode = 'pause'; f._locked_target_id = 1
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING'); st(f, 'CANCELED'); st(f, 'READY'); st(f, 'RECEIVED_GOAL')
    return f


def sig(f):
    return (flags(f), f.states, [(l, m) for l, m in f.log.msgs])


same = {}
for name, fn in (('push', scen_push), ('unwedge', scen_unwedge), ('standoff', scen_standoff), ('status', scen_status)):
    a, b = fn(NEW, P_OFF), fn(OLD, P_OLD)
    same[name] = sig(a) == sig(b) and not isinstance(a.pub_cmd_resume, NEW._YieldHoldResumeGate) and a._yh_since is None
check(f'(H6) 꺼짐: 밀어내기·unwedge·standoff·상태 전이 시퀀스의 토픽·상태·로그가 AB4 와 같다, 관문 미설치 {same}',
      all(same.values()))
fo = mk(NEW, P_OFF)
check('(H6) 꺼짐: _yh_install_gate 는 발행자를 바꾸지 않는다', type(fo.pub_cmd_resume) is Pub)

# AST: Q42 추가분 (yield_hold_enable 로 막힌 if, _yh_* 함수, 관문 클래스, 선언·읽기, 클래스 기본값, freeze 이름) 을 빼면 AB4 와 같다
src_new, src_old = open(NEW_P, encoding='utf-8').read(), open(OLD_P, encoding='utf-8').read()


class StripQ42(ast.NodeTransformer):
    def _q42(self, node):
        s = ast.dump(node)
        return 'yield_hold' in s or "'_yh_" in s or "attr='_yh_" in s or '_YieldHoldResumeGate' in s or "'_YH_" in s

    def generic_visit(self, node):
        super().generic_visit(node)
        for field in ('body', 'orelse'):
            stmts = getattr(node, field, None)
            if isinstance(stmts, list):
                keep = []
                for s in stmts:
                    if isinstance(s, (ast.If, ast.Expr, ast.Assign, ast.FunctionDef, ast.ClassDef)) and self._q42(s) \
                            and not (isinstance(s, ast.FunctionDef) and not s.name.startswith(('_yh_', '_v2_yield_hold')))\
                            and not (isinstance(s, ast.ClassDef) and s.name == 'FleetDecisionNode'):
                        continue
                    keep.append(s)
                setattr(node, field, keep)
        return node

    def visit_Tuple(self, node):
        node.elts = [e for e in node.elts if not (isinstance(e, ast.Constant) and e.value == '_yh_since')]
        return node


def stripped(src):
    t = StripQ42().visit(ast.parse(src))
    return ast.dump(t)


check('(H6) AST: Q42 추가분을 빼면 AB4 와 같다 (그 밖 수정 없음)', stripped(src_new) == stripped(src_old))
tn, to = ast.parse(src_new), ast.parse(src_old)


def funcs(tree):
    out = {}
    for n in ast.walk(tree):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out.setdefault(n.name, []).append(ast.dump(n))
    return out


fnn, fno = funcs(tn), funcs(to)
changed = sorted(k for k in set(fnn) | set(fno) if fnn.get(k) != fno.get(k))
print('INFO (H6) AB4 대비 바뀐·새 함수:', changed)
check('(H6) 바뀐 기존 함수는 훅 자리뿐 (__init__·robot_status_callback·_v2_phase1_tick·_v2_cycle_tick·_v2_push_tick·'
      '_yield_finish·_v2_unwedge_tick·_v2_standoff_tick)',
      sorted(k for k in changed if k in fno) == sorted(['__init__', 'robot_status_callback', '_v2_phase1_tick', '_v2_cycle_tick',
                                                         '_v2_push_tick', '_yield_finish', '_v2_unwedge_tick',
                                                         '_v2_standoff_tick']), str(changed))

# ======================================================================== (H7) 관제 pause · IDLE
print('\n=== (H7) 관제 pause·IDLE — 움직임을 만들지 않는다')
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
t0 = sec(f._yh_since)
f._cls._on_nav_pause(f, NS(data=True))
n0 = len(f.topic)
move(f, 1, -1.5)
f.current_robot_status = 'DRIVING'
hold_tick(f, 40.0)
frozen_ok = f._yh_since is not None and len(f.topic) == n0
f._cls._on_nav_pause(f, NS(data=False))
shift = sec(f._yh_since) - t0
f.current_robot_status = 'PAUSED'
hold_tick(f, 0.1)
check(f'(H7) 관제 pause 40 s: 판단 정지 (해제·pause·resume 0), 시계 {shift:.0f}s 밀림, 관제 resume 뒤 상대 1.5 m → 해제·resume',
      frozen_ok and 39.9 <= shift <= 40.2 and f._yh_since is None and flags(f)[n0:] == [False], str(flags(f)[n0:]))
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
f._nav_paused = True
n0 = len(f.topic)
f._cls._yh_release(f, '시험', True)
check('(H7) 관제 pause 중 해제 → resume 내지 않음 (관제 resume 이 우선)', flags(f)[n0:] == [] and f.log.any('관제 pause True'))
for s0 in ('IDLE', 'SUCCEEDED', 'CANCELED', 'FAILED'):
    f = mk(NEW, P_NEW, status=s0)
    f._push_paused = True; f._push_last_mid = 1; f._backup_state = 'succeeded'
    f._cls._v2_push_tick(f)
    check(f'(H7) {s0} 에서 끝난 후퇴 → 유지 시작 안 함 (명령 없음)', f._yh_since is None)
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
f.current_robot_status = 'IDLE'
n0 = len(f.topic)
hold_tick(f, 31.0)
check('(H7) 유지 중 IDLE (상태 콜백 없이) → 시한 해제여도 resume 없음·pause 재발행 없음', f._yh_since is None and flags(f)[n0:] == [])
f = mk(NEW, P_NEW, status='READY')
f._push_paused = True; f._push_last_mid = 1; f._backup_state = 'succeeded'
f._cls._v2_push_tick(f)
n0 = len(f.topic)
hold_tick(f, 31.0)
check('(H7) READY 에서 시한 해제 → resume 없음 (대기 루프가 출발을 정한다)', f._yh_since is None and flags(f)[n0:] == [])

# ======================================================================== (H8) 유지가 움직임을 만들지 않음
print('\n=== (H8) 유지는 출발을 늦출 뿐 — 움직임을 만들지 않는다')
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
n0 = len(f.topic)
per = []
for s_ in ('PAUSED', 'RECOVERY_RUNNING', 'RECOVERY_SUCCESS', 'DRIVING', 'PAUSED', 'PLANNING', 'PAUSED'):
    f.current_robot_status = s_
    k0 = len(f.topic)
    hold_tick(f, 2.0)
    per.append((s_, [m.data for m in f.topic[k0:]]))
seq = flags(f)[n0:]
check('(H8) 유지 중 내는 것은 pause 뿐 — RECOVERY_SUCCESS·DRIVING·PLANNING 진입 즉시 + 1 s 마다 (2 s 동안 2회), '
      'PAUSED·RECOVERY_RUNNING 에서는 0회',
      seq and all(x is True for x in seq)
      and [len(v) for _, v in per] == [0, 0, 2, 2, 0, 2, 0], str(per))
# 기동 중 (BT 곡선 후퇴 진행) 에는 pause 를 다시 내지 않는다, 그 후퇴의 시작 resume 은 통과 (후퇴는 각 규칙 gate 판단)
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
n0 = len(f.topic)
f._cls._yield_publish(f, f.now(), (-0.6, 0.0, 0.0, 'hist'))
pass_ok = flags(f)[n0:] == [False]
f.current_robot_status = 'DRIVING'
hold_tick(f, 2.0)
no_assert = flags(f)[n0:] == [False]
f._unwedge_active = True
f._cls._yield_finish(f, True, '도달')
check('(H8) 유지 중 곡선 후퇴 시작 resume 은 통과, 후퇴 동안 pause 재발행 없음, 끝나면 곧바로 pause (유지 시한은 그대로)',
      pass_ok and no_assert and last(f) is True and f._yh_mid == 1 and f._yh_kind == 'push', str(flags(f)[n0:]))
# 다른 resume 경로들은 모두 보류: Early Exit·정적 Early Resume·goal-finish·watchdog 가 쓰는 같은 발행자
f = mk(NEW, P_NEW, status='PAUSED')
push_bt_done(f)
n0 = len(f.topic)
for caller in ('check_collision_agent', 'check_collision_obstacle', '_v2_goal_finish_tick', '_v2_maneuver_watchdog_tick'):
    exec(f"def {caller}(p):\n    p.publish(NEW.Bool(data=False))", globals())
    globals()[caller](f.pub_cmd_resume)
check('(H8) 유지 중 다른 fleet resume (Early Exit 등 4곳 흉내) 모두 보류, 기록 남김', flags(f)[n0:] == [] and f._yh_swallowed >= 5
      and f.log.any('resume 보류 (check_collision_agent)'), f'{f._yh_swallowed}')
f.pub_cmd_pause.publish(NEW.Bool(data=True))
check('(H8) pause (true) 는 관문과 무관하게 나간다', last(f) is True)

# ======================================================================== (H9) 다른 후퇴 규칙
print('\n=== (H9) unwedge·standoff·순환 후진·TYPE_9 후진 끝')
f = mk(NEW, P_NEW, status='RECOVERY_SUCCESS')
f._unwedge_active = True; f._backup_state = 'succeeded'
f._cls._v2_unwedge_tick(f)
check('(H9) unwedge (직선) 끝 + 마주 보는 우선 로봇 3.3 m → 유지 (unwedge), resume 보류, pause',
      f._yh_since is not None and f._yh_kind == 'unwedge' and flags(f) == [True] and f.log.any('나를 마주 봄'), str(flags(f)))
f = mk(NEW, P_NEW, _standoff_sig=1)
f._standoff_active = True; f._backup_state = 'succeeded'
f._cls._v2_standoff_tick(f)
check('(H9) standoff 끝 (상대 1) → 유지', f._yh_since is not None and f._yh_kind == 'standoff' and flags(f) == [True])
f = mk(NEW, P_NEW, status='PAUSED', partner=(1, 2.0, 0.0, math.pi))
f._cycle_backoff_active = True; f._cycle_backoff_static = True; f._backup_state = 'succeeded'
f.is_processing_last_goal_occupied_pause = True
f._cls._v2_cycle_tick(f)
check('(H9) 순환 후진 (정적 goal 점유 대기) 끝, 기다리던 상대 1 → 유지 (cycle), 대기 해제 resume 보류',
      f._yh_since is not None and f._yh_kind == 'cycle' and False not in flags(f) and not f.is_processing_last_goal_occupied_pause,
      str(flags(f)))
f = mk(NEW, P_NEW, status='PAUSED', partner=(1, 1.0, 0.0, math.pi), is_processing_agent_pause=True, _locked_target_id=1,
       current_agent_stop_type=MST.TYPE_9, _v2_mutual_applied=True, _v2_prio_reeval_t=None)
f._agent_pause_start_time = f.now() - Duration(seconds=20.0)
f.agent_pause_timeout_sec = 150.0
f._backup_state = 'succeeded'
r = f._cls._v2_phase1_tick(f, f.now())
check('(H9) TYPE_9 후진 (Phase 1) 끝 → 유지 (backoff, 잠금 대상 1), 곧 이어질 replan 뒤 resume 은 보류',
      r is False and f._yh_since is not None and f._yh_kind == 'backoff' and f._yh_mid == 1 and flags(f) == [True])
f.pub_cmd_resume.publish(NEW.Bool(data=False))
check('(H9) Phase 3 resume (흉내) 보류', last(f) is True)
f = mk(NEW, P_NEW, _jx_escape_active=True)
f._yield_active = True; f._backup_state = 'running'; f._yield_target = (-0.3, 0.0, 0.0)
f._cls._yield_finish(f, True, 'x')
check('(H9) 교차로 탈출의 곡선 후퇴 끝은 대상 아님', f._yh_since is None)
f = mk(NEW, P_NEW)
f._yield_active = True; f._backup_state = 'running'; f._yield_target = (-0.3, 0.0, 0.0)
f._cls._yield_finish(f, True, 'x')
check('(H9) 주인 규칙 없는 곡선 후퇴 (시험 hook 등) 끝은 대상 아님', f._yh_since is None)
f = mk(NEW, P_NEW)
f._push_paused = True; f._push_last_mid = 1; f._yield_active = True; f._backup_state = 'running'
f._cls._yield_finish(f, False, '시한 초과')
f.adv(0.5); f._cls._v2_push_tick(f)
check('(H9) 실패한 후퇴 (밀어내기) 는 유지 안 함 — 예전대로 resume', f._yh_since is None and flags(f) == [False])

# ======================================================================== (H10) sim ③ d38 on1 자세
print('\n=== (H10) sim ③ c3_both_d38 on1 재현 자세 (r2 = 나)')
f = mk(NEW, P_NEW, my_id=2, status='RECEIVED_GOAL', pose=(-7.69, 0.38, math.pi), partner=(1, -11.0, 0.12, 0.0))
f._unwedge_active = True; f._yield_active = True; f._backup_state = 'running'; f._yield_target = (-7.69, 0.38, math.pi)
f._cls._yield_finish(f, True, '0.08 m 이내 도달')                     # 03:21:11.19
f.adv(0.01); f._cls._v2_unwedge_tick(f)                              # 03:21:11.20 unwedge DONE (resume)
f.current_robot_status = 'DRIVING'                                   # 03:21:11.47 (직진 plan 5.85 m)
hold_tick(f, 0.1)
stopped = last(f) is True and False not in flags(f)
for k in range(10):                                                  # r1 이 0.2 m/s 로 지나감
    move(f, 1, 0.2)
    f.current_robot_status = 'PAUSED'
    hold_tick(f, 1.0)
    if f._yh_since is None:
        break
check(f'(H10) unwedge 끝 → 유지 (상대 1, 3.32 m, 나를 마주 봄), 출발 (DRIVING) 즉시 pause, r1 이 1.0 m 간 뒤 해제·resume ({k + 1}s)',
      stopped and f._yh_since is None and flags(f)[-1] is False and f.log.any('(나를 마주 봄, 3.32 m)'), str(flags(f)))

# ======================================================================== (H11) 파라미터·정적 검사
print('\n=== (H11) 파라미터·정적 검사')
check('(H11) 코드 기본 yield_hold_enable false·30 s·1.0 m·4.0 m, AB5 yaml true, amhs yaml 키 없음, AB4 yaml 키 없음',
      P_DEF.get('yield_hold_enable') is False and P_DEF.get('yield_hold_sec') == 30.0 and P_DEF.get('yield_hold_pass_m') == 1.0
      and P_DEF.get('yield_hold_near_m') == 4.0 and P_NEW.get('yield_hold_enable') is True
      and 'yield_hold_enable' not in yaml.safe_load(open(DEF_Y))[list(yaml.safe_load(open(DEF_Y)))[0]]['ros__parameters']
      and 'yield_hold' not in open(OLD_Y, encoding='utf-8').read())
check('(H11) 클래스 기본값 yield_hold_enable = False (인스턴스 값 없어도 꺼짐)', NEW.FleetDecisionNode.yield_hold_enable is False)
check('(H11) 타이머는 켜졌을 때만 만든다', 'if self.yield_hold_enable:\n            self.create_timer(0.1, self._v2_yield_hold_tick' in src_new)
bad = []
for fnode in ast.walk(tn):
    if isinstance(fnode, ast.FunctionDef) and (fnode.name.startswith('_yh_') or fnode.name == '_v2_yield_hold_tick'):
        for c in ast.walk(fnode):
            if isinstance(c, ast.Call) and (isinstance(c.func, ast.IfExp)
                                             or (isinstance(c.func, ast.Name) and c.func.id == 'getattr' and len(c.args) >= 2
                                                 and isinstance(c.args[1], ast.IfExp))):
                bad.append((fnode.name, c.lineno))
check('(H11) Q42 함수에 warn/error 를 조건으로 고르는 호출 없음 (severity trap)', not bad, str(bad))
order = src_new.index('self._yh_on_command(prev, msg.data') < src_new.index('[V2 reset] 새 상태')
check('(H11) robot_status_callback: Q42 해제 판정이 [V2 reset] resume 보다 먼저 (새 명령의 resume 은 관문 통과)', order)

# ========================================================================
print()
md5 = lambda p: hashlib.md5(open(p, 'rb').read()).hexdigest()[:8]
print('md5 NEW', md5(NEW_P), 'OLD', md5(OLD_P), 'yaml NEW', md5(NEW_Y))
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
