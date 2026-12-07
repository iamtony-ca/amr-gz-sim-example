#!/usr/bin/env python3
# [10-06 사용자 D23 (가) · D21-② · D21 P7] fleet_decision_node 단위 시험 — sim·ROS spin 없음.
#   NEW = amhs fleet_decision_node.py (리뷰 수정 뒤 74128d57~) + config/fleet_decision.yaml
#   OLD = fleet_decision_node_bk261006d.py + config/fleet_decision_bk261006c.yaml
#   python3 test_d23_p7.py   (ROS 환경 source 필요: rclpy·robot_interfaces·nav2_msgs import)
#   방식은 test_d21a.py / test_min045.py 와 같다: 노드 메서드를 가짜 self(Fake) 에 붙여 실제 코드 경로로 부른다.
#   파라미터는 소스의 declare_parameter 기본값 + yaml 값 (test_min045.node_params 와 같은 방식).
#   (a) D23  : 새 명령(READY→RECEIVED_GOAL, IDLE→READY) 이면 진행 중인 fleet 기동을 거둔다. DRIVING→RECEIVED_GOAL 은 아님.
#   (b) D21-②: 취소(status 5) 결과는 warn + 실제 사유, 그 밖(6)은 error '후방 막힘'. _backup_send 실패 사유 기록.
#   (c) P7   : 교차로 비우기 동안 속도 상한 0.2 m/s 1회, 끝나면 1회 복원, 1 s 넘게 아무도 안 부르면 감시 타이머가 복원.
#   (d) 리뷰 P7-1: slow 모드 상한이 비우기 끝에 사라지지 않는다.
#   (e) 리뷰 수정 회귀: P7-1 주인 확인, P7-2 pre-slow 보다 올리지 않음·덮어쓰면 다시 검, P7-3 미룬 잠금 마무리,
#       D23-1 응답 대기 중 회수, D23-1b 쿨다운 반환, D23-2 주인 없는 failed 정리.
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

AMHS = _SP.AMHS + '/software/'
A = AMHS + 'multi_agent_behavior/multi_agent_behavior/'
C = AMHS + 'multi_agent_behavior/config/'
NEW_P, OLD_P = A + 'fleet_decision_node.py', A + 'fleet_decision_node_bk261006d.py'
NEW_Y, OLD_Y = C + 'fleet_decision.yaml', C + 'fleet_decision_bk261006c.yaml'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(NEW_P, 'fd_new')
OLD = load(OLD_P, 'fd_old')


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


def node_params(src_path, yaml_path):
    """test_min045.py 와 같은 방식: 소스 declare_parameter 기본값 + yaml → `self.X = conv(gp("name"))` 대응대로."""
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
    return out


P_NEW = node_params(NEW_P, NEW_Y)
P_OLD = node_params(OLD_P, OLD_Y)
KEYS = ('operator_priority', 'junction_keep_clear', 'junction_clear_max_sec', 'junction_clear_speed', 'slow_wait_speed',
        'slow_wait_angular', 'stopgo_enable', 'v2_enable')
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


class GH:
    """goal handle 스텁 — cancel_goal_async 호출 횟수만 센다."""

    def __init__(self):
        self.cancels = 0

    def cancel_goal_async(self):
        self.cancels += 1

    def get_result_async(self):
        return types.SimpleNamespace(add_done_callback=lambda cb: None)


class Svc:
    def service_is_ready(self):
        return False


class Fake:
    """가짜 self. 인스턴스에 없는 이름은 노드 클래스에서 찾아 bind 한다 (test_d21a.py 와 같은 방식)."""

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


def base_fake(mod, P, status, **kw):
    """robot_status_callback 을 실제로 돌릴 수 있는 최소 상태 (test_d21a.p1_fake 와 같은 필드)."""
    cls = node_cls(mod)
    f = Fake(cls, P,
             current_robot_status=status, _ready_since=None, _nav_paused=False, _docking=False, _man_kind='yield',
             _backup_state='idle', _yield_active=False, _maneuver=None, _man_ctx=None, _unwedge_active=False,
             _backup_goal_handle=None, _maneuver_goal_handle=None,
             _last_end=None, _active_since=None,
             _recov_step=0, _recov_last=None, _recov_xy=None, _bt_errs=__import__('collections').deque(maxlen=64),
             _planner_override_until=None, pub_planner_sel=Pub(), pub_speed_ctrl=Pub(),
             _static_replan_retry=0, _agent_replan_retry=0, _static_last_release_t=None, _agent_last_release_t=None,
             _backoff_done_for=None, _clear_local=Svc(), _clear_global=Svc(), _unwedge_last=None,
             is_processing_agent_pause=False, is_processing_replan_pause=False,
             is_processing_goal_occupied_pause=False, is_processing_last_goal_occupied_pause=False,
             _revoke_note=None, _backup_fail_why='', _yield_cands_why='',
             _speed_limited=False, _pre_slow_active=False, _external_speed_ctrl=None, _last_speed_cmd=None,
             _jclear_limited=False, _jclear_last=None, _junction_clear_since=None, _v2_mode='run',
             # [10-06 리뷰 수정] P7-1·2·3, D23-1·1b·2 에서 새로 읽는 상태
             _jclear_cmd=None, _own_speed_hist=__import__('collections').deque(maxlen=8), _agent_lock_deferred=False, _man_gen=0, _jx_escape_active=False, _jx_escape_last=None,
             _push_paused=False, _push_last_mid=None, _push_done={}, _unwedge_tries=0, _standoff_active=False,
             _cycle_backoff_active=False, _pre_slow_v=0.0, _locked_target_id=None)
    f.operator_priority = True
    f.v2_enable = True
    f.__dict__.update(kw)
    f._stuck_sec = lambda now, dist_m=0.3: 0.0
    return f


def st(f, s, dt=0.1):
    f.adv(dt)
    f._cls.robot_status_callback(f, NS(data=s))


# ======================================================================== (a) D23
print('\n=== (a) D23: 새 명령이면 진행 중인 fleet 직선 기동을 즉시 거둔다')


def d23(mod, P, prev, new, what):
    f = base_fake(mod, P, prev)
    if prev == 'READY':
        f._ready_since = f.now() - Duration(seconds=2.0)
    if prev in f._OP_ACTIVE:
        f._active_since = f.now() - Duration(seconds=30.0)
    gh = GH()
    if what == 'backup':
        f._backup_state = 'running'; f._backup_goal_handle = gh
        f._backup_started_at = f.now(); f._man_ctx = {'kind': 'backup', 'target': 0.45, 'done': 0.0, 'traveled': 0.1}
    else:                                                           # 곡선·직선 다단 기동 (DriveOnHeading/Spin)
        f._backup_state = 'running'; f._maneuver = {'steps': [('drive', 0.3)]}; f._maneuver_goal_handle = gh
        f._man_ctx = {'kind': 'drive', 'target': 0.3, 'done': 0.0, 'traveled': 0.0}
    st(f, new)
    # [10-06 D23-2] 주인 규칙이 없으면 새 명령 콜백이 failed 를 바로 idle 로 정리한다 (이 시험엔 주인 플래그 없음)
    revoked = gh.cancels == 1 and f._backup_state in ('failed', 'idle') and f._man_ctx is None and f._maneuver is None
    return dict(revoked=revoked, cancels=gh.cancels, state=f._backup_state, log=f.log.has('error', '새 명령'),
                note=getattr(f, '_revoke_note', None), why=getattr(f, '_backup_fail_why', None),
                msgs=[m for l, m in f.log.msgs if '[OP]' in m])


for prev, new, what, exp_new, exp_old in (('READY', 'RECEIVED_GOAL', 'backup', True, False),
                                          ('DRIVING', 'RECEIVED_GOAL', 'backup', False, False),
                                          ('PLANNING', 'DRIVING', 'backup', False, False),
                                          ('IDLE', 'READY', 'maneuver', True, False),
                                          ('IDLE', 'RECEIVED_GOAL', 'backup', True, False),
                                          ('READY', 'RECEIVED_GOAL', 'maneuver', True, False),
                                          ('DRIVING', 'CANCELED', 'backup', True, True)):     # D14 (양쪽 같음, 대조군)
    n, o = d23(NEW, P_NEW, prev, new, what), d23(OLD, P_OLD, prev, new, what)
    ok = n['revoked'] == exp_new and o['revoked'] == exp_old
    if exp_new and new != 'CANCELED':
        ok = ok and n['log'] and n['note'] is not None and f'{prev} -> {new}' in n['note'][1] \
             and '새 명령' in (n['why'] or '')
    if not exp_new:
        ok = ok and n['cancels'] == 0 and n['state'] == 'running'
    check(f"(a) {prev}→{new} {what} 진행 중: NEW 회수 {n['revoked']} (기대 {exp_new}) / OLD 회수 {o['revoked']} (기대 {exp_old})",
          ok, f"NEW log {n['msgs']} why={n['why']!r} | OLD state {o['state']} cancels {o['cancels']}")

# 기동 없음 → 새 명령이어도 아무 것도 안 함
f = base_fake(NEW, P_NEW, 'READY'); f._ready_since = f.now()
st(f, 'RECEIVED_GOAL')
check('(a) READY→RECEIVED_GOAL 기동 없음: NEW 회수 로그 없음', not any('[OP]' in m for _, m in f.log.msgs), str(f.log.msgs))
# operator_priority=false 면 NEW 도 거두지 않는다
f = base_fake(NEW, P_NEW, 'READY'); f.operator_priority = False
gh = GH(); f._backup_state = 'running'; f._backup_goal_handle = gh
st(f, 'RECEIVED_GOAL')
check('(a) operator_priority=false: READY→RECEIVED_GOAL 에도 NEW 회수 안 함', gh.cancels == 0 and f._backup_state == 'running')

# ======================================================================== (b) D21-②
print('\n=== (b) D21-②: 취소·실패 사유를 실제로 적는다')


def fut_of(status, err=0):
    return NS(result=lambda: NS(status=status, result=NS(error_code=err)))


def b_result(mod, P, status, revoke=True, wait=0.3, maneuver=False):
    f = base_fake(mod, P, 'RECEIVED_GOAL')
    gh = GH()
    if maneuver:
        f._backup_state = 'running'; f._maneuver = {'steps': []}; f._maneuver_goal_handle = gh
    else:
        f._backup_state = 'running'; f._backup_goal_handle = gh
    if revoke:
        f._cls._op_revoke(f, 'new_cmd_test (READY -> RECEIVED_GOAL)')
    f.adv(wait)
    f.log.msgs.clear()
    if maneuver:
        f._cls._maneuver_result(f, fut_of(status))
    else:
        f._cls._backup_result(f, fut_of(status, 7))
    return f


for st_, revoke, wait, man in ((5, True, 0.3, False), (5, False, 0.3, False), (5, True, 6.0, False), (6, True, 0.3, False),
                               (6, False, 0.3, False), (5, True, 0.3, True), (6, False, 0.3, True)):
    fn, fo = b_result(NEW, P_NEW, st_, revoke, wait, man), b_result(OLD, P_OLD, st_, revoke, wait, man)
    tag = f"{'_maneuver_result' if man else '_backup_result'} status {st_} {'회수 뒤 ' + str(wait) + ' s' if revoke else '회수 없음'}"
    nl, ol = fn.log.msgs, fo.log.msgs
    if st_ == 5:
        exp_why = 'new_cmd_test (READY -> RECEIVED_GOAL)' if (revoke and wait < 5.0) else '취소 (사유 미상)'
        ok_n = any(l == 'warn' and '취소됨' in m and exp_why in m for l, m in nl) and not any(l == 'error' for l, m in nl) \
            and exp_why in fn._backup_fail_why and fn._backup_state == 'failed'
        ok_o = any(l == 'error' and '막힘' in m for l, m in ol)
    else:
        ok_n = any(l == 'error' and '막힘' in m for l, m in nl) and '막힘' in fn._backup_fail_why
        ok_o = any(l == 'error' and '막힘' in m for l, m in ol)
    check(f'(b) {tag}: NEW {"warn 취소됨+사유" if st_ == 5 else "error 막힘"} / OLD error 막힘', ok_n and ok_o,
          f'NEW {nl} why={fn._backup_fail_why!r} | OLD {ol}')

# _backup_send 실패 사유
print()


def b_send(mod, P, case):
    f = base_fake(mod, P, 'DRIVING', _locked_target_id=2, _cached_agents={}, _backup_started_at=None)
    f._backup_fail_why = 'stale from previous try'
    f._retreat_gate_check = lambda caller: case != 'gate'
    f._yield_bt_ready = lambda now: case == 'yield'
    sent = []

    def ys(now, away):
        f._yield_cands_why = '후보 0 (지도 막힘)'
        return False
    f._yield_start = ys
    f._backup_client = NS(wait_for_server=lambda timeout_sec=0.0: case != 'noserver',
                          send_goal_async=lambda g, feedback_callback=None: (sent.append(g), NS(add_done_callback=lambda cb: None))[1])
    f._rear_blocked = lambda d, sign=-1.0: case == 'rear'
    f._rear_block_at = 0.35
    f._man_begin = lambda kind, d, now: None
    if case == 'op':
        f.current_robot_status = 'IDLE'
    f._cls._backup_send(f, f.now())
    return f, sent


for case, sub in (('op', '관제 규칙 불허'), ('gate', '후퇴 허가 거부'), ('yield', '곡선 후퇴 목표 없음 (후보 0'),
                  ('noserver', 'backup 액션 없음'), ('rear', '후방 0.35 m lethal'), ('ok', None)):
    fn, sn = b_send(NEW, P_NEW, case)
    fo, so = b_send(OLD, P_OLD, case)
    if sub is None:
        ok = fn._backup_fail_why == '' and len(sn) == 1 and fn._backup_state == 'sending' and len(so) == 1
        desc = '보냄 → 지난 사유 지움 (\'\')'
    else:
        ok = sub in fn._backup_fail_why and fn._backup_state == 'failed' and fo._backup_state == 'failed' and not sn
        desc = f'failed + 사유 "{sub}"'
    check(f'(b) _backup_send {case}: NEW {desc}', ok, f'NEW why={fn._backup_fail_why!r} state {fn._backup_state} '
          f'| OLD why={fo.__dict__.get("_backup_fail_why")!r} state {fo._backup_state}')

# _backup_goal_response 거부
f = base_fake(NEW, P_NEW, 'DRIVING')
f._cls._backup_goal_response(f, NS(result=lambda: NS(accepted=False)))
check('(b) _backup_goal_response 거부: NEW 사유 "BackUp 목표 거부됨"', f._backup_fail_why == 'BackUp 목표 거부됨' and f._backup_state == 'failed')


# 순환 끊기 실패 로그 / TYPE_9 상태 문자열
def cyc(mod, P, why):
    f = base_fake(mod, P, 'PAUSED', cycle_detect_enable=True, _cycle_backoff_active=True, _cycle_backoff_static=True,
                  _backup_state='failed', _cycle_sig=(1, 2), _cycle_failed_sig=None, pub_cmd_resume=Pub())
    f._backup_fail_why = why
    f._op_frozen = lambda: False
    f._cls._v2_cycle_tick(f)
    return f


fn, fo = cyc(NEW, P_NEW, '관제 우선 회수 — 새 명령 (READY -> RECEIVED_GOAL)'), cyc(OLD, P_OLD, 'x')
check('(b) 순환 끊기 실패 로그: NEW error 에 사유 / OLD "(후방 막힘)" 고정',
      fn.log.has('error', '[V2 cycle] BackUp 실패 (관제 우선 회수 — 새 명령') and fo.log.has('error', '(후방 막힘)')
      and fn._cycle_failed_sig == (1, 2), f'NEW {fn.log.msgs} | OLD {fo.log.msgs}')
fn = cyc(NEW, P_NEW, '')
check('(b) 순환 끊기 실패 사유 비었으면 "사유 미상"', fn.log.has('error', '(사유 미상)'), str(fn.log.msgs))


def t9(mod, P, why):
    f = base_fake(mod, P, 'PAUSED', _v2_mode='pause', _backup_state='failed', _locked_target_id=2, _cached_agents={},
                  _v2_last_goal_report=False)
    f._backup_fail_why = why
    f._agent_pause_start_time = f.now() - Duration(seconds=5.0)
    r = f._cls._v2_phase1_tick(f, f.now())
    return f, r


(fn, rn), (fo, ro) = t9(NEW, P_NEW, '후퇴 허가 거부 (retreat gate)'), t9(OLD, P_OLD, '')
check('(b) TYPE_9 상태 문자열: NEW 사유 포함 / OLD "(rear blocked)"',
      rn and ro and fn.states == ['TYPE_9: BACKOFF failed (후퇴 허가 거부 (retreat gate)) → keep waiting']
      and fo.states == ['TYPE_9: BACKOFF failed (rear blocked) → keep waiting'] and fn._backup_state == 'idle',
      f'NEW {fn.states} | OLD {fo.states}')

# 로거 심각도 함정(같은 호출 지점에서 warn/error 교대) 정적 검사: 바뀐 함수 안에 조건식으로 고른 로거 호출이 없는지
src = open(NEW_P, encoding='utf-8').read()
tree = ast.parse(src)
bad = []
for fnode in ast.walk(tree):
    if isinstance(fnode, ast.FunctionDef) and fnode.name in ('_backup_result', '_maneuver_result', '_backup_send', '_op_revoke',
                                                            '_v2_cycle_tick', '_jclear_end', '_jclear_watch_tick',
                                                            '_junction_should_clear', 'robot_status_callback'):
        for c in ast.walk(fnode):
            if isinstance(c, ast.Call) and isinstance(c.func, ast.IfExp):
                bad.append((fnode.name, c.lineno))
check('(b) 바뀐 함수에 warn/error 를 조건으로 고르는 한 호출 지점 없음 (severity trap)', not bad, str(bad))

# ======================================================================== (c) P7
print('\n=== (c) P7: 교차로 비우기 속도 상한')


def spub(f):
    return [(int(m.command_type), round(m.linear_value, 3), round(m.angular_value, 3)) for m in f.pub_speed_ctrl.sent]


MC = NEW.ModifierControl
LIM, SCALE = int(MC.TYPE_SPEED_LIMIT), int(MC.TYPE_SPEED_SCALE)


def jc(mod, P, seq, **kw):
    """seq: [(dt, inner 값 | 'tick')] — inner 값이면 _junction_should_clear, 'tick' 이면 감시 타이머."""
    f = base_fake(mod, P, 'DRIVING', **kw)
    cur = [False]
    f._junction_should_clear_inner = lambda now: cur[0]
    out = []
    for dt, v in seq:
        f.adv(dt)
        if v == 'tick':
            f._cls._jclear_watch_tick(f)
            out.append(('tick', len(f.pub_speed_ctrl.sent)))
        else:
            cur[0] = v
            out.append((f._cls._junction_should_clear(f, f.now()), len(f.pub_speed_ctrl.sent)))
    return f, out


f, out = jc(NEW, P_NEW, [(0.1, True), (0.1, True), (0.1, True), (0.1, False), (0.1, False)])
p = spub(f)
check('(c) inner True×3 → 상한 1회 (0.2 m/s, 각속도 max(slow_wait_angular, 0.5)), False → 복원 1회, 다시 False → 없음',
      [r for r, _ in out] == [True, True, True, False, False] and p == [(LIM, 0.2, max(P_NEW['slow_wait_angular'], 0.5)), (SCALE, 1.0, 0.0)]
      and not f._jclear_limited and not f._speed_limited, f'publish {p} out {out}')
f, out = jc(NEW, P_NEW, [(0.1, True), (0.5, 'tick'), (0.4, 'tick'), (0.2, 'tick'), (0.5, 'tick')])
p = spub(f)
check('(c) 감시 타이머: 0.5 s·0.9 s 는 유지, 1.1 s 에 복원 1회, 그 뒤 추가 없음',
      [n for _, n in out] == [1, 1, 1, 2, 2] and p[-1][0] == SCALE and f._junction_clear_since is None and not f._jclear_limited,
      f'{out} {p}')
f, out = jc(NEW, P_NEW, [(0.1, True), (0.6, True), (0.6, 'tick'), (0.6, True), (0.6, 'tick')])
check('(c) 계속 불리는 동안(간격 < 1 s)은 감시 타이머가 복원 안 함', [n for _, n in out] == [1, 1, 1, 1, 1], str(out))
P0 = dict(P_NEW); P0['junction_clear_speed'] = 0.0
f, out = jc(NEW, P0, [(0.1, True), (0.1, True), (0.1, False), (1.5, 'tick')])
check('(c) junction_clear_speed_mps 0 → 예전처럼 속도 발행 없음', f.pub_speed_ctrl.sent == [] and [r for r, _ in out[:3]] == [True, True, False],
      str(spub(f)))
check(f"(c) 소스 기본값 junction_clear_speed_mps = 0.0 (예전 동작), yaml = {P_NEW.get('junction_clear_speed')} / max_sec "
      f"NEW {P_NEW['junction_clear_max_sec']} OLD {P_OLD['junction_clear_max_sec']}",
      "declare_parameter(\"junction_clear_speed_mps\", 0.0)" in src and P_NEW['junction_clear_speed'] == 0.2
      and P_NEW['junction_clear_max_sec'] == 10.0 and P_OLD['junction_clear_max_sec'] == 6.0)


# 실제 inner 로 시간 상한: 교차로 안·앞 빔 → NEW 10 s 동안 비우고(0.2 m/s → 최대 2.0 m) 끝나면 복원, OLD 6 s, 속도 발행 없음
def jc_real(mod, P):
    f = base_fake(mod, P, 'DRIVING')
    f.junction_keep_clear = True
    f._in_junction = lambda x, y: True
    f._ahead_clear = lambda d: True
    res = []
    for k in range(25):
        f.adv(0.5)
        res.append(f._cls._junction_should_clear(f, f.now()))
    return f, res


fn, rn = jc_real(NEW, P_NEW)
fo, ro = jc_real(OLD, P_OLD)
tn = 0.5 * (rn.index(False)) if False in rn else None
to = 0.5 * (ro.index(False)) if False in ro else None
check(f'(c) 실제 inner: NEW 비우기 {tn} s (기대 ~10 s, 0.2 m/s 면 최대 {0.2 * 10:.1f} m) + 상한 1회·복원 1회 / OLD {to} s (기대 ~6 s), 속도 발행 0',
      tn is not None and 10.0 <= tn <= 11.0 and to is not None and 6.0 <= to <= 7.0
      and [x[0] for x in spub(fn)][:2] == [LIM, SCALE] and fo.pub_speed_ctrl.sent == [] and fn.log.has('warn', '시간 초과'),
      f'NEW {spub(fn)} | OLD {len(fo.pub_speed_ctrl.sent)}')

# ---- 관찰: 감속 대기(slow) 중 교차로 비우기 → 감시 타이머가 '전속 복원' 하면 slow 상한이 사라진다
print('\n=== (d) 관찰: slow(감속 대기) 모드에서 교차로 비우기 뒤 감시 타이머 복원')


def slow_case(mod, P):
    f = base_fake(mod, P, 'DRIVING', _v2_mode='slow', is_processing_agent_pause=True)   # slow 는 agent 대기 시퀀스 안에서만 있다
    f._cls._v2_apply_speed(f, f.now())                 # slow 0.1 m/s 상한
    f.junction_keep_clear = True
    f._in_junction = lambda x, y: True
    f._ahead_clear = lambda d: True
    r = f._cls._junction_should_clear(f, f.now())      # _v2_escalate_to_pause 가 부른 것 (hit 가 min 이하)
    # 다음 틱에서 hit 가 다시 min 보다 멀어졌다 → _v2_escalate_to_pause 가 더 안 불린다 (slow 모드 유지)
    for _ in range(3):
        f.adv(0.5)
        if 'jclear_watch_tick' in dir(f._cls) or hasattr(f._cls, '_jclear_watch_tick'):
            f._cls._jclear_watch_tick(f)
    return f, r


fn, rn = slow_case(NEW, P_NEW)
fo, ro = slow_case(OLD, P_OLD)
last_n, last_o = spub(fn)[-1], spub(fo)[-1]
print(f'  NEW mode {fn._v2_mode} speed_limited {fn._speed_limited} 발행 {spub(fn)}')
print(f'  OLD mode {fo._v2_mode} speed_limited {fo._speed_limited} 발행 {spub(fo)}')
check('(d) slow 모드 유지 중 감시 타이머 복원 뒤에도 slow 상한(0.1)이 남아 있어야 한다 (NEW)',
      last_n[0] == LIM and abs(last_n[1] - P_NEW['slow_wait_speed']) < 1e-6,
      f'NEW 마지막 발행 {last_n} (mode {fn._v2_mode}, _speed_limited {fn._speed_limited}) / OLD 마지막 {last_o}')

# ======================================================================== (e) 리뷰 수정 회귀 (NEW 만)
print('\n=== (e) 리뷰 수정 회귀: P7-1·2·3, D23-1·1b·2')


def jfake(**kw):
    f = base_fake(NEW, P_NEW, 'DRIVING', **kw)
    f.junction_keep_clear = True
    f._in_junction = lambda x, y: True
    f._ahead_clear = lambda d: True
    f._agent_speed = lambda mid, now: 0.15
    return f


# P7-1 주인 확인: 비우기 0.2 뒤 다른 규칙이 0.3 을 걸었으면 감시 타이머가 전속 복원하지 않는다
f = jfake()
f._cls._junction_should_clear(f, f.now())
f._cls._v2_set_speed_limit(f, 0.3, 1.0)
f.adv(1.2); f._cls._jclear_watch_tick(f)
p = spub(f)
check('(e) P7-1 다른 규칙이 덮어쓴 뒤 감시 타이머: 복원 발행 없음, 0.3 상한 유지', p == [(LIM, 0.2, 0.5), (LIM, 0.3, 1.0)] and not f._jclear_limited, str(p))
# P7-1 match 모드: 비우기 끝에 match 속도로 되돌린다
f = jfake(is_processing_agent_pause=True, _v2_mode='match', _locked_target_id=2)
f._cls._junction_should_clear(f, f.now())
f.adv(1.2); f._cls._jclear_watch_tick(f)
p = spub(f)
mv = max(P_NEW['speed_match_min'], 0.15 * P_NEW['speed_match_ratio'])
check(f'(e) P7-1 match 모드: 비우기 상한 min(0.2, match {mv:.3f}) → 끝나면 match 속도 재적용 (전속 아님)',
      p[0][0] == LIM and abs(p[0][1] - min(0.2, mv)) < 1e-3 and p[-1][0] == LIM and abs(p[-1][1] - mv) < 1e-3, str(p))
# P7-2 pre-slow 0.1 이 걸려 있으면 0.2 로 올리지 않는다
f = jfake(_pre_slow_active=True, _pre_slow_v=0.1, _speed_limited=True, _last_speed_cmd=(LIM, 0.1, 0.8))
f._cls._junction_should_clear(f, f.now())
f._cls._junction_should_clear(f, f.now())
p = spub(f)
check('(e) P7-2 pre-slow 0.1 중 비우기: 0.1 그대로 (올리지 않음, 중복 발행 없음)', all(x[1] <= 0.1 + 1e-9 for x in p) and len(p) <= 1, str(p))
# P7-2 pre-slow 가 'conflict cleared' 로 전속 복원 → 다음 비우기 호출에서 0.2 를 다시 건다
f = jfake(_pre_slow_active=True, _pre_slow_v=0.1)
f._cls._junction_should_clear(f, f.now())
f._cls._v2_restore_speed(f, 'conflict cleared')
f.adv(0.05); f._cls._junction_should_clear(f, f.now())
p = spub(f)
check('(e) P7-2 pre-slow 복원 뒤 다음 호출에서 비우기 상한 0.2 다시 발행', p[-1] == (LIM, 0.2, 0.5) and f._jclear_limited, str(p))
# P7-3 미룬 잠금 마무리: Phase 1 이 매 틱 다시 보고, 비우기가 끝나면 잠금을 마무리한다
f = jfake(is_processing_agent_pause=True, agent_collision_status=True, _agent_lock_deferred=True, _agent_pause_start_time=None,
          nav_stop_complete_=True, delay_after_agent_action=False, delay_after_agent_start_time=None, _agent_clear_start_time=None,
          latest_agent_target_id=2, _locked_target_id=2)
f._op_frozen = lambda: False
f._check_nav_stop_watchdog = lambda now: None
seq = [True, True, False]
calls, fin = [], []
f._junction_should_clear = lambda now: (calls.append(1), seq[len(calls) - 1])[1]
f._agent_lock_finish = lambda now: fin.append(1)
for _ in range(3):
    f.adv(0.05); f._cls.check_collision_agent(f)
check('(e) P7-3 미룬 잠금: 3틱 모두 비우기 재판정, 끝난 틱에 잠금 마무리 1회', len(calls) == 3 and fin == [1], f'calls {len(calls)} fin {fin}')
# _agent_lock_finish 실제: pause 로 잠그고 표시를 내린다
f = jfake(is_processing_agent_pause=True, _agent_lock_deferred=True, _v2_pending_mode='pause', _v2_reason='t',
          current_agent_command=NEW.MovingCommand.WAIT, current_agent_stop_type=NEW.MovingStopType.TYPE_11)
f._agent_pause_start = lambda now, mid: now
f._publish_pause = lambda: f.states.append('PAUSE_PUB')
f._pause_timeout_for = lambda cmd: 7.0
f._cls._agent_lock_finish(f, f.now())
check('(e) P7-3 _agent_lock_finish: 시작 시각 기록·pause 발행·표시 해제', f._agent_pause_start_time is not None and 'PAUSE_PUB' in f.states
      and not f._agent_lock_deferred and f._v2_mode == 'pause', str(f.states))


# D23-1 응답 대기(sending) 중 회수 → 늦게 온 accepted 응답은 바로 취소, 상태는 failed 그대로
class Fut:
    def __init__(self, gh):
        self.gh = gh

    def result(self):
        return self.gh


f = base_fake(NEW, P_NEW, 'READY', _backup_state='sending')
gen0 = f._man_gen
f._cls._op_revoke(f, 'test')
gh = GH(); gh.accepted = True
f._cls._backup_goal_response(f, Fut(gh), gen0)
check('(e) D23-1 BackUp 송신 뒤 회수 → 응답 도착 시 취소 1회, 상태 failed 유지 (running 으로 되살지 않음)',
      gh.cancels == 1 and f._backup_state == 'failed' and f._backup_goal_handle is None, f'{gh.cancels} {f._backup_state}')
f = base_fake(NEW, P_NEW, 'READY', _backup_state='sending')
gen0 = f._man_gen
f._cls._op_revoke(f, 'test')
gh = GH(); gh.accepted = True
f._cls._maneuver_goal_response(f, Fut(gh), gen0)
check('(e) D23-1 retreat 단계 송신 뒤 회수 → 취소 1회, failed 유지', gh.cancels == 1 and f._backup_state == 'failed', f'{gh.cancels} {f._backup_state}')
f = base_fake(NEW, P_NEW, 'READY', _backup_state='sending')
gh = GH(); gh.accepted = True
f._cls._backup_goal_response(f, Fut(gh), f._man_gen)
check('(e) D23-1 회수 없으면 예전대로 running', gh.cancels == 0 and f._backup_state == 'running', f._backup_state)


# D23-1b 새 명령으로 거둔 자기 구출 기동은 쿨다운·시도 횟수를 돌려준다
f = base_fake(NEW, P_NEW, 'READY', _backup_state='running', _jx_escape_active=True, _jx_escape_last=Time(nanoseconds=1),
              _unwedge_active=True, _unwedge_last=Time(nanoseconds=1), _unwedge_tries=2,
              _push_paused=True, _push_last_mid=3, _push_done={3: Time(nanoseconds=1), 4: Time(nanoseconds=1)})
f._ready_since = f.now() - Duration(seconds=2.0)
f._backup_goal_handle = GH()
st(f, 'RECEIVED_GOAL')
check('(e) D23-1b READY→RECEIVED_GOAL 회수: 교차로 탈출·unwedge 쿨다운 해제, unwedge 시도 2→1, 밀어내기 상대 3 만 해제',
      f._jx_escape_last is None and f._unwedge_last is None and f._unwedge_tries == 1 and 3 not in f._push_done and 4 in f._push_done
      and f.log.has('info', '쿨다운을 돌려준다'), str([m for _, m in f.log.msgs if 'OP' in m]))
g = base_fake(NEW, P_NEW, 'DRIVING', _backup_state='running', _jx_escape_active=True, _jx_escape_last=Time(nanoseconds=1))
g._backup_goal_handle = GH()
g._cls._op_revoke(g, '관제 pause')
check('(e) D23-1b 관제 pause 등 다른 회수는 쿨다운을 돌려주지 않는다', g._jx_escape_last is not None)

# D23-2 TYPE_9 후진 (주인 = agent Phase 1) 중 READY→RECEIVED_GOAL → [V2 reset] 이 대기를 풀면 failed → idle
f = base_fake(NEW, P_NEW, 'READY', _backup_state='running', is_processing_agent_pause=True,
              _goal_occupied_false_start_time=None, _last_goal_occupied_false_start_time=None,
              static_is_goal_occupied_=False, static_is_last_goal_occupied_=False, _pause_start_time=None,
              _v2_pause_since=None, pub_cmd_resume=Pub(), _np_anchor=None, _np_anchor_t=None, _agent_clear_start_time=None,
              _agent_pause_start_time=None)
f._ready_since = f.now() - Duration(seconds=2.0)
f._backup_goal_handle = GH()
f._agent_reset_osc = lambda: None
f._static_reset_osc = lambda: None
st(f, 'RECEIVED_GOAL')
check('(e) D23-2 주인 없는 failed → idle (V2 reset 뒤)', f._backup_state == 'idle' and not f.is_processing_agent_pause
      and f.log.has('info', 'failed → idle'), f._backup_state)
f = base_fake(NEW, P_NEW, 'READY', _backup_state='running', _cycle_backoff_active=True)
f._ready_since = f.now() - Duration(seconds=2.0)
f._backup_goal_handle = GH()
st(f, 'RECEIVED_GOAL')
check('(e) D23-2 주인(순환 끊기)이 있으면 failed 를 남겨 주인이 거둔다', f._backup_state == 'failed', f._backup_state)

# ======================================================================== (f) D21 P4 (나)
print('\n=== (f) D21 P4 (나): 순환 끊기가 retreat gate 에 막히면 시도로 치지 않고 5 s 뒤 다시 본다')


def p4_fake(gate_seq):
    f = base_fake(NEW, P_NEW, 'PAUSED', is_processing_agent_pause=True, _v2_mode='pause', nav_stop_complete_=True,
                  _cycle_sig=None, _cycle_since=None, _cycle_done={}, _cycle_failed_sig=None, _cycle_gate_retry_at=None,
                  _cycle_backoff_static=False, yield_backoff_m=0.4, retreat_need_enable=False,
                  _cached_agents={2: object()})
    f._agent_is_moving = lambda a, now: f.__dict__.get('moving2', False)
    f.cycle_detect_enable = True
    f._op_frozen = lambda: False
    f._op_may = lambda caller: True
    f._detect_cycle = lambda now: [1, 2]
    f._cycle_rank = lambda chain: 0
    calls, sent = [], []
    f._retreat_gate_check = lambda caller: (calls.append(f.now()), gate_seq[min(len(calls) - 1, len(gate_seq) - 1)])[1]
    f._backup_send = lambda now: (sent.append(f.yield_backoff_m), setattr(f, '_backup_state', 'sending'))
    return f, calls, sent


f, calls, sent = p4_fake([False, False, False, False, True])
f._cls._v2_cycle_tick(f)                     # 검출
log_t = []
for k in range(60):                          # 0.5 s 틱 × 30 s
    f.adv(0.5)
    f._cls._v2_cycle_tick(f)
    if sent:
        break
t0 = 1000.0
ct = [round(c.nanoseconds * 1e-9 - t0, 1) for c in calls]
check('(f) P4 gate 거부 4회 동안 _cycle_done·실패 기록 없음, 5 s 간격 재확인, 5번째 허용에 BackUp 1회',
      sent and len(sent) == 1 and len(calls) == 5 and all(abs((b - a) - 5.0) < 0.6 for a, b in zip(ct, ct[1:]))
      and f._cycle_failed_sig is None and abs(sent[0] - 0.45) < 1e-9, f'gate 시각 {ct} sent {sent} failed {f._cycle_failed_sig}')
check('(f) P4 허용된 시도만 _cycle_done 에 기록', list(f._cycle_done) == [(1, 2)], str(f._cycle_done))
f, calls, sent = p4_fake([True])
f._cls._v2_cycle_tick(f)
for k in range(12):
    f.adv(0.5); f._cls._v2_cycle_tick(f)
check('(f) P4 gate 허용이면 예전과 같이 5 s 에 바로 BackUp', len(sent) == 1 and len(calls) == 1, f'{len(calls)} {sent}')
f, calls, sent = p4_fake([False, True])
f._cls._v2_cycle_tick(f)
f.adv(5.0); f._cls._v2_cycle_tick(f)          # 5 s: gate 거부
f.moving2 = True                              # 상대 (순번 앞) 가 물러나는 중
for k in range(10):
    f.adv(0.5); f._cls._v2_cycle_tick(f)
n_mv = len(calls)
f.moving2 = False
for k in range(12):
    f.adv(0.5); f._cls._v2_cycle_tick(f)
check('(f) P4 보완: 재확인 때 다른 구성원이 움직이면 gate 를 보지 않고 미룬다 → 멈춘 뒤 재확인·허용',
      n_mv == 1 and len(calls) == 2 and len(sent) == 1 and f.log.has('info', '움직이는 중'), f'움직일 때 gate {n_mv}, 뒤 {len(calls)}, sent {sent}')
check(f"(f) P4 yaml cycle_gate_retry_sec = {P_NEW.get('cycle_gate_retry_sec')}", P_NEW.get('cycle_gate_retry_sec') == 5.0)

# ========================================================================
print()
print('md5 NEW', hashlib.md5(open(NEW_P, 'rb').read()).hexdigest()[:8], 'OLD', hashlib.md5(open(OLD_P, 'rb').read()).hexdigest()[:8])
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
