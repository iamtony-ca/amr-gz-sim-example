#!/usr/bin/env python3
# [10-07 Q37] 사용자 결정 "처음 1회 맞바꿈에 대해서만 0.65m 이동하게 하자" 단위 시험 — sim·ROS spin 없음.
#   NEW = staged_1006/AB4/fleet_decision_node.py + staged_1006/AB4/fleet_decision_ab_on.yaml (cycle_swap_first_step_m 0.65)
#   OFF = NEW 노드 + 같은 yaml 에서 cycle_swap_first_step_m 만 뺀 값 (= 코드 기본 -1, 꺼짐)
#   OLD = amhs fleet_decision_node.py (346f3059, = staged_1006/AB3) + 같은 yaml (키 무시)
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_q37.py   (ROS 환경 source 필요)
#   방식은 test_d26_ab3.py 와 같다 (가짜 self 에 노드 메서드를 붙여 _v2_cycle_tick 실제 코드 경로로 부른다). 도우미는 그 파일에서 복사.
#   (Q) 1번째 0.65 / 끔이면 0.45 (OLD 와 같음) / 2번째 0.45 / 교차로 clip / 후방 막힘 / 누적 상한 / 실패·중단 뒤 다음 거리 /
#       맞바꿈 밖 후퇴 무영향 (구조 비교) / 파라미터 기본값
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

sys.dont_write_bytecode = True
AMHS = _SP.AMHS + '/software/'
STAGED = _SP.VERIFY + '/staged_1006/'
NEW_P = STAGED + 'AB4/fleet_decision_node.py'
OLD_P = AMHS + 'multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py'
NEW_Y = STAGED + 'AB4/fleet_decision_ab_on.yaml'
DEF_Y = AMHS + 'multi_agent_behavior/config/fleet_decision.yaml'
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
P_OFF = dict(P_NEW, cycle_swap_first_step_m=-1.0)
P_OLD = node_params(OLD_P, NEW_Y)
P_DEF = node_params(NEW_P, DEF_Y)
KEYS = ('cycle_swap_gate_enable', 'cycle_swap_step_m', 'cycle_swap_first_step_m', 'cycle_swap_max_steps', 'retreat_max_m',
        'cycle_swap_junction_margin_m', 'cycle_stagger_sec', 'cycle_swap_mutual_sec')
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

    def any(self, sub):
        return any(sub in m for _, m in self.msgs)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m)


class GH:
    def __init__(self):
        self.cancels = 0

    def cancel_goal_async(self):
        self.cancels += 1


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
                  _swap_hold_partner=None, _swap_seen_t=None, _swap_retry_at=None)


def mk(mod, P, my_id=2, d=1.8, status='READY', ppath=None, pphase=3, static=False, self_info=True, **kw):
    """나(my_id) 는 (0,0) 에서 +x 를 보고, 상대(3-my_id) 는 (d,0) 에서 나를 본다. 둘 다 t0 부터 제자리.
    내 대기: agent TYPE_12 (마지막 goal 점유, pause) — static=True 면 정적 last goal 점유 대기.
    [10-06 D26-A 재검토] self_info=True (기본): 관제가 내 정보도 돌려준다 (현장 정상 — on_agents 주석: my_id 가 캐시에 있어야
    _check_vehicle_path 가 돈다). 없으면 맞바꿈 우선순위 판정 불가 → 비키지 않는다 (finding 5)."""
    cls = node_cls(mod)
    pid = 3 - my_id
    f = Fake(cls, P, my_id=my_id, current_robot_status=status, operator_priority=True, v2_enable=True, simple_mode=False,
             _nav_paused=False, _docking=False, nav_stop_complete_=True, _nav_stop_wait_start=None,
             pub_cmd_stop=Pub(), pub_cmd_pause=Pub(), pub_cmd_resume=Pub(), pub_speed_ctrl=Pub(), pub_yield_goal=Pub(),
             _agent_hist={}, _agent_pause_since={}, _cached_agents={}, _agent_still={}, _agent_stop_since={},
             is_processing_agent_pause=not static, _v2_mode='pause', _v2_goal_occ_wait=not static,
             _v2_last_goal_report=not static, _locked_target_id=(None if static else pid),
             current_agent_stop_type=(MST.TYPE_NONE if static else MST.TYPE_12),
             is_processing_last_goal_occupied_pause=static, is_processing_goal_occupied_pause=False,
             is_processing_replan_pause=False,
             _backup_state='idle', _cycle_backoff_active=False, _cycle_backoff_static=False, _cycle_sig=None,
             _cycle_since=None, _cycle_done={}, _cycle_failed_sig=None, _cycle_gate_retry_at=None,
             _v2_pause_since=None, _man_kind='yield', _man_ctx=None, _man_gen=0, _yield_active=False,
             _yield_bt_fail_t=None, _backup_goal_handle=None, _backup_started_at=None, _backup_fail_why='',
             _rear_block_at=None, _swap_vacater={}, _swap_goal_mem={}, _agent_seen_at={}, _maneuver=None, _revoke_note=None,
             _agent_pause_start_time=None, _pause_start_time=None)
    f.__dict__.update(SWAP_STATE)
    f.__dict__.update(kw)
    f.pid = pid
    f._cached_agents[pid] = agent(pid, d, 0.0, math.pi, phase=pphase, path=ppath)
    if self_info:
        f._cached_agents[my_id] = agent(my_id, 0.0, 0.0, 0.0)          # 관제가 돌려준 내 정보 (자기 자리)
    f.me_still0 = f.now()
    f.his_still0 = f.now()
    f.rear = False
    f.junc = lambda x, y: False
    f.sent = []
    f.yields = []
    f._stuck_sec = lambda now, dist_m=0.3: max(0.0, sec(now) - sec(f.me_still0))
    f._agent_stuck_sec = lambda mid, now, dist_m=0.3: max(0.0, sec(now) - sec(f.his_still0))
    f._rear_blocked = lambda dd, sign=-1.0: (setattr(f, '_rear_block_at', 0.2) or True) if f.rear else False
    f._in_junction = lambda x, y: f.junc(x, y)
    f._backup_client = NS(wait_for_server=lambda timeout_sec=0.0: True,
                          send_goal_async=lambda g, feedback_callback=None:
                          (f.sent.append((round(sec(f.now()) - 1000.0, 1), round(g.target.x, 3))),
                           NS(add_done_callback=lambda cb: None))[1])
    f._yield_start = lambda now, away=None: (f.yields.append(sec(now)), True)[1]
    refresh(f)
    return f


def refresh(f):
    """상대 자세 이력 = 지금 자리에 2 s 정지 (속도 0)."""
    t = sec(f.now())
    for mid, a in f._cached_agents.items():
        p = a.current_pose.pose.position
        f._agent_hist[int(mid)] = [(t - 2.0 + 0.2 * k, p.x, p.y) for k in range(11)]


def move_partner(f, dx, dy=0.0):
    a = f._cached_agents[f.pid]
    p = a.current_pose.pose.position
    t = sec(f.now())
    x0, y0 = p.x, p.y
    p.x += dx; p.y += dy
    f._agent_hist[f.pid] = [(t - 1.0 + 0.1 * k, x0 + dx * k / 10.0, y0 + dy * k / 10.0) for k in range(11)]
    f.his_still0 = f.now()


def tick(f, n=1, dt=1.0, upto=None):
    """1 Hz 로 _v2_cycle_tick. upto 를 주면 t0 기준 그 시각까지."""
    if upto is not None:
        n = int(round(upto - (sec(f.now()) - 1000.0)))
    for _ in range(max(0, n)):
        f.adv(dt)
        if not f.__dict__.get('partner_moving'):
            refresh(f)
        f._cls._v2_cycle_tick(f)


def step_success(f, moved=0.45):
    """보낸 BackUp 이 성공: 내 자세를 moved 만큼 뒤로, 상태 succeeded, 내 정지 시각 갱신."""
    x, y, yaw = f.pose
    f.pose = (x - moved * math.cos(yaw), y - moved * math.sin(yaw), yaw)
    f._backup_state = 'succeeded'
    f.me_still0 = f.now()


def first_send(f):
    return f.sent[0][0] if f.sent else None




def rec_rear(f):
    """후방 사전 검사에 들어온 거리를 기록한다 (막힘 여부는 f.rear)."""
    f.rear_d = []
    f._rear_blocked = lambda dd, sign=-1.0: (f.rear_d.append(round(dd, 3)),
                                             (setattr(f, '_rear_block_at', 0.2) or True) if f.rear else False)[1]


def two_steps(mod, P):
    f = mk(mod, P, my_id=2)
    tick(f, upto=21)
    d1 = f.sent[0][1] if f.sent else None
    step_success(f, d1 or 0.0)
    tick(f, upto=44)
    d2 = f.sent[1][1] if len(f.sent) > 1 else None
    step_success(f, d2 or 0.0)
    tick(f, upto=200)
    return f


# ======================================================================== (Q) 1번째 후진 거리
print('\n=== (Q) [10-07 Q37] 맞바꿈 1번째 후진만 cycle_swap_first_step_m')

check('(Q0) 파라미터: NEW yaml 0.65 / 코드 기본 -1 (amhs config 에 키 없음) / retreat_max_m 0.45·step 0.45·max_steps 2 그대로',
      P_NEW.get('cycle_swap_first_step_m') == 0.65 and P_DEF.get('cycle_swap_first_step_m') == -1.0
      and P_NEW['retreat_max_m'] == 0.45 and P_NEW['cycle_swap_step_m'] == 0.45 and P_NEW['cycle_swap_max_steps'] == 2
      and 'cycle_swap_first_step_m' not in P_OLD,
      f"{P_NEW.get('cycle_swap_first_step_m')} {P_DEF.get('cycle_swap_first_step_m')}")

# Q1 켬: 1번째 0.65 (retreat_max_m 0.45 를 넘음), 2번째 0.45, 3번째 없음, 누적 1.10 ≤ 상한 1.15
f = two_steps(NEW, P_NEW)
tot = math.hypot(f.pose[0], f.pose[1])
check(f'(Q1) 켬: 1번째 {f.sent[:1]} (기대 20~21 s, 0.65) / 2번째 {f.sent[1:2]} (0.45) / 200 s 까지 3번째 없음 / 누적 {tot:.2f} m',
      len(f.sent) == 2 and f.sent[0][1] == 0.65 and 20.0 <= f.sent[0][0] <= 21.0 and f.sent[1][1] == 0.45
      and f._swap_steps == 2 and abs(tot - 1.10) < 1e-6 and f.log.any('상한 2회 소진')
      and f.log.any('1번째 거리 0.65 m (Q37)') and f.log.any('누적 상한 1.15 m')
      and any(s.startswith('[V2 swap] BACKOFF 0.65 m (step 1/2') for s in f.states), str(f.sent))
check('(Q1) 2번째 로그에는 Q37 표시 없음 (1번째에만)',
      sum(1 for l, m in f.log.msgs if '(Q37)' in m) == 1)

# Q2 끔: OLD 와 보낸 거리·시각·상태 문자열이 같다 (0.45 / 0.45)
fn, fo = two_steps(NEW, P_OFF), two_steps(OLD, P_OLD)
check(f'(Q2) 끔 (-1): NEW {fn.sent} == OLD {fo.sent} (0.45 × 2), 상태 문자열 같음, 누적 상한 0.95 m',
      fn.sent == fo.sent and [x[1] for x in fn.sent] == [0.45, 0.45] and fn.states == fo.states
      and fn._swap_steps == fo._swap_steps == 2 and fn.log.any('누적 상한 0.95 m') and not fn.log.any('(Q37)'),
      f'{fn.sent} {fo.sent}')
# 0 도 끔
f0 = two_steps(NEW, dict(P_NEW, cycle_swap_first_step_m=0.0))
check('(Q2) 0.0 도 끔 (0.45 × 2)', [x[1] for x in f0.sent] == [0.45, 0.45], str(f0.sent))
# 켬이어도 OLD yaml 키를 모르는 OLD 코드는 0.45 (스테이징 전 동작 확인)
check('(Q2) OLD 코드는 같은 yaml (0.65 키 있음) 에서도 0.45 (키 무시)', [x[1] for x in fo.sent] == [0.45, 0.45])

# Q3 교차로 clip 이 1번째에도: 경계 -0.50 → 0.45 (0.65 목표 -0.65 가 교차로 안), 경계 -0.60 → 0.55, 경계 -0.10 → 거부
res = {}
for edge, want in ((-0.5, 0.45), (-0.6, 0.55), (-0.2, 0.15)):
    f = mk(NEW, P_NEW, my_id=2)
    f.junc = (lambda e: (lambda x, y: x < e))(edge)
    tick(f, upto=22)
    res[edge] = f.sent
    check(f'(Q3) 1번째 0.65 목표가 교차로 안 (경계 {edge:.2f}) → 경계 앞 {want:.2f} m 로 줄여 보냄 {f.sent}',
          len(f.sent) == 1 and abs(f.sent[0][1] - want) < 1e-6 and f.log.any(f'경계 앞까지 0.65 → {want:.2f} m'), str(f.sent))
fo = mk(OLD, P_OLD, my_id=2)
fo.junc = lambda x, y: x < -0.5
tick(fo, upto=22)
check(f'(Q3) 비교: OLD 는 경계 -0.50 에서 0.45 그대로 (교차로 밖) {fo.sent}', fo.sent and fo.sent[0][1] == 0.45 and not fo.log.any('경계 앞까지'))
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: x < -0.1
tick(f, upto=40)
tries = [m for l, m in f.log.msgs if '사전 점검 불통과' in m and '교차로 안' in m]
check('(Q3) 경계 -0.10 → 줄인 거리 0.05 < 0.1 → 1번째도 거부 (20 s·36 s 두 번, 후진 0, 1번째로 남음)',
      not f.sent and len(tries) == 2 and f._swap_steps == 0, str(tries))
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: x < -0.5
tick(f, upto=21); step_success(f, 0.45); tick(f, upto=44)
check(f'(Q3) clip 된 1번째 (0.45) 뒤 2번째: 지금 자리 -0.45 가 경계 -0.50 바로 앞 → 0.05 < 0.1 거부 {f.sent}',
      len(f.sent) == 1 and f._swap_steps == 1, str(f.sent))

# Q4 후방 막힘: 0.65 로 사전 검사 → 막히면 안 보냄, 풀리면 0.65
f = mk(NEW, P_NEW, my_id=2)
rec_rear(f)
f.rear = True
tick(f, upto=30)
blk = list(f.sent)
f.rear = False
tick(f, upto=40)
check(f'(Q4) 후방 lethal → 1번째 안 보냄 (사전 검사 거리 {sorted(set(f.rear_d))}), 풀린 뒤 {f.sent} (0.65, 아직 1번째)',
      not blk and f.log.any('후방 0.2 m lethal') and 0.65 in f.rear_d and f.sent and f.sent[0][1] == 0.65 and f._swap_steps == 1,
      str(f.sent))

# Q5 누적 상한 (기준점 = 최초 순환 검출 자리, P2-2): 1번째도 상한이 남긴 만큼만
cases = (((0.6, 0.0), 0, 0.55), ((1.08, 0.0), 0, None), ((0.65, 0.0), 1, 0.45), ((0.8, 0.0), 1, 0.35), ((1.1, 0.0), 1, None))
for anc, steps, want in cases:
    g = mk(NEW, P_NEW, my_id=2)
    g._swap_pair = (1, 2); g._swap_anchor = anc; g._swap_partner_anchor = (1.8, 0.0, math.pi); g._swap_steps = steps
    tick(g, upto=25)
    got = g.sent[0][1] if g.sent else None
    check(f'(Q5) 기준점에서 이미 {anc[0]:.2f} m, 센 후진 {steps}회 → 상한 1.15 가 남긴 거리 → {want} (보냄 {got})',
          (got is None and want is None and g.log.any('누적 상한 1.15 m 소진')) or (got is not None and want is not None
                                                                                 and abs(got - want) < 1e-6), str(g.sent))
# d12 형 (P2-2): 최초 검출 자리에서 예전 [V2 cycle] BackUp 0.46 m 뒤 → 1번째 min(0.65, 1.15-0.46) = 0.65 → 누적 1.11, 2번째 0.04 < 0.1 없음
g = mk(NEW, P_NEW, my_id=2)
g._swap_pair = (1, 2); g._swap_anchor = (0.46, 0.0); g._swap_partner_anchor = (1.8, 0.0, math.pi); g._swap_steps = 0
tick(g, upto=21); step_success(g, 0.65); tick(g, upto=100)
check(f'(Q5) d12 형: 기준점에서 0.46 m 뒤 → 1번째 0.65 (누적 1.11 m), 2번째는 상한 남은 0.04 < 0.1 로 없음 {g.sent}',
      [x[1] for x in g.sent] == [0.65] and g.log.any('누적 상한 1.15 m 소진'), str(g.sent))
g = mk(NEW, dict(P_NEW, cycle_swap_max_steps=1), my_id=2)
tick(g, upto=21); step_success(g, 0.65); tick(g, upto=100)
check(f'(Q5) max_steps 1: 상한 0.70 m, 1번째 0.65 만 {g.sent}', [x[1] for x in g.sent] == [0.65] and g.log.any('상한 1회 소진'))
g = mk(NEW, dict(P_NEW, cycle_swap_max_steps=3), my_id=2)
tick(g, upto=21); step_success(g, 0.65); tick(g, upto=43); step_success(g, 0.45); tick(g, upto=66); step_success(g, 0.45)
tick(g, upto=150)
check(f'(Q5) max_steps 3: 0.65·0.45·0.45 (상한 1.60 m) {g.sent}', [x[1] for x in g.sent] == [0.65, 0.45, 0.45], str(g.sent))

# Q6 1번째가 못 움직이면 (세지 않음) 다음 시도도 0.65, 0.1 m+ 움직인 중단은 1회로 세어 다음은 0.45
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
f._backup_state = 'failed'; f._backup_fail_why = 'BackUp 목표 거부됨'
tick(f, upto=60)
check(f'(Q6) 1번째 실패 (이동 0) → 세지 않음, 상대 순번 16 s 뒤 다시 1번째 0.65 {f.sent}',
      len(f.sent) >= 2 and f.sent[0][1] == 0.65 and f.sent[1][1] == 0.65 and f._swap_steps == 1, str(f.sent))
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
step_success(f, 0.2); f._backup_state = 'failed'; f._backup_fail_why = 'stop-and-go 취소'
tick(f, upto=60)
check(f'(Q6) 1번째가 0.20 m 가고 중단 → 1회로 셈, 다음은 0.45 (상한 남은 0.95) {f.sent}',
      len(f.sent) == 2 and f.sent[0][1] == 0.65 and f.sent[1][1] == 0.45 and f._swap_steps == 2, str(f.sent))

# Q7 우선 쪽 (passer, my_id 1) 이 대신 비킬 때도 그 로봇의 1번째는 0.65
f = mk(NEW, P_NEW, my_id=1)
tick(f, upto=30)
check(f'(Q7) passer 가 28~29 s 에 대신 비킴 → 1번째 0.65 {f.sent}', f.sent and f.sent[0][1] == 0.65 and 28.0 <= f.sent[0][0] <= 29.0,
      str(f.sent))

# Q8 C 필터: 상대 goal 이 뒤 0.6 m → 거부 (그대로) / 앞 0.3 m → 0.65 허용
f = mk(NEW, P_NEW, my_id=2, ppath=[(1.4, 0.0), (0.8, 0.0), (0.2, 0.0), (-0.6, 0.0)])
tick(f, upto=40)
fa = mk(NEW, P_NEW, my_id=2, ppath=[(1.4, 0.0), (0.8, 0.0), (0.3, 0.0)])
tick(fa, upto=22)
check('(Q8) C 필터: 상대 goal 뒤 0.6 m → 거부 / 앞 0.3 m → 0.65', not f.sent and f.log.any('쪽으로 다가감')
      and fa.sent and fa.sent[0][1] == 0.65, f'{f.sent} {fa.sent}')
# 관찰 (판정 아님): C 필터는 끝점만 본다 — 상대 goal 이 뒤 0.3 m 면 0.65 는 goal 을 지나 0.35 m 뒤에서 멈춰 '멀어짐' 으로 통과,
#   0.45 는 0.15 m 앞이라 거부. 끝점 판정이 goal 을 넘어가는 후진을 허용하는 범위가 뒤 ≤ 0.225 m → ≤ 0.325 m 로 넓어진다.
obs = {}
for P_, mod, tag in ((P_NEW, NEW, 'NEW'), (P_OLD, OLD, 'OLD')):
    o = mk(mod, P_, my_id=2, ppath=[(1.4, 0.0), (0.8, 0.0), (0.2, 0.0), (-0.3, 0.0)])
    tick(o, upto=22)
    obs[tag] = o.sent
print(f'INFO (Q8 관찰) 상대 goal 뒤 0.30 m: NEW {obs["NEW"]} / OLD {obs["OLD"]} — C 필터 끝점 판정 (goal 을 넘어가는 후진 허용)')

# Q9 맞바꿈 밖 후퇴 무영향: 새 키를 읽는 곳은 _v2_swap_step_tick·__init__ 뿐, 그 밖 함수는 OLD 와 AST 동일
src_new, src_old = open(NEW_P, encoding='utf-8').read(), open(OLD_P, encoding='utf-8').read()
tn, to = ast.parse(src_new), ast.parse(src_old)


def funcs(tree):
    out = {}
    for n in ast.walk(tree):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out.setdefault(n.name, []).append(ast.dump(n))
    return out


fnn, fno = funcs(tn), funcs(to)
users = sorted({n.name for n in ast.walk(tn) if isinstance(n, ast.FunctionDef)
                and any(isinstance(c, ast.Attribute) and c.attr == 'cycle_swap_first_step_m' for c in ast.walk(n))
                or (isinstance(n, ast.FunctionDef) and 'cycle_swap_first_step_m' in ast.get_source_segment(src_new, n))})
changed = sorted(k for k in set(fnn) | set(fno) if fnn.get(k) != fno.get(k))
check(f'(Q9) 새 키를 쓰는 함수 {users}, OLD 대비 바뀐 함수 {changed} (그 밖 — _backup_send·순환 후진·unwedge·push·standoff·'
      f'곡선 후퇴·교차로 탈출·_swap_clip_to_junction·_swap_step_blocked — 동일)',
      users == ['__init__', '_v2_swap_step_tick'] and changed == ['__init__', '_v2_swap_step_tick'], f'{users} {changed}')


def strip_init(tree):
    for n in ast.walk(tree):
        if isinstance(n, ast.FunctionDef) and n.name == '__init__' and any(
                isinstance(c, ast.Constant) and c.value == 'cycle_swap_gate_enable' for c in ast.walk(n)):
            return [ast.dump(s) for s in n.body if 'cycle_swap_first_step_m' not in ast.dump(s)]


check('(Q9) __init__ 은 새 키 선언·읽기 두 줄만 다르다', strip_init(tn) == strip_init(to))
cls_new = [n for n in tn.body if isinstance(n, ast.ClassDef) and n.name == 'FleetDecisionNode'][0]
cls_old = [n for n in to.body if isinstance(n, ast.ClassDef) and n.name == 'FleetDecisionNode'][0]
an = [ast.dump(s) for s in cls_new.body if isinstance(s, ast.Assign)]
ao = [ast.dump(s) for s in cls_old.body if isinstance(s, ast.Assign)]
check('(Q9) 클래스 기본값은 cycle_swap_first_step_m = -1.0 한 줄만 추가', [x for x in an if x not in ao] ==
      [ast.dump(ast.parse('cycle_swap_first_step_m = -1.0').body[0])] and all(x in an for x in ao))
check('(Q9) 코드 기본값 선언 -1.0', 'declare_parameter("cycle_swap_first_step_m", -1.0)' in src_new)
bad = []
for fnode in ast.walk(tn):
    if isinstance(fnode, ast.FunctionDef) and fnode.name == '_v2_swap_step_tick':
        for c in ast.walk(fnode):
            if isinstance(c, ast.Call) and (isinstance(c.func, ast.IfExp)
                                             or (isinstance(c.func, ast.Name) and c.func.id == 'getattr' and len(c.args) >= 2
                                                 and isinstance(c.args[1], ast.IfExp))):
                bad.append(c.lineno)
check('(Q9) _v2_swap_step_tick 에 warn/error 를 조건으로 고르는 호출 없음 (severity trap)', not bad, str(bad))

# ========================================================================
print()
md5 = lambda p: hashlib.md5(open(p, 'rb').read()).hexdigest()[:8]
print('md5 NEW', md5(NEW_P), 'OLD', md5(OLD_P), 'yaml NEW', md5(NEW_Y))
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
