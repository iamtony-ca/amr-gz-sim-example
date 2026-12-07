#!/usr/bin/env python3
# [10-06 사용자 "abnormal 은 최소 이동"] 후퇴 상한 0.45 m 통일 단위 시험 — sim·ROS spin 없음.
#   NEW = amhs fleet_decision_node.py + config/fleet_decision.yaml
#   OLD = fleet_decision_node_bk261006b.py + config/fleet_decision_bk261006.yaml
#   python3 test_min045.py   (ROS 환경 source 필요: rclpy·robot_interfaces·nav2_msgs import)
#   방식은 test_d21a.py 와 같다: 노드 메서드를 가짜 self(Fake) 에 붙여 실제 코드 경로로 부른다.
#   파라미터는 노드 소스의 declare_parameter 기본값 + yaml 값을, 소스의 `self.X = conv(gp("name"))` 대응대로 넣는다 (손으로 옮겨 적지 않음).
#   (6) escape planner 는 빌드 없이 tryEscapePlan 의 길이 식만 파이썬으로 옮긴 모델 — 소스에 그 식이 그대로 있는지 먼저 확인한다.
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
NEW_P, OLD_P = A + 'fleet_decision_node.py', A + 'fleet_decision_node_bk261006b.py'
NEW_Y, OLD_Y = C + 'fleet_decision.yaml', C + 'fleet_decision_bk261006.yaml'
ESC = AMHS + 'navigation/amr_navigation2/ammr_navfn_escape_planner/src/navfn_planner.cpp'
NAV_NEW = AMHS + 'navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml'
NAV_OLD = AMHS + 'navigation/amr_navigation2/amr_bringup/params/nav2_params_bk261006.yaml'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(NEW_P, 'fd_new')
OLD = load(OLD_P, 'fd_old')


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


# ------------------------------------------------------------------ 파라미터: 소스 기본값 + yaml → 노드 속성
def node_params(src_path, yaml_path):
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
P_OLDNODE_NEWYAML = node_params(OLD_P, NEW_Y)
KEYS = ('cycle_backoff_m', 'retreat_min_m', 'retreat_max_m', 'push_retreat_m', 'unwedge_dist_m', 'junction_escape_m',
        'standoff_retreat_m', 'yield_backoff_m', 'retreat_need_enable', 'slow_wait_min_dist', 'slow_wait_min_body',
        'slow_wait_speed', 'retreat_body_r_m', 'retreat_clear_margin_m', 'retreat_path_look_m', 'yield_goal_max_m')
print('파라미터 NEW:', {k: P_NEW[k] for k in KEYS})
print('파라미터 OLD:', {k: P_OLD[k] for k in KEYS})


class Log:
    def __init__(self):
        self.msgs = []

    def __getattr__(self, n):
        if n in ('info', 'warn', 'warning', 'error', 'debug', 'fatal'):
            return lambda m, *a, **k: self.msgs.append((n, m))
        raise AttributeError(n)


class Fake:
    """가짜 self. 인스턴스에 없는 이름은 노드 클래스에서 찾아 bind 한다 (test_d21a.py 와 같은 방식)."""

    def __init__(self, cls, params, **kw):
        object.__setattr__(self, '_cls', cls)
        self.t_ns = 1000 * 10**9
        self.pose = (0.0, 0.0, 0.0)
        self.log = Log()
        self.states = []
        self.my_id = 1
        self._cached_agents = {}
        self._own_hist = []
        self._passed_goals = []
        self._plan_retreat_why = ''
        self._yield_cands_why = ''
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

    def _ang_wrap(self, a):
        return math.atan2(math.sin(a), math.cos(a))


RES = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'} {name}{'  — ' + detail if detail else ''}")


def NS(**k):
    return types.SimpleNamespace(**k)


def agent(mid, x, y, yaw, path=()):
    pose = NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))
    return NS(machine_id=mid, current_pose=pose,
              truncated_path=NS(poses=[NS(pose=NS(position=NS(x=px, y=py, z=0.0))) for px, py in path]))


# 나는 (0,0) heading 0, 후퇴 방향은 -x. clear = 2×0.32 + 0.1 = 0.74 m.
SCEN = {
    'none':      {},                                                  # 이웃 앞길 없음
    'cross038':  {2: agent(2, 0.38, -1.0, math.pi / 2)},              # 이웃 앞길이 x=0.38 세로선 → 0.4 m 물러나면 빠짐
    'cross020':  {2: agent(2, 0.20, -1.0, math.pi / 2)},              # x=0.20 세로선 → 0.6 m 필요 (상한 0.45 초과)
    'headon10':  {2: agent(2, 1.0, 0.0, math.pi)},                    # 같은 차선 정면 1.0 m, 앞길이 나를 지나 뒤로 → 못 빠짐, 몸체에서 멀어짐
    'headon07':  {2: agent(2, 0.7, 0.0, math.pi)},                    # 같은 차선 정면 0.7 m
    'follower':  {2: agent(2, -1.0, 0.0, 0.0)},                       # 뒤따라오는 로봇 (뒤로 가면 가까워짐)
}
H_LONG = [(t, -3.0 + 0.1 * t, 0.0) for t in range(31)]               # +x 로 3 m 달려 (0,0) 에 왔다

# ======================================================================== (2) _retreat_need
print('\n=== (2) _retreat_need (방향 = 바로 뒤 -x)')
NEED = {}
for sc, exp_new, exp_old in [('none', 0.3, 0.3), ('cross038', 0.4, 0.4), ('cross020', 0.3, 0.6),
                             ('headon10', 0.45, 1.0), ('follower', 0.3, 0.3)]:
    r = {}
    for tag, mod, P in (('NEW', NEW, P_NEW), ('OLD', OLD, P_OLD)):
        f = Fake(node_cls(mod), P, _cached_agents=SCEN[sc])
        r[tag] = f._cls._retreat_need(f, f.pose, -1.0, 0.0)
    NEED[sc] = r['NEW'][0]
    check(f"(2) {sc}: NEW need {r['NEW'][0]:.3f} (이웃 {r['NEW'][1]}) 기대 {exp_new} / OLD {r['OLD'][0]:.3f} 기대 {exp_old}",
          abs(r['NEW'][0] - exp_new) < 1e-6 and abs(r['OLD'][0] - exp_old) < 1e-6 and r['NEW'][0] <= 0.45 + 1e-9)
print('  → 상한 초과 시: headon(몸체에서 멀어짐) = max 0.45 반환, cross020(옆을 지나는 앞길) / follower = min 0.3 반환 (gap 규칙)')
# gap 규칙 문턱: gap(max) > gap(0) + 0.3. 상한 0.45 에서는 몸체 방향이 후퇴 방향과 거의 일직선일 때만 성립 → 측면 이웃은 min 으로 떨어진다
f = Fake(node_cls(NEW), P_NEW, _cached_agents=SCEN['cross020'])
g0 = math.hypot(0.2, 1.0); g45 = math.hypot(0.65, 1.0)
print(f'  (참고) cross020 gap(0)={g0:.3f} gap(0.45)={g45:.3f} → 증가 {g45 - g0:.3f} < 0.3 → min 0.3 (OLD 는 루프가 0.6 에서 빠짐)')

# ======================================================================== (1) _v2_cycle_tick 직선 BackUp 거리
print('\n=== (1) _v2_cycle_tick 순환 끊기 직선 BackUp 거리 (_backup_send 시점의 yield_backoff_m)')


def cycle_run(mod, P, scen, **over):
    cls = node_cls(mod)
    f = Fake(cls, P, _cached_agents=SCEN[scen], _own_hist=H_LONG)
    now = Time(nanoseconds=f.t_ns)
    f.__dict__.update(dict(
        v2_enable=True, cycle_detect_enable=True, _cycle_backoff_active=False, _cycle_backoff_static=False,
        _backup_state='idle', nav_stop_complete_=True, is_processing_agent_pause=True, _v2_mode='pause',
        is_processing_last_goal_occupied_pause=False, is_processing_goal_occupied_pause=False,
        _cycle_sig=(1, 2, 3), _cycle_since=now - Duration(seconds=100.0), _cycle_done={}, _cycle_failed_sig=None, _cycle_gate_retry_at=None))
    f.__dict__.update(over)
    f._op_frozen = lambda: False
    f._op_may = lambda *a: True
    f._retreat_gate_check = lambda *a: True       # [10-06 P4] 순환 tick 이 gate 를 먼저 본다 (이 시험은 gate 허용 가정)
    f._detect_cycle = lambda now: [1, 2, 3]
    f._cycle_rank = lambda chain: 0
    cap = []
    f._backup_send = lambda now, dist=None: cap.append(f.yield_backoff_m if dist is None else dist)
    saved = f.yield_backoff_m
    cls._v2_cycle_tick(f)
    return (cap[0] if cap else None), f.yield_backoff_m == saved, [s for s in f.states if 'BACKOFF' in s]


for sc in ('none', 'cross038', 'cross020', 'headon10', 'follower'):
    dn, rn, sn = cycle_run(NEW, P_NEW, sc)
    do, ro, _ = cycle_run(OLD, P_OLD, sc)
    dy, _, _ = cycle_run(OLD, P_OLDNODE_NEWYAML, sc)
    exp = min(0.45, NEED[sc])
    check(f'(1) {sc}: NEW {dn} (기대 min(0.45, need {NEED[sc]}) = {exp}) / OLD node+OLD yaml {do} (기대 1.2) '
          f'/ OLD node+NEW yaml {dy}', dn is not None and abs(dn - exp) < 1e-6 and dn <= 0.45 + 1e-9
          and abs(do - 1.2) < 1e-9 and rn and ro, f'state {sn}')
dn, _, _ = cycle_run(NEW, P_NEW, 'none', retreat_need_enable=False)
check(f'(1) retreat_need_enable=false: NEW {dn} (기대 0.45 = min(cycle_backoff 0.45, retreat_max 0.45))', abs(dn - 0.45) < 1e-9)
dn, _, _ = cycle_run(NEW, P_NEW, 'none', cycle_backoff_m=1.2)
check(f'(1) yaml 이 옛 1.2 로 돌아가도 NEW 코드는 retreat_max·need 로 자른다: {dn} (기대 0.3)', abs(dn - 0.3) < 1e-9)
dn, _, st = cycle_run(NEW, P_NEW, 'none')
check(f'(1) [10-06 수정] 공지 문자열은 실제로 보내는 거리 ({dn:.2f} m) 를 적는다', any(f'BACKOFF {dn:.2f}' in s for s in st),
      f'실제 {dn} m, 공지 {st}')

# ======================================================================== (3) _retreat_along_history / unwedge
print('\n=== (3) 후퇴 기동 거리: junction-escape / push / standoff (_retreat_along_history), unwedge (_v2_unwedge_tick)')


def rah(mod, P, scen, dist_attr, away, bt):
    cls = node_cls(mod)
    f = Fake(cls, P, _cached_agents=SCEN[scen], _own_hist=H_LONG,
             _passed_goals=[(-5.0, 0.0, 0.0), (-1.5, 0.3, 0.0)], _maneuver=None, _backup_state='idle',
             current_robot_status='DRIVING', _yield_bt_fail_t=None)
    f._op_gate = lambda *a: True
    f._retreat_gate_check = lambda *a: True
    f._yield_bt_ready = lambda now: bt
    f._yield_target_ok = lambda me, x, y: True
    f._goal_occupied_by_agent = lambda x, y: False
    got = {}
    f._maneuver_next = lambda: got.setdefault('steps', list(f._maneuver['steps']))
    f._yield_publish = lambda now, cand: got.setdefault('cands', list(f._yield_cands)) is not None
    ok = cls._retreat_along_history(f, Time(nanoseconds=f.t_ns), getattr(f, dist_attr), away)
    if 'steps' in got:
        dists = [v for k, v in got['steps'] if k != 'spin']
        return ok, max(dists), f"steps {[(k, round(v, 3)) for k, v in got['steps']]}"
    if 'cands' in got:
        dists = [math.hypot(c[0], c[1]) for c in got['cands']]
        return ok, max(dists), f"BT 후보 {[(round(c[0], 3), round(c[1], 3)) for c in got['cands']]}"
    return ok, None, f"계획 없음: {f._plan_retreat_why} {f._yield_cands_why} {f.log.msgs[-1:]}"


for rule, attr, away in (('junction-escape', 'junction_escape_m', None),
                         ('push', 'push_retreat_m', (0.7, 0.0)),
                         ('standoff', 'standoff_retreat_m', (0.7, 0.0))):
    for sc in ('none', 'headon07'):
        for bt in (False, True):
            okn, dn, txt_n = rah(NEW, P_NEW, sc, attr, away, bt)
            oko, do, txt_o = rah(OLD, P_OLD, sc, attr, away, bt)
            check(f"(3) {rule} {sc} {'BT 곡선' if bt else '직선 기동'}: NEW 최대 {dn and round(dn, 3)} ≤ 0.45 "
                  f"(OLD {do and round(do, 3)})", okn and dn is not None and dn <= 0.45 + 1e-6,
                  f'NEW {txt_n} | OLD {txt_o}')


def unwedge(mod, P, rear_free):
    cls = node_cls(mod)
    f = Fake(cls, P, v2_enable=True, unwedge_enable=True, _unwedge_active=False, _backup_state='idle',
             nav_stop_complete_=True, _yield_active=False, is_processing_agent_pause=False,
             is_processing_replan_pause=False, is_processing_goal_occupied_pause=False,
             is_processing_last_goal_occupied_pause=False, current_robot_status='RECOVERY_RUNNING',
             _unwedge_last=None, _unwedge_anchor=None, _unwedge_tries=0, _unwedge_exhausted_at=None)
    f._op_frozen = lambda: False
    f._op_may = lambda *a: True
    f._stuck_sec = lambda now, dist_m=0.3: 999.0
    f._line_my_turn = lambda now: True
    f._publish_pause = lambda *a, **k: None
    f._map_free = lambda x, y, c=None: rear_free or x > 0
    f._path_free = lambda x0, y0, x1, y1: True
    cap = []
    f._backup_send = lambda now, dist=None: cap.append(('backup', f.yield_backoff_m))
    f._drive_send = lambda d: cap.append(('drive', d))
    cls._v2_unwedge_tick(f)
    return cap


for rear_free in (True, False):
    n, o = unwedge(NEW, P_NEW, rear_free), unwedge(OLD, P_OLD, rear_free)
    check(f"(3) unwedge 후방 {'빔' if rear_free else '막힘'}: NEW {n} ≤ 0.45 / OLD {o}",
          n and n[0][1] <= 0.45 + 1e-9 and o and abs(o[0][1] - 0.7) < 1e-9)

# ======================================================================== (4) _yield_candidates + _shorten_retreats
print('\n=== (4) _yield_candidates (+_shorten_retreats) — 정면 차단 상대')


def ycands(mod, P, scen, away, goals):
    cls = node_cls(mod)
    f = Fake(cls, P, _cached_agents=SCEN.get(scen, scen) if isinstance(scen, str) else scen,
             _own_hist=H_LONG, _passed_goals=goals)
    f._yield_target_ok = lambda me, x, y: True
    f._goal_occupied_by_agent = lambda x, y: False
    out = cls._yield_candidates(f, away)
    d0 = math.hypot(*away)
    rows = [(round(c[0], 3), round(c[1], 3), round(math.hypot(c[0], c[1]), 3),
             round(math.hypot(away[0] - c[0], away[1] - c[1]) - d0, 3), c[3]) for c in out]
    return rows, f._yield_cands_why


GOALS = [(-5.0, 0.0, 0.0), (-1.5, 0.3, 0.0)]
side_stop = {2: agent(2, 0.7, 0.0, math.pi / 2)}                     # 정면 0.7 m 에 옆을 보고 선 상대 (앞길이 내 몸과 안 겹침)
for name, scen in (('정면 대치(앞길이 나를 지남)', 'headon07'), ('정면 정지·옆 방향', side_stop), ('이웃 정보 없음', 'none')):
    n, wn = ycands(NEW, P_NEW, scen, (0.7, 0.0), GOALS)
    o, _ = ycands(OLD, P_OLD, scen, (0.7, 0.0), GOALS)
    print(f'  {name}\n    NEW (x, y, 거리, 멀어짐, 출처) {n}\n    OLD {o}')
    check(f'(4) {name}: NEW 후보 {len(n)}개, 최대 {max(r[2] for r in n) if n else None} ≤ 0.45, 모두 멀어짐 > 0 '
          f'(OLD 최대 {max(r[2] for r in o) if o else None})',
          n and all(r[2] <= 0.45 + 1e-6 for r in n) and all(r[3] > 0 for r in n), wn)
# [관찰] 멀어짐 검사는 줄이기 **전** 점으로 한다 — 상대가 뒤-옆이면 줄인 점이 상대 쪽으로 갈 수 있다 (OLD 도 같은 코드)
bl = {2: agent(2, -0.8, 0.5, math.pi / 2)}
n, wn = ycands(NEW, P_NEW, bl, (-0.8, 0.5), [(-5.0, 0.0, 0.0)])
o, _ = ycands(OLD, P_OLD, bl, (-0.8, 0.5), [(-5.0, 0.0, 0.0)])
print(f'  [관찰] 상대 뒤-왼쪽 (-0.8,0.5), 지나온 goal 5 m 뒤\n    NEW {n}  why={wn}\n    OLD {o}')
check('(4) [10-06 수정] 줄인 뒤 멀어짐이 음수인 후보는 NEW 에서 빠진다 (OLD 는 남음)',
      all(r[3] > 0 for r in n) and o and o[0][3] < 0 and '줄인 뒤 멀어짐 부족' in (wn or ''), f'NEW {n} why={wn} / OLD {o[:1]}')

# ======================================================================== (5) 감속 대기 → 정지 판정
print('\n=== (5) 감속 대기 정지 판정 (소스의 조건식을 그대로 eval)')


def src_expr(path, marker, kind):
    lines = open(path, encoding='utf-8').read().split('\n')
    if kind == 'stop':
        i = [k for k, l in enumerate(lines) if marker in l][0]
        s = lines[i].strip()
        assert s.startswith('if ') and s.endswith(':'), s
        return s[3:-1], i + 1
    i = [k for k, l in enumerate(lines) if l.strip().startswith(marker)][0]
    j, buf = i, ''
    while True:
        buf += ' ' + lines[j].strip()
        if buf.count('(') == buf.count(')'):
            break
        j += 1
    return buf.split('=', 1)[1].strip(), i + 1


STOP_M = 'if dist <= self.slow_wait_min_dist or bdist <= self.slow_wait_min_body:'
for tag, p in (('NEW', NEW_P), ('OLD', OLD_P)):
    e1, l1 = src_expr(p, STOP_M, 'stop')
    e2, l2 = src_expr(p, 'far = (self.slow_wait_speed', 'far')
    print(f'  {tag} stop (line {l1}): {e1}\n  {tag} far  (line {l2}): {e2}')


def stop(path, P, d, b):
    e, _ = src_expr(path, STOP_M, 'stop')
    return eval(e, {}, {'self': NS(**P), 'dist': d, 'bdist': b})


def far(path, P, d, b):
    e, _ = src_expr(path, 'far = (self.slow_wait_speed', 'far')
    return eval(e, {}, {'self': NS(**P), 'dist': d, 'bdist': b})


# [10-06 D25] NEW = hit 1.8 / body 2.2, OLD = 0.9 / 1.2
for d, b, en, eo in ((1.1, 1.6, True, False), (1.3, 1.4, True, False), (1.3, 1.6, True, False),
                     (0.8, 2.0, True, True), (1.8, 2.3, True, False), (1.81, 2.21, False, False),
                     (1.9, 2.1, True, False), (2.5, 3.0, False, False)):
    sn, so = stop(NEW_P, P_NEW, d, b), stop(OLD_P, P_OLD, d, b)
    check(f'(5) hit {d} / body {b}: NEW {"stop" if sn else "slow 계속"} (기대 {"stop" if en else "slow"}) / '
          f'OLD {"stop" if so else "slow 계속"} (기대 {"stop" if eo else "slow"})', sn == en and so == eo)
grid = [x * 0.05 for x in range(0, 61)]
bad = [(d, b) for d in grid for b in grid
       if far(NEW_P, P_NEW, d, b) == stop(NEW_P, P_NEW, d, b) and P_NEW['slow_wait_speed'] > 0]
check(f"(5) far(감속 진입) 와 stop(감속 중 정지) 은 정확한 여집합 (0~3 m 격자 {len(grid)**2}점, slow_wait_speed {P_NEW['slow_wait_speed']})",
      not bad, f'불일치 {bad[:5]}')

# ======================================================================== (6) escape planner 길이 (C++ 모델)
print('\n=== (6) ammr_navfn_escape_planner tryEscapePlan 직선 길이 (빌드 없이 식 모델)')
cpp = open(ESC, encoding='utf-8').read()
need_src = ['const double len_a = escape_max_len_ > 0.0 ? std::min(std::fabs(lon), escape_max_len_) : std::fabs(lon);',
            'double len = std::min(free_d, std::max(d_rot + escape_margin_, escape_min_straight_));',
            'len = std::min(len, escape_max_len_);',
            'if (sweepFree(sx, sy, yaw, dir, std::fabs(lon)) >= std::fabs(lon) - 0.5 * costmap_->getResolution()) {']
check('(6) 소스에 모델로 옮긴 식이 그대로 있다', all(s in cpp for s in need_src),
      str([s[:40] for s in need_src if s not in cpp]))


def esc_params(path):
    p = yaml.safe_load(open(path))['planner_server']['ros__parameters']['RecoveryGridBased2']
    return dict(max_dist=p['escape_max_dist'], step=p['escape_step'], margin=p['escape_margin'],
                min_straight=p['escape_min_straight'], max_len=p.get('escape_max_len', -1.0))


def esc_b(P, d_rot, free_d):
    """(b) 처음 회전 가능 지점 d_rot, 직선 sweep 자유 거리 free_d (escape_max_dist + margin 까지 잼)."""
    ln = min(free_d, max(d_rot + P['margin'], P['min_straight']))
    if P['max_len'] > 0.0:
        ln = min(ln, P['max_len'])
    return ln


def esc_a(P, lon, sweep_free_to):
    """(a) goal 이 직선 위 lon. sweep_free_to = 그 방향 실제 자유 거리. 실패하면 None → (b) 로."""
    la = min(abs(lon), P['max_len']) if P['max_len'] > 0.0 else abs(lon)
    # [10-06 수정] 받아들이기는 직선 전체(|lon|)로, 내보내기만 la
    return la if min(sweep_free_to, abs(lon)) >= abs(lon) - 0.5 * 0.05 else None


EN, EO = esc_params(NAV_NEW), esc_params(NAV_OLD)
print(f'  NEW {EN}\n  OLD {EO}')
for desc, fn, args, exp_n, exp_o in [
        ('(b) d_rot 0.2, 앞 자유 1.65 (최소 직선 0 → 회전 가능 지점 + 0.15 만)', esc_b, (0.2, 1.65), 0.35, 0.5),
        ('(b) d_rot 0.05, 앞 자유 1.65', esc_b, (0.05, 1.65), 0.2, 0.5),
        ('(b) d_rot 0.6, 앞 자유 1.65', esc_b, (0.6, 1.65), 0.45, 0.75),
        ('(b) d_rot 0.2, 앞 자유 0.30 (자유 거리가 더 짧음)', esc_b, (0.2, 0.30), 0.30, 0.30),
        ('(a) goal 직선 위 1.5 m, 길 빔', esc_a, (1.5, 9.9), 0.45, 1.5),
        ('(a) goal 직선 위 1.5 m, 1.0 m 에 장애물 → (b) 로', esc_a, (1.5, 1.0), None, None)]:
    n, o = fn(EN, *args), fn(EO, *args)
    check(f'(6) {desc}: NEW {n} (기대 {exp_n}) / OLD {o} (기대 {exp_o})',
          (n is None and exp_n is None or n is not None and abs(n - exp_n) < 1e-9)
          and (o is None and exp_o is None or o is not None and abs(o - exp_o) < 1e-9))
print('  (참고) d_rot 0.6 → 0.45 에서 끝나면 그 자리도 회전 불가 → 다음 회복 주기에 escape 가 다시 돌아 d_rot 0.15 → 0.45 직선 (2주기)')
print('  (참고) (a) 1.0 m 장애물: 예전처럼 (a) 실패 → (b) 회전 가능 지점으로 (10-06 검토 반영)')

# ========================================================================
print()
md5 = lambda p: hashlib.md5(open(p, 'rb').read()).hexdigest()[:8]
print('md5 NEW', md5(NEW_P), 'OLD', md5(OLD_P), 'yaml NEW', md5(NEW_Y), 'OLD', md5(OLD_Y), 'escape cpp', md5(ESC))
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
