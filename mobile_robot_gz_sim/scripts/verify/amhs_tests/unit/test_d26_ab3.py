#!/usr/bin/env python3
# [10-07 D26-A swap3] test_d26_ab.py 의 사본 — NEW = staged_1006/AB3/fleet_decision_node.py (P1-1 clip·P2-1·P2-2·P2-3·P4).
#   원본 대비 바뀐 기대 3건 (의도된 동작 변경): (종합) 교차로 안 목표 → 경계 앞 clip (P1-1) — 원래 기대는 경계 -0.10 으로 옮겨 유지,
#   (hold) READY→RECEIVED_GOAL 은 같은 명령 내부 출발이라 정지 유지 계속 (P2-1), (RR1) 기억이 10점 시야 끝이면 출처 'mem-horizon' (P4).
#   (S3) 절이 새 회귀 시험. AB (수정 전, ad089d2b) 를 함께 불러 예전 동작과 나란히 본다.
# [10-06 사용자 D26 A·B (Q25·Q26·Q27)] fleet_decision_node 맞바꿈 후진 (A + C 필터) · READY TYPE_12 pause · blocker 반경 단위 시험 — sim·ROS spin 없음.
#   NEW = staged_1006/AB/fleet_decision_node.py + staged_1006/AB/fleet_decision.yaml (새 키 켬)
#   OFF = NEW 노드 + amhs config/fleet_decision.yaml (새 키 없음 → 코드 기본값 = 꺼짐)
#   OLD = staged_1006/fleet_decision_node.py (D26-D, 4b12187a) + amhs config/fleet_decision.yaml
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_ab.py   (ROS 환경 source 필요: rclpy·robot_interfaces·nav2_msgs import)
#   방식은 test_d23_p7.py / test_d26_dfix.py 와 같다: 노드 메서드를 가짜 self(Fake) 에 붙여 실제 코드 경로로 부른다.
#   _v2_cycle_tick·_detect_cycle·_cycle_blocker_of·retreat gate·_backup_send·_op_gate 는 실제 코드. 정지 시간(_stuck_sec·_agent_stuck_sec)·
#   후방 lethal·교차로 판정·BackUp 액션 서버만 스텁.
#   (A)  설계 A (a)~(l) + 종합 추가 (상대 TYPE_10 불발, 교차로 목표 거부, 재전송 뒤 누적 상한, RECOVERY 불허, 상대 goal 쪽 거부,
#        STOP 뒤 unwedge/push 가 swap gate 를 못 씀), 우선순위 (vacater 만 / 막히면 8 s 뒤 상대), 정지 유지·해제, 100 s 시계 정지
#   (B)  B1 (READY TYPE_12 → pause), B-blocker (잠금 대상 한 대만 3.2 m), 상대 phase 0/10/4 제외
#   (C)  모든 enable 끔 → OLD 와 같은 동작, v2_enable=false 무영향, severity trap 정적 검사
#   (R)  [10-06 D26-A 검토 반영] READY_TIMEOUT(IDLE)·재전송 누적 상한, PAUSE 상대 경로 없음 (goal 기억·모름 → hold),
#        stop-and-go 후진 취소·순번 넘김, 술어 비대칭 (경계 hold), aging 대칭, Phase 1 먼저 거두기, 정적 100 s 통합,
#        두 대 연결 루프, 거리 상한 0.35 m, 속도만 있는 상대·다녀온 상대, B 만 켬 (U5)·READY 100 s STOP 미무장 (U7)
#   (RR) [10-06 D26-A 재검토] 현장 Traj 시야 (10점 = 시야 끝, 10점 미만 = goal), 로봇 단위 기준점·누적 (세 번째 로봇),
#        상대가 다가와 섬 (2번째 진행), hold 도 swap gate 기억, 내 정보 없음 → 비키지 않음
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
C = AMHS + 'multi_agent_behavior/config/'
STAGED = _SP.VERIFY + '/staged_1006/'
NEW_P, OLD_P = STAGED + 'AB3/fleet_decision_node.py', STAGED + 'fleet_decision_node.py'
NEW_Y, OLD_Y = STAGED + 'AB/fleet_decision.yaml', C + 'fleet_decision.yaml'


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


P_NEW = node_params(NEW_P, NEW_Y)
P_OFF = node_params(NEW_P, OLD_Y)
P_OLD = node_params(OLD_P, OLD_Y)
KEYS = ('cycle_swap_gate_enable', 'cycle_swap_mutual_sec', 'cycle_swap_step_m', 'cycle_swap_max_steps', 'cycle_swap_hold_sec',
        'cycle_swap_pass_m', 'cycle_swap_partner_goal_m', 'ready_goal_occ_as_pause', 'cycle_blocker_swap_m',
        'cycle_stagger_sec', 'retreat_max_m', 'retreat_gate_free_m', 'yield_bt_enable')
print('파라미터 NEW:', {k: P_NEW.get(k, '(없음)') for k in KEYS})
print('파라미터 OFF:', {k: P_OFF.get(k, '(없음)') for k in KEYS})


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


# ======================================================================== (A) 맞바꿈 후진
print('\n=== (A) 맞바꿈 후진: 설계 A (a)~(l) + 종합 추가')

# (a) 2-cycle + TYPE_12 + 1.8 / 2.6 m + 상호 정지 → vacater (id 2, 우선순위 없음) 는 20 s, 우선 쪽 (id 1) 은 28 s 전까지 안 함
for d in (1.8, 2.6):
    f2 = mk(NEW, P_NEW, my_id=2, d=d)
    tick(f2, upto=19)
    s19 = list(f2.sent)
    tick(f2, upto=22)
    f1 = mk(NEW, P_NEW, my_id=1, d=d)                  # 상대 (2) 가 끝내 안 움직이는 경우 (막힘)
    tick(f1, upto=27)
    s27 = list(f1.sent)
    tick(f1, upto=30)
    check(f'(a) {d} m: vacater(2) 첫 후진 {first_send(f2)} s (기대 20~21, 0.45 m), 19 s 전 없음 / 우선(1) 27 s 까지 없음, '
          f'{first_send(f1)} s 에 대신 (기대 28~29, 1 Hz tick)',
          not s19 and f2.sent and 20.0 <= f2.sent[0][0] <= 21.0 and f2.sent[0][1] == 0.45
          and not s27 and f1.sent and 28.0 <= f1.sent[0][0] <= 29.0 and f2._swap_vacater.get((1, 2)) == 2
          and f2.log.any('비키는 로봇'),
          f'f2 {f2.sent} f1 {f1.sent} states2 {f2.states[:3]}')
# (a) OLD 는 같은 기하에서 gate 거부만 (1.8 m 는 이웃 1.5 m 밖 + 조정 대기)
fo = mk(OLD, P_OLD, my_id=2, d=1.8)
tick(fo, upto=40)
check('(a) OLD 1.8 m: 40 s 동안 후진 없음, gate 보류 로그 (조정 대기 중)', not fo.sent and fo.log.has('warn', '조정 대기 중'),
      str(fo.sent))
# (a') 2.6 m 는 B-blocker 없이는 순환 자체가 안 잡힌다 (OFF: cycle_front_m 2.5)
fo = mk(NEW, P_OFF, my_id=2, d=2.6)
tick(fo, upto=30)
check('(a) OFF 2.6 m: 순환 미검출 (반경 2.5) → 후진 없음', not fo.sent and fo._cycle_sig is None, str(fo.states))

# (b) 18 s → 보류
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=18)
check('(b) 상호 정지 18 s: 후진 없음', not f.sent and f._swap_pair == (1, 2), str(f.states))

# (c) enable=false → 오늘 사유 그대로 거부 (OFF == OLD 상태·로그 사유)
fn, fo = mk(NEW, P_OFF, my_id=2), mk(OLD, P_OLD, my_id=2)
tick(fn, upto=40); tick(fo, upto=40)
gn = [m for l, m in fn.log.msgs if '[V2 gate]' in m]
go = [m for l, m in fo.log.msgs if '[V2 gate]' in m]
check('(c) enable=false (OFF): 후진 없음, gate 로그·상태 문자열이 OLD 와 같다', not fn.sent and gn == go and fn.states == fo.states
      and not fn.log.any('[V2 swap]'), f'{len(gn)} vs {len(go)}')

# (d) 3-cycle, TYPE_9 (goal 점유 아님) → 맞바꿈 아님
f = mk(NEW, P_NEW, my_id=2)
r3 = f._cls._cycle_goal_swap(f, [2, 1, 3], f.now(), True, False)
f._v2_goal_occ_wait = False; f.current_agent_stop_type = MST.TYPE_9
r9 = f._cls._cycle_goal_swap(f, [2, 1], f.now(), True, False)
f = mk(NEW, P_NEW, my_id=2, _v2_goal_occ_wait=False)
f.current_agent_stop_type = MST.TYPE_9
tick(f, upto=40)
check('(d) 3-cycle·TYPE_9 cycle → 술어 (None, None), 맞바꿈 후진 없음 (예전 경로: gate 보류)', r3 == (None, None) and r9 == (None, None)
      and not f.sent
      and f._swap_pair is None and f.log.has('warn', '조정 대기 중'), f'{r3} {r9} {f.sent}')

# (e) 상대 변위 0.2 m → 상대가 비키는 로봇, 나는 영구 보류
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=5)
move_partner(f, 0.2)
tick(f, upto=60)
check('(e) 상대 0.2 m 이동 → vacater=상대 기억, 60 s 까지 내 후진 없음', not f.sent and f._swap_vacater.get((1, 2)) == 1
      and f.log.has('warn', '상대 1 가 움직였다'), str(f._swap_vacater))

# (f) [C 필터로 대체] 상대 goal (경로 끝) 이 내 뒤 0.6 m → 직선 후진은 상대 goal 쪽 → 거부 (③형)
f = mk(NEW, P_NEW, my_id=2, ppath=[(1.4, 0.0), (0.8, 0.0), (0.2, 0.0), (-0.6, 0.0)])
tick(f, upto=40)
fa = mk(NEW, P_NEW, my_id=2, ppath=[(1.4, 0.0), (0.8, 0.0), (0.3, 0.0)])       # 경로 끝이 내 앞 0.3 m (goal 이 내 밑)
tick(fa, upto=22)
check('(f) C 필터: 상대 goal 이 뒤 0.6 m → 후진 거부 (상대 goal 쪽으로 다가감) / 앞 0.3 m 면 허용',
      not f.sent and f.log.any('쪽으로 다가감') and fa.sent and fa.sent[0][1] == 0.45, f'{f.sent} {fa.sent}')

# (g) 2 step 뒤 보류 + (h) step 성공 → 재개 publish 없음, 정지 유지
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
n1 = len(f.sent)
step_success(f)
tick(f, upto=22)                                  # 결과 거둠 → 정지 유지
hold1 = f._swap_hold_since is not None and f._swap_freeze_since is not None
res_pub = len(f.pub_cmd_resume.sent)
tick(f, upto=41)                                  # 내 정지 19 s → 2번째 아직
n_mid = len(f.sent)
tick(f, upto=44)
n2 = len(f.sent)
step_success(f)
tick(f, upto=200)
check(f'(g) 2 step 뒤 보류: 1번째 {f.sent[:1]}, 2번째 {f.sent[1:2]} (내 정지 20 s 뒤), 200 s 까지 3번째 없음, 상한 로그',
      n1 == 1 and n_mid == 1 and n2 == 2 and len(f.sent) == 2 and f._swap_steps == 2 and f.log.any('상한 2회 소진')
      and 42.0 <= f.sent[1][0] <= 43.0, str(f.sent))
check('(h) step 성공 → resume publish 없음 (정지 유지), HOLD 상태 문자열', hold1 and res_pub == 0 and len(f.pub_cmd_resume.sent) == 0
      and any(s.startswith('[V2 swap] HOLD (step 1/2') for s in f.states), str([s for s in f.states if 'swap' in s][:6]))
# 누적 상한: 기준점에서 0.9 m → 3번째 거리 0.05 (< 0.1) 라 횟수 상한 전에도 안 감 (거리 상한 확인)
g = mk(NEW, P_NEW, my_id=2, cycle_swap_max_steps=5)
tick(g, upto=21); step_success(g, 0.45); tick(g, upto=43); step_success(g, 0.45); tick(g, upto=66)
check(f'(g) max_steps 5 로 풀면 3번째도 나간다 (횟수 상한이 파라미터를 따름; 거리 상한 {5 * 0.45 + 0.05:.2f} m 은 아직 멀어 0.45) {g.sent[2:3]}',
      len(g.sent) >= 3 and g.sent[2][1] == 0.45, str(g.sent))
g = mk(NEW, P_NEW, my_id=2)
g._swap_pair = (1, 2); g._swap_anchor = (0.4, 0.0); g._swap_partner_anchor = (1.8, 0.0, math.pi); g._swap_steps = 1
tick(g, upto=25)
check(f'(g) 기준점에서 이미 0.4 m (재명령 뒤) → 남은 {0.95 - 0.4:.2f} 가 0.45 보다 커서 2번째는 0.45', g.sent and g.sent[0][1] == 0.45,
      str(g.sent))
g = mk(NEW, P_NEW, my_id=2)
g._swap_pair = (1, 2); g._swap_anchor = (0.6, 0.0); g._swap_partner_anchor = (1.8, 0.0, math.pi); g._swap_steps = 1
tick(g, upto=25)
check('(g) 거리 상한: 기준점에서 0.6 m → 남은 0.35 m (0.1~0.45) 만 후진', g.sent and g.sent[0][1] == 0.35, str(g.sent))
g = mk(NEW, P_NEW, my_id=2)
g._swap_pair = (1, 2); g._swap_anchor = (0.88, 0.0); g._swap_partner_anchor = (1.8, 0.0, math.pi); g._swap_steps = 1
tick(g, upto=25)
check('(g) 기준점에서 0.88 m → 남은 0.07 < 0.1 → 후진 없음 (누적 상한)', not g.sent and g.log.any('누적 상한'), str(g.sent))


# (i) 진행 중 잠금 재시작 → 같은 쌍이면 취소 안 함 (OLD 는 취소)
def relock(mod, P, swap_active, target):
    f = mk(mod, P, my_id=2)
    gh = GH()
    f._backup_state = 'running'; f._backup_goal_handle = gh; f._man_ctx = {'kind': 'backup'}
    f._swap_step_active = swap_active; f._swap_pair = (1, 2)
    f._locked_target_id = target
    f._agent_pause_start = lambda now, mid: now
    f._v2_pending_mode = 'pause'; f._v2_pending_timeout = 100.0; f._v2_reason = 't'
    f.current_agent_command = NEW.MovingCommand.WAIT_DETECT_AMR
    f._publish_pause = lambda: f.states.append('PAUSE_PUB')
    f._cls._agent_lock_finish(f, f.now())
    return gh.cancels, f._backup_state


cn, sn = relock(NEW, P_NEW, True, 1)
co, so = relock(OLD, P_OLD, False, 1)
cx, sx = relock(NEW, P_NEW, True, 3)
check('(i) 맞바꿈 후진 중 같은 상대 재잠금: NEW 취소 0·running 유지 / OLD 취소 1 / NEW 다른 상대(3) 재잠금은 취소',
      cn == 0 and sn == 'running' and co == 1 and so == 'idle' and cx == 1 and sx == 'idle', f'{cn} {sn} | {co} {so} | {cx} {sx}')


# (j) READY→RECEIVED_GOAL 회수 + step 미산입, 정지 유지 해제, 누적 기준점은 유지
def status_fields():
    return dict(_ready_since=None, _last_end=None, _active_since=None, _recov_step=0, _recov_last=None, _recov_xy=None,
                _bt_errs=__import__('collections').deque(maxlen=64), _planner_override_until=None, pub_planner_sel=Pub(),
                _static_replan_retry=0, _agent_replan_retry=0, _static_last_release_t=None, _agent_last_release_t=None,
                _backoff_done_for=None, _unwedge_last=None, _unwedge_active=False, _unwedge_tries=0, _jx_escape_active=False,
                _jx_escape_last=None, _push_paused=False, _push_last_mid=None, _push_done={}, _standoff_active=False,
                _speed_limited=False, _pre_slow_active=False, _external_speed_ctrl=None, _last_speed_cmd=None,
                _jclear_limited=False, _jclear_last=None, _junction_clear_since=None, _jclear_cmd=None,
                _maneuver_goal_handle=None, _goal_occupied_false_start_time=None, _last_goal_occupied_false_start_time=None,
                static_is_goal_occupied_=False, static_is_last_goal_occupied_=False, _pause_start_time=None,
                _np_anchor=None, _np_anchor_t=None, _agent_clear_start_time=None, _agent_pause_start_time=None,
                _agent_last_elapsed=0.0, _static_last_elapsed=0.0, _agent_last_target_id=None)


def st(f, s, dt=0.1):
    f.adv(dt)
    f._cls.robot_status_callback(f, NS(data=s))


f = mk(NEW, P_NEW, my_id=2, **status_fields())
f._ready_since = f.now()
tick(f, upto=21)
gh = GH(); f._backup_goal_handle = gh
sent_ok = len(f.sent) == 1 and f._swap_step_active and f._swap_steps == 1
st(f, 'RECEIVED_GOAL')
check('(j) READY→RECEIVED_GOAL 중 회수: BackUp 취소 1, step 0 (미산입), vacater 기억 지움, 정지 유지·시계 정지 해제, '
      'failed → idle, 기준점 유지',
      sent_ok and gh.cancels == 1 and f._swap_steps == 0 and not f._swap_step_active and (1, 2) not in f._swap_vacater
      and f._swap_freeze_since is None and f._backup_state == 'idle' and f._swap_anchor == (0.0, 0.0)
      and f.log.any('세지 않는다'), f'cancels {gh.cancels} steps {f._swap_steps} state {f._backup_state}')

# 재전송 뒤 누적 상한 유지: 2회 다 쓴 뒤 CANCELED → READY (새 명령) → 상한 그대로, SUCCEEDED 로 끝나면 지움
f = mk(NEW, P_NEW, my_id=2, **status_fields())
tick(f, upto=21); step_success(f); tick(f, upto=44); step_success(f); tick(f, upto=46)
steps_before = f._swap_steps
f.current_robot_status = 'DRIVING'
st(f, 'CANCELED'); st(f, 'READY')
kept = (f._swap_steps == 2 and f._swap_anchor == (0.0, 0.0) and f._swap_freeze_since is None and f._swap_hold_since is None)
f.current_robot_status = 'READY'; f.is_processing_agent_pause = True; f._v2_mode = 'pause'; f._locked_target_id = 1
f.me_still0 = f.now()
tick(f, upto=120)
no_more = len(f.sent) == 2
f.current_robot_status = 'DRIVING'
st(f, 'SUCCEEDED')
check(f'(종합) 재전송 뒤 누적 상한 유지: CANCELED→READY 뒤에도 step {steps_before} 유지·후진 없음, SUCCEEDED 에 상황 지움',
      kept and no_more and f._swap_steps == 0 and f._swap_anchor is None and f._swap_pair is None,
      f'steps {f._swap_steps} sent {f.sent}')

# 정상 주행으로 기준점 2.0 m 를 벗어나면 상황 지움
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
f.pose = (2.3, 0.0, 0.0)
f.is_processing_agent_pause = False
tick(f, 1)
check('(종합) 기준점에서 2.0 m 넘게 주행 → 상황·상한·vacater 기억 지움', f._swap_anchor is None and f._swap_steps == 0
      and not f._swap_vacater, str(f._swap_vacater))

# (k) 관제 pause · IDLE · RECOVERY → 불허. PAUSED·DRIVING 은 허용 (DRIVING 도 BT 곡선 후퇴가 아니라 직선 BackUp)
res = {}
for status, extra in (('READY', {}), ('PAUSED', {}), ('DRIVING', {}), ('IDLE', {}), ('RECOVERY_RUNNING', {}),
                      ('RECEIVED_GOAL', {}), ('READY', {'_nav_paused': True})):
    f = mk(NEW, P_NEW, my_id=2, status=status, **extra)
    tick(f, upto=25)
    res[(status, bool(extra))] = (len(f.sent), len(f.yields), f.log.any('READY·DRIVING·fleet PAUSED 에서만'))
check('(k) 허용 READY·PAUSED·DRIVING (직선 BackUp, BT 곡선 0) / 불허 IDLE·RECOVERY_RUNNING·RECEIVED_GOAL·관제 pause',
      res[('READY', False)][:2] == (1, 0) and res[('PAUSED', False)][:2] == (1, 0) and res[('DRIVING', False)][:2] == (1, 0)
      and res[('IDLE', False)][0] == 0 and res[('IDLE', False)][2] and res[('RECOVERY_RUNNING', False)][0] == 0
      and res[('RECOVERY_RUNNING', False)][2] and res[('RECEIVED_GOAL', False)][0] == 0 and res[('READY', True)][0] == 0,
      str(res))
# DRIVING 에서 OLD 순환 후진 (1.2 m, ④ 상호 정지 허용) 은 BT 곡선 후퇴로 간다 — NEW 맞바꿈은 직선
fo = mk(OLD, P_OLD, my_id=2, d=1.2, status='DRIVING')
tick(fo, upto=30)
fn = mk(NEW, P_NEW, my_id=2, d=1.2, status='DRIVING')
tick(fn, upto=30)
check('(k) DRIVING 1.2 m: OLD 순환 후진은 BT 곡선 후퇴 (_yield_start) / NEW 맞바꿈은 직선 BackUp 0.45',
      fo.yields and not fo.sent and fn.sent and not fn.yields and fn.sent[0][1] == 0.45, f'OLD y{fo.yields} s{fo.sent} | NEW {fn.sent}')

# (l) _backup_send 안 gate 재확인이 ctx 로 통과 (거리 무관 허용 로그), ctx 는 보낸 뒤 비워진다
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
gl = [m for l, m in f.log.msgs if '[V2 gate]' in m and '허용' in m]
check('(l) gate 재확인: "goal 맞바꿈 (상대 1) 상호 정지 — 거리 무관 허용" 2회 (사전 점검 + _backup_send), ctx 해제',
      len(gl) == 2 and all('goal 맞바꿈 (상대 1)' in m for m in gl) and f._swap_gate_ctx is None and len(f.sent) == 1, str(gl))

# (종합) 상대가 TYPE_10 (우선 쪽 우회 대기, 경로 끝이 내 뒤 멀리) → 불발
f = mk(NEW, P_NEW, my_id=2, ppath=[(1.0, 0.0), (0.0, 0.3), (-1.5, 0.3), (-3.0, 0.3)])
tick(f, upto=40)
check('(종합) 상대 경로 끝이 나에게서 3.0 m (TYPE_10 우회 대기형) → 맞바꿈 아님, 후진 없음',
      not f.sent and f._swap_pair is None and f.log.has('warn', '조정 대기 중'), str(f.states[:2]))

# (종합) 교차로 안 목표 → 거부 (그리고 상대 순번에 맡김: 16 s 재시도 간격)
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: x < -0.1          # [10-07 swap3] -0.2 → -0.1: 경계 앞 clip (P1-1) 이 0.1 m 미만이 되는 경계 (예전 동작 그대로 확인)
tick(f, upto=40)
tries = [m for l, m in f.log.msgs if '교차로 안' in m]
check('(종합) 목표가 교차로 안 (clip 0.05 < 0.1) → 후진 없음, 20 s·36 s 두 번만 점검 (16 s 간격 = 상대 순번)',
      not f.sent and len(tries) == 2, str(tries))

# (종합) 정적 goal 점유 대기 (DRIVING) 도 같은 규칙 — 그리고 정적 last goal 100 s 시계 정지
f = mk(NEW, P_NEW, my_id=2, status='DRIVING', static=True)
tick(f, upto=22)
check('(종합) 정적 last goal 점유 대기 (DRIVING): 맞바꿈 후진 0.45', f.sent and f.sent[0][1] == 0.45, str(f.sent))


def static_stop(mod, P, freeze):
    f = mk(mod, P, my_id=2, status='DRIVING', static=True, static_is_last_goal_occupied_=True,
           _last_goal_occupied_false_start_time=None, _pause_start_time=None)
    f._pause_start_time = f.now()
    f._check_nav_stop_watchdog = lambda now: None
    if freeze:
        f._swap_freeze_since = f.now() + Duration(seconds=20.0)
        f._swap_pair = (1, 2)
    f.adv(101.0)
    f._cls.check_collision_obstacle(f)
    return len(f.pub_cmd_stop.sent), f.log.any('시계 정지')


(ns, nl), (os_, _) = static_stop(NEW, P_NEW, True), static_stop(OLD, P_OLD, False)
(ns2, _) = static_stop(NEW, P_NEW, False)
check('(Q26) 정적 last goal 101 s: 맞바꿈 정지 유지 중 NEW STOP 0 (시계 정지 로그) / 정지 아님 NEW STOP 2 == OLD 2',
      ns == 0 and nl and ns2 == 2 and os_ == 2, f'{ns} {ns2} {os_}')

# (종합) STOP 뒤 unwedge/push 는 swap gate 를 못 쓴다
f = mk(NEW, P_NEW, my_id=2)
fo = mk(OLD, P_OLD, my_id=2)
for g in (f, fo):
    tick(g, upto=5)
    g.is_processing_agent_pause = False                    # STOP 으로 agent 대기가 풀림 → coord_wait false
rn = {c: f._cls._retreat_gate_check(f, c) for c in ('_v2_unwedge_tick', '_v2_push_tick', '_v2_standoff_tick', '_junction_escape')}
ro = {c: fo._cls._retreat_gate_check(fo, c) for c in ('_v2_unwedge_tick', '_v2_push_tick')}
f.adv(31.0)
rn_late = f._cls._retreat_gate_check(f, '_v2_unwedge_tick')
check('(종합) STOP 뒤 (coord_wait false, 이웃 1.5 m 밖): NEW unwedge·push·standoff gate 거부 (맞바꿈 대치), junction 은 평소대로 / '
      'OLD 는 "정적 끼임" 허용 / 30 s 지나면 NEW 도 평소대로',
      rn == {'_v2_unwedge_tick': False, '_v2_push_tick': False, '_v2_standoff_tick': False, '_junction_escape': True}
      and ro == {'_v2_unwedge_tick': True, '_v2_push_tick': True} and rn_late is True
      and f.log.has('warn', '맞바꿈 상대 1 와 대치 중'), f'{rn} {ro} {rn_late}')
# 맞바꿈 기억이 있어도 다른 규칙이 ctx 허용을 물려받지 않는다 (ctx 는 보내는 순간에만)
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=5)
ok_cyc = f._cls._retreat_gate_check(f, '_v2_cycle_tick')
check('(종합) 맞바꿈 감지 뒤 일반 gate 호출 (ctx 없음) 은 허용되지 않는다', ok_cyc is False and f._swap_gate_ctx is None)

# ---- 우선순위
print('\n=== (A) 우선순위: vacater = 우선순위 없는 쪽, 막히면 8 s 뒤 우선 쪽')


def duo(d=1.8, T=45, k1=None, k2=None, setup=None, on_send=None, P=None):
    """[10-06 D26-A 검토] 두 가짜 노드를 같은 시계로 묶는다. 각자 자기 좌표 (자신 (0,0) +x, 상대 (d,0)) 라서
    한 대가 m 만큼 후진하면 다른 쪽에서는 상대가 +m (멀어짐) 으로 보인다. on_send(f, other) 가 None 이면 보낸 후진은 다음 틱에
    0.45 m 성공 (상대 쪽에 +0.45 반영). 돌려준 값: (f1, f2)."""
    P = P or P_NEW
    f1 = mk(NEW, P, my_id=1, d=d, **(k1 or {}))
    f2 = mk(NEW, P, my_id=2, d=d, **(k2 or {}))
    if setup:
        setup(f1, f2)
    for _ in range(T):
        for f in (f1, f2):
            f.adv(1.0)
            if not f.__dict__.get('partner_moving'):
                refresh(f)
            f._cls._v2_cycle_tick(f)
        for f, o in ((f1, f2), (f2, f1)):
            if f._swap_step_active and f._backup_state == 'sending' and not f.__dict__.get('_seen_send'):
                f._seen_send = True
                if on_send is not None:
                    on_send(f, o)
                else:
                    step_success(f)
                    move_partner(o, +0.45)                 # o 가 본 f: f 가 o 에게서 0.45 m 멀어졌다
            if not f._swap_step_active:
                f._seen_send = False
    return f1, f2


f1, f2 = duo()
check('(우선) 두 대 연결: 2 (id 큰 쪽) 만 20 s 에 후진, 1 은 2 가 멀어진 것을 보고 vacater=2 기억, 1 의 후진 0',
      len(f2.sent) >= 1 and 20.0 <= f2.sent[0][0] <= 21.0 and not f1.sent and f1._swap_vacater.get((1, 2)) == 2,
      f'f1 {f1.sent} f2 {f2.sent} mem1 {f1._swap_vacater}')
# vacater 후방 lethal → 못 움직임 → 우선 쪽이 28 s 에 대신 → 2 는 36 s 재시도 때 1 이 움직인 것을 보고 정지 유지 (동시 이동 0)
f1, f2 = duo(T=60, setup=lambda a, b: setattr(b, 'rear', True))
tries2 = [m for l, m in f2.log.msgs if 'lethal' in m]
check(f'(우선) vacater 후방 lethal: 2 는 후진 없이 점검 {len(tries2)}회 (20 s), 1 은 {first_send(f1)} s 에 대신, '
      f'2 는 36 s 재시도에서 1 이 움직인 것을 보고 vacater=1 기억 → 60 s 까지 2 의 후진 0',
      not f2.sent and len(tries2) == 1 and f1.sent and 28.0 <= f1.sent[0][0] <= 29.0 and f1.log.any('대신 비킴')
      and f2._swap_vacater.get((1, 2)) == 1 and f2.log.has('warn', '상대 1 가 움직였다'),
      f'f1 {f1.sent} f2 {f2.sent} mem2 {f2._swap_vacater}')


# aging 대칭: 두 대 모두 자기 READY pause 61 s (_v2_pause_since), 상대 phase 3 (현장 READY) → aging 관측 없음 → machine_id 만
def _aging_own(f1, f2):
    for f in (f1, f2):
        f._v2_pause_since = f.now() - Duration(seconds=61.0)


f1, f2 = duo(T=40, setup=_aging_own)
p1 = f1._cls._i_have_priority(f1, f1._cached_agents[2], f1.now())
p2 = f2._cls._i_have_priority(f2, f2._cached_agents[1], f2.now())
check(f'(우선) aging 대칭: 둘 다 자기 pause 61 s, 상대 phase 3 — _i_have_priority 는 둘 다 {p1}/{p2} 이지만 맞바꿈은 2 만 20 s 에 '
      f'(1 {f1.sent} / 2 {f2.sent})',
      p1 and p2 and f2.sent and 20.0 <= f2.sent[0][0] <= 21.0 and not f1.sent, f'{f1.sent} {f2.sent}')


# aging 적용 (관측 PAUSE): 관제가 돌려준 2 의 phase 가 PAUSE 로 130 s → 양쪽 모두 2 를 우선으로 본다 → 1 이 20 s 에, 2 는 안 함
def _aging_obs(f1, f2):
    for f in (f1, f2):
        for mid in (1, 2):
            if mid not in f._cached_agents:
                f._cached_agents[mid] = agent(mid, 0.0, 0.0, 0.0)          # 관제가 돌려준 내 정보 (자기 자리)
        f._agent_pause_since[2] = f.now() - Duration(seconds=130.0)
    refresh(f1); refresh(f2)


f1, f2 = duo(T=40, setup=_aging_obs)
check('(우선) aging 적용 (관측 PAUSE 130 s, 관제가 내 정보도 돌려줌): 양쪽 모두 2 를 우선으로 → 1 만 20 s 에, 2 후진 0',
      f1.sent and 20.0 <= f1.sent[0][0] <= 21.0 and not f2.sent and f2._swap_vacater.get((1, 2)) == 1, f'{f1.sent} {f2.sent}')
# 한 대: 관측 aging 으로 2 가 우선이면 2 는 28 s 까지 기다림 (상대가 못 비킨 경우 대신)
f2 = mk(NEW, P_NEW, my_id=2)
f2._cached_agents[2] = agent(2, 0.0, 0.0, 0.0)
f2._agent_pause_since[2] = f2.now() - Duration(seconds=130.0)
refresh(f2)
tick(f2, upto=27)
s27 = list(f2.sent)
tick(f2, upto=29)
check('(우선) aging 적용: 관측 PAUSE 로 오래 기다린 2 가 우선 → 20 s 에 안 하고 28 s 에 (상대가 못 비킨 경우)', not s27 and f2.sent
      and 28.0 <= f2.sent[0][0] <= 29.0, str(f2.sent))
# [10-06 D26-A 재검토 5] 내 정보가 관제에서 안 오면 우선순위 판정 불가 → 비키지 않는다 (예전: machine_id 로 떨어져 비대칭)
f2 = mk(NEW, P_NEW, my_id=2, self_info=False)
f2._agent_pause_since[2] = f2.now() - Duration(seconds=130.0)
tick(f2, upto=60)
check('(우선) 관제가 내 정보를 안 돌려주면 판정 불가 → 60 s 까지 후진 없음 (관제 정보 없음 로그)', not f2.sent and f2.log.any('관제 정보 없음'),
      str(f2.sent))
# 한 번 vacater 가 되면 aging 이 바뀌어도 그 상황의 2번째도 내가 (vacater 기억)
f2 = mk(NEW, P_NEW, my_id=2)
tick(f2, upto=21); step_success(f2); tick(f2, upto=23)
f2._cached_agents[2] = agent(2, f2.pose[0], 0.0, 0.0)
f2._agent_pause_since[2] = f2.now() - Duration(seconds=130.0)   # 이제 2 가 우선이 됨
refresh(f2)
tick(f2, upto=44)
check('(우선) 첫 후진 뒤 aging 으로 우선이 바뀌어도 2번째도 내가 (vacater 기억, 순번 0: 내 정지 20 s)',
      len(f2.sent) == 2 and 42.0 <= f2.sent[1][0] <= 43.0, str(f2.sent))
# 상대 yaw 5° 이상 변화 (제자리 회전) → 미룸
f2 = mk(NEW, P_NEW, my_id=2)
tick(f2, upto=19)
a = f2._cached_agents[1]
yaw = math.pi - math.radians(10.0)
a.current_pose.pose.orientation = NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
tick(f2, upto=22)
s22 = list(f2.sent)
tick(f2, upto=26)
check('(우선) 상대가 10° 회전 → 5 s 미룸 뒤 후진 (위치 0.15 m guard 와 별개)', not s22 and f2.sent and f2.log.any('회전 중'),
      str(f2.sent))

# ---- 정지 유지 해제
print('\n=== (A) 정지 유지 해제 조건과 100 s 시계 정지 (Q26)')
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=22)
move_partner(f, -1.1); f.partner_moving = True
tick(f, 1)
check('(hold) 상대가 1.1 m 지나감 → 정지 유지 해제', f._swap_hold_since is None and f._swap_freeze_since is None
      and f.log.any('지나감'), str([s for s in f.states if 'HOLD' in s]))
f = mk(NEW, P_NEW, my_id=2, cycle_swap_max_steps=1)
tick(f, upto=21); step_success(f); tick(f, upto=22)
tick(f, upto=51)
h51 = f._swap_hold_since is not None
tick(f, upto=53)
check('(hold) 상대 그대로 → 30 s 에 해제 (51 s 유지, 52 s 해제)', h51 and f._swap_hold_since is None and f.log.any('정지 유지 30s 경과'),
      str([m for _, m in f.log.msgs if '정지 유지 끝' in m]))
f = mk(NEW, P_NEW, my_id=2, **status_fields())
f._ready_since = f.now()
tick(f, upto=21); step_success(f); tick(f, upto=22)
st(f, 'RECEIVED_GOAL')
# [10-07 swap3 P2-1] READY→RECEIVED_GOAL (goal 그대로) 은 같은 명령의 내부 출발 → 정지 유지 계속 (원본 기대: 해제)
check('(hold) 같은 명령 내부 출발 (READY→RECEIVED_GOAL) → 정지 유지 계속, 상한은 그대로 (step 1)', f._swap_hold_since is not None
      and f._swap_steps == 1 and f.log.any('정지 유지 계속') and not f.log.any('정지 유지 끝 — 새 명령 (READY -> RECEIVED_GOAL)'))


# 100 s last-goal STOP 시계 정지 (agent Phase 1)
def phase1_stop(mod, P, swap):
    """t0 잠금 (TYPE_12 last goal, 100 s). swap 이면 20 s 에 후진 시작 → 25 s 완료 → 30 s 유지 → 55 s 해제.
    STOP 이 나간 시각 (t0 기준) 을 돌려준다."""
    f = mk(mod, P, my_id=2, agent_pause_timeout_sec=100.0, _agent_clear_start_time=None, _v2_target_moving=False,
           _v2_mutual_applied=False, _v2_prio_reeval_t=None, _backoff_done_for=None, _agent_replan_retry=0,
           _agent_last_release_t=None, _agent_last_elapsed=0.0, _agent_last_target_id=None)
    f._agent_pause_start_time = f.now()
    f._agent_reset_osc = lambda: None
    t_stop = None
    for k in range(1, 260):
        f.adv(1.0)
        if swap and k == 20:
            f._swap_pair = (1, 2); f._swap_freeze_since = f.now(); f._swap_step_active = True
            f._backup_state = 'running'; f._swap_step_xy = f.pose; f._swap_steps = 1
        if swap and k == 25:
            step_success(f)
        if swap:
            f._cls._v2_swap_housekeeping(f, f.now())
        if f.is_processing_agent_pause:
            f._cls._v2_phase1_tick(f, f.now())
        if f.pub_cmd_stop.sent and t_stop is None:
            t_stop = k
    return t_stop, f


tn, fn = phase1_stop(NEW, P_NEW, True)
to, fo = phase1_stop(OLD, P_OLD, False)
tn0, _ = phase1_stop(NEW, P_NEW, False)
check(f'(Q26) 100 s last-goal STOP: OLD {to} s / NEW 맞바꿈 없음 {tn0} s / NEW 맞바꿈 (20~55 s 정지) {tn} s (기대 100 + 35)',
      to == 100 and tn0 == 100 and tn is not None and 134 <= tn <= 136 and fn.log.any('대기 시계는 멈춘 35s'),
      str([m for _, m in fn.log.msgs if '정지 유지 끝' in m]))

# ======================================================================== (R) 검토 반영
print('\n=== (R) [10-06 D26-A 검토] 반영 항목')


def auto_run(f, n):
    """1 Hz tick, 보낸 후진은 다음 틱에 0.45 m 성공."""
    for _ in range(n):
        tick(f, 1)
        if f._swap_step_active and f._backup_state == 'sending':
            step_success(f)


def relock_ready(f):
    """재전송 READY 뒤 다시 TYPE_12 (상대 1) 로 잠긴 상태 — [V2 reset] 이 푼 것을 되돌린다."""
    f.is_processing_agent_pause = True; f._v2_mode = 'pause'; f._locked_target_id = 1; f._v2_goal_occ_wait = True
    f.current_agent_stop_type = MST.TYPE_12
    f.me_still0 = f.now(); f.his_still0 = f.now()


# R1: READY 2회 → READY_TIMEOUT (IDLE) → ACS 재전송 READY → 누적 상한 그대로 (예전: 상황을 지워 1.8 m 까지)
f = mk(NEW, P_NEW, my_id=2, **status_fields())
f._ready_since = f.now()
tick(f, upto=21); step_success(f); tick(f, upto=44); step_success(f); tick(f, upto=60)
st(f, 'IDLE')
kept_idle = (f._swap_steps == 2 and f._swap_anchor == (0.0, 0.0) and f._swap_pair == (1, 2)
             and f._swap_hold_since is None and f._swap_freeze_since is None)
st(f, 'READY')
relock_ready(f)
auto_run(f, 80)
check(f'(R1) READY 2회 → IDLE (READY_TIMEOUT) → 재전송 READY: 상황 유지 (step 2, 기준점) → 80 s 동안 추가 후진 0, 기준점에서 {-f.pose[0]:.2f} m',
      kept_idle and len(f.sent) == 2 and abs(f.pose[0] + 0.9) < 1e-6 and f.log.any('상한 2회 소진'),
      f'sent {f.sent} steps {f._swap_steps} anchor {f._swap_anchor}')
# IDLE 이라도 기준점에서 2.0 m 넘게 떨어졌으면 지운다
f.pose = (-2.5, 0.0, 0.0)
f.is_processing_agent_pause = False
st(f, 'IDLE')
check('(R1) IDLE + 기준점에서 2.5 m → 상황 지움 (step 0, 기준점 None)', f._swap_steps == 0 and f._swap_anchor is None and f._swap_pair is None,
      f'{f._swap_steps} {f._swap_anchor}')


# R2: 상대 PAUSE (현장 phase 15 → Traj 0 → 빈 경로)
def pause_partner(f, mem_goal=None):
    """상대 1 을 PAUSE (phase 15, 빈 경로) 로. mem_goal 이 있으면 그 전에 주행 중 경로를 한 번 보여 기억하게 한다."""
    a = f._cached_agents[f.pid]
    if mem_goal is not None:
        p = a.current_pose.pose.position
        a.truncated_path.poses = [NS(pose=NS(position=NS(x=x, y=y, z=0.0)))
                                  for x, y in ((p.x - 0.5, 0.0), ((p.x + mem_goal[0]) / 2.0, mem_goal[1] / 2.0), mem_goal)]
        f._cls._swap_note_goal(f, a)
    a.truncated_path.poses = []
    a.status.phase = 15


for d, status in ((1.2, 'DRIVING'), (1.8, 'READY')):
    fn = mk(NEW, P_NEW, my_id=2, d=d, status=status)
    pause_partner(fn)
    tick(fn, upto=60)
    fo = mk(NEW, P_OFF, my_id=2, d=d, status=status)
    pause_partner(fo)
    tick(fo, upto=60)
    check(f'(R2) {status} {d} m, 상대 PAUSE·빈 경로·기억 없음: 맞바꿈 후진 0·예전 순환 후진 0 (gate 호출 0, "goal 정보 없음") '
          f'/ OFF 는 예전 경로 (후진 {len(fo.sent)} 곡선 {len(fo.yields)}, gate 로그 {sum(1 for _, m in fo.log.msgs if "[V2 gate]" in m)})',
          not fn.sent and not fn.yields and fn.log.any('goal 정보 없음') and not any('[V2 gate]' in m for _, m in fn.log.msgs)
          and any('[V2 gate]' in m for _, m in fo.log.msgs), f'NEW {fn.sent} {fn.yields}')
f = mk(NEW, P_NEW, my_id=2)
pause_partner(f, mem_goal=(0.3, 0.0))
tick(f, upto=22)
check('(R2) 상대 PAUSE + 주행 중 기억한 goal 이 내 앞 0.3 m → 맞바꿈 (20 s, 0.45)', f.sent and 20.0 <= f.sent[0][0] <= 21.0
      and f.sent[0][1] == 0.45, str(f.sent))
f = mk(NEW, P_NEW, my_id=2)
pause_partner(f, mem_goal=(-0.6, 0.0))
tick(f, upto=60)
check('(R2) ③형: 상대 PAUSE + 기억한 goal 이 내 뒤 0.6 m → C 필터 거부 (기억 출처 mem), 후진 0',
      not f.sent and not f.yields and any('쪽으로 다가감' in m and 'mem' in m for _, m in f.log.msgs), str(f.sent))
f = mk(NEW, P_NEW, my_id=2)
pause_partner(f, mem_goal=(-2.5, 1.5))
tick(f, upto=40)
check('(R2) TYPE_10형: 상대 PAUSE + 기억한 goal 이 나에게서 2.9 m → 맞바꿈 아님 → 예전 순환 경로 (gate 보류)',
      not f.sent and f._swap_pair is None and f.log.has('warn', '조정 대기 중'), str(f.states[:2]))
# 기억 무효: 상대가 기억한 자리에서 2.0 m 넘게 움직임 / goal 0.3 m 안에 닿음 (도착)
f = mk(NEW, P_NEW, my_id=2)
pause_partner(f, mem_goal=(0.3, 0.0))
a = f._cached_agents[1]
g0 = f._cls._swap_partner_goal(f, a)
a.current_pose.pose.position.x = 4.0
g1 = f._cls._swap_partner_goal(f, a)
a.current_pose.pose.position.x = 0.4
g2 = f._cls._swap_partner_goal(f, a)
check(f'(R2) goal 기억: 처음 {g0[1]} / 2.2 m 이동 뒤 {g1[1]} / goal 0.1 m 안 (도착) {g2[1]}',
      g0 == ((0.3, 0.0), 'mem') and g1 == (None, 'none') and g2 == (None, 'none'))
# on_agents 가 기억을 채운다 (경로가 있을 때만), 꺼져 있으면 건드리지 않는다
for P, exp in ((P_NEW, True), (P_OFF, False)):
    f = mk(NEW, P, my_id=2, _agent_hist={}, _agent_still={}, _agent_stop_since={}, _agent_pause_since={})
    a = agent(1, 1.8, 0.0, math.pi, path=[(1.0, 0.0), (0.2, 0.0)])
    f._cls.on_agents(f, NS(agents=[a, agent(2, 0.0, 0.0, 0.0, path=[(1.0, 0.0)])]))
    check(f'(R2) on_agents {"NEW" if exp else "OFF"}: 상대 경로 끝 기억 {f._swap_goal_mem} (내 정보는 기억 안 함)',
          (f._swap_goal_mem == {1: (0.2, 0.0, 1.8, 0.0, True)}) == exp and 2 not in f._swap_goal_mem)
# 사전 점검도 한 번 더 막는다 (술어가 이미 hold 로 거르지만 방어): PAUSE·빈 경로·기억 없음 → C 필터 평가 불가
f = mk(NEW, P_NEW, my_id=2)
pause_partner(f)
f._swap_pair = (1, 2)
why = f._cls._swap_step_blocked(f, f.now(), f.pose, -0.45, 0.0, 0.45, f._cached_agents[1])
check(f'(R2) 사전 점검: 상대 goal 모름 (PAUSE) → "{why}"', why is not None and 'C 필터 평가 불가' in why)
# phase 3 (현장 READY) + 경로 없음: cycle_swap_ready_assume_goal false 면 hold, true (yaml) 면 진행
f = mk(NEW, dict(P_NEW, cycle_swap_ready_assume_goal=False), my_id=2)
tick(f, upto=40)
check('(R2) phase 3·경로 없음, ready_assume false → 후진 0 (goal 정보 없음) / true 는 (a) 처럼 20 s', not f.sent and f.log.any('goal 정보 없음')
      and P_NEW['cycle_swap_ready_assume_goal'] is True and P_OFF['cycle_swap_ready_assume_goal'] is False, str(f.sent))


# R3: vacater 후진이 stop-and-go 'waiting' → 취소·실패로 거두고 순번 넘김 → 우선 쪽 28 s, 동시 이동 0
def _sg_zero(f, o):
    if f.my_id == 2:
        f.gh = GH(); f._backup_goal_handle = f.gh
        f._backup_state = 'waiting'; f._man_ctx = {'kind': 'backup', 'target': 0.45, 'done': 0.0, 'traveled': 0.0,
                                                    'next': f.now() + Duration(seconds=2.0)}
    else:
        step_success(f); move_partner(o, +0.45)


f1, f2 = duo(T=45, on_send=_sg_zero)
f2._cls._v2_maneuver_tick(f2)
check(f'(R3) vacater stop-and-go (0 m): 2 는 다음 틱에 취소 {f2.gh.cancels}·세지 않음 (step {f2._swap_steps}), 1 은 {first_send(f1)} s 에 대신, '
      f'2 는 재시도 때 1 이 움직인 것을 보고 정지 유지 — 2 의 남은 거리 재개 0',
      f2.gh.cancels == 1 and f2._swap_steps == 0 and len(f2.sent) == 1 and f2._man_ctx is None and f2._backup_state == 'idle'
      and f1.sent and 28.0 <= f1.sent[0][0] <= 29.0 and len(f1.sent) == 1 and f2._swap_vacater.get((1, 2)) == 1
      and f2.log.any('stop-and-go'), f'f1 {f1.sent} f2 {f2.sent} st {f2._backup_state}')


def _sg_part(f, o):
    if f.my_id == 2:
        x, y, yaw = f.pose
        f.pose = (x - 0.12, y, yaw); move_partner(o, +0.12)
        f.gh = GH(); f._backup_goal_handle = f.gh
        f._backup_state = 'waiting'; f._man_ctx = {'kind': 'backup', 'target': 0.45, 'done': 0.12, 'traveled': 0.0,
                                                    'next': f.now() + Duration(seconds=2.0)}
    else:
        step_success(f); move_partner(o, +0.45)


f1, f2 = duo(T=36, on_send=_sg_part)
s36 = list(f2.sent)
f1b, f2b = duo(T=45, on_send=_sg_part)
check('(R3) vacater 0.12 m 가고 stop-and-go: 2 는 취소·1회로 세고 정지 유지 (36 s 까지 재전송 0 — 무진전 시계는 0.3 m 라 안 풀림), '
      f'1 은 변위 0.12 (≥ 0.08) 로 vacater=2 → 1 의 후진 0 / 2번째는 정지 유지 시작 + 20 s ({f2b.sent[1:2]})',
      f2.gh.cancels == 1 and f2._swap_steps == 1 and f2._swap_hold_since is not None and len(s36) == 1 and not f1.sent
      and f1._swap_vacater.get((1, 2)) == 2 and not f1b.sent and len(f2b.sent) == 2 and 41.0 <= f2b.sent[1][0] <= 42.0,
      f'f1 {f1.sent} f2 {f2.sent} mem1 {f1._swap_vacater} | {f2b.sent}')

# R4: 술어 비대칭 — 1 이 본 상대 goal 0.9 m (경계 0.8~1.2), 2 가 본 상대 goal 0.1 m → 1 은 예전 순환 후진 (13 s) 으로 가지 않는다
res4 = []
for d in (1.2, 1.4):
    for status in ('READY', 'DRIVING'):
        f1, f2 = duo(d=d, T=40, k1=dict(status=status, ppath=[(d - 0.5, 0.0), (-0.9, 0.0)]),
                     k2=dict(status=status, ppath=[(d - 0.5, 0.0), (0.1, 0.0)]))
        res4.append((d, status, f1.sent, len(f1.yields), f2.sent[:1]))
check('(R4) 술어 비대칭 (경계 hold): 1 은 후진·곡선 0, 2 만 20 s 에 0.45', all(not s1 and y1 == 0 and s2 and 20.0 <= s2[0][0] <= 21.0
                                                                    for _, _, s1, y1, s2 in res4), str(res4))
# 경계는 기준점에서 잰다: 상대 goal 이 내 앞 0.5 m → 1번째 뒤 현재 자리에선 0.95 m (경계) 지만 기준점에선 0.5 → 2번째도 나감
f = mk(NEW, P_NEW, my_id=2, ppath=[(1.2, 0.0), (0.5, 0.0)])
tick(f, upto=21); step_success(f); tick(f, upto=44)
check('(R4) ③ 은 기준점에서 잰다: 1번째 뒤에도 2번째 (42 s)', len(f.sent) == 2 and 42.0 <= f.sent[1][0] <= 43.0, str(f.sent))


# R6: 10 Hz Phase 1 이 1 Hz cycle tick 보다 먼저 후진 결과를 거두는 순서
def p1_first(mod):
    f = mk(mod, P_NEW, my_id=2, agent_pause_timeout_sec=100.0, _agent_clear_start_time=None, _v2_target_moving=False,
           _v2_mutual_applied=False, _v2_prio_reeval_t=None, _backoff_done_for=None, _agent_replan_retry=0,
           _agent_last_release_t=None, _agent_last_elapsed=0.0, _agent_last_target_id=None)
    f._agent_pause_start_time = f.now()
    f._agent_reset_osc = lambda: None
    f.replans = []
    f._publish_replan = lambda *a, **k: f.replans.append(sec(f.now()))
    tick(f, upto=21)
    step_success(f)
    f.adv(0.1)
    r = f._cls._v2_phase1_tick(f, f.now())
    return f, r


f, r = p1_first(NEW)
check('(R6) Phase 1 이 먼저 거둠: True (v1 분기 건너뜀), 대기 시한 100 그대로, 정지 유지 시작, step 1, replan·resume 발행 0',
      r is True and f.agent_pause_timeout_sec == 100.0 and f._swap_hold_since is not None and f._swap_steps == 1
      and not f._swap_step_active and not f.replans and not f.pub_cmd_resume.sent, f'r {r} to {f.agent_pause_timeout_sec}')


# R7: 정적 last goal 대기 (DRIVING) + 실제 cycle tick 2 step → 정지 유지 → 해제 → STOP 시각 = 100 + 멈춘 구간
def static_run(mod, P):
    f = mk(mod, P, my_id=2, status='DRIVING', static=True, static_is_last_goal_occupied_=True,
           _last_goal_occupied_false_start_time=None)
    f._pause_start_time = f.now()
    f._check_nav_stop_watchdog = lambda now: None
    t_stop = None
    for k in range(1, 220):
        tick(f, 1)
        if f._swap_step_active and f._backup_state == 'sending' and k >= f.sent[-1][0] + 2:
            step_success(f)
        f._cls.check_collision_obstacle(f)
        if f.pub_cmd_stop.sent and t_stop is None:
            t_stop = k
    held = [float(m.split('멈춘 ')[1].split('s')[0]) for _, m in f.log.msgs if '대기 시계는 멈춘' in m]
    return t_stop, f.sent, held


tn, sn, hn = static_run(NEW, P_NEW)
to_, so_, _ = static_run(OLD, P_OLD)
check(f'(R7) 정적 last goal 통합: NEW 후진 {sn}, 멈춘 구간 {hn} → STOP {tn} s (기대 100 + 합) / OLD STOP {to_} s',
      len(sn) == 2 and hn and tn is not None and abs(tn - (100 + sum(hn))) <= 2 and tn >= 140 and to_ == 100, f'{tn} {hn}')

# R10: 움직이는 구성원 guard — 변위 0.05 m 지만 속도 이력이 있는 상대 / 0.2 m 갔다가 돌아온 상대
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=19)
a = f._cached_agents[1]
p = a.current_pose.pose.position
t = sec(f.now()) + 1.0
p.x = 1.85
f._agent_hist[1] = [(t - 1.0 + 0.1 * k, 1.75 + 0.01 * k, 0.0) for k in range(11)]     # 0.1 m/s, 기준에서 0.05 m
f.partner_moving = True
tick(f, 1)
sp_mv = f._cls._agent_is_moving(f, a, f.now())
s20, sig20 = list(f.sent), f._cycle_sig
f.partner_moving = False
tick(f, upto=23)
# 움직이는 상대는 cycle 사슬에서 빠지므로 (_cycle_blocker_of 'moving' → None) 첫 시도 시각에는 후진이 없다 — guard 의 속도 분기는 방어용.
# 0.05 m 만 움직이고 선 상대는 비키는 로봇이 아니다 (0.1 m 부터 1회, 0.08 m 미만은 격자 흔들림) → 사슬이 다시 잡히면 내가 비킨다.
check(f'(R10) 상대 변위 0.05 m + 속도 0.1 m/s (moving {sp_mv}): 20 s 에 사슬 끊김 ({sig20})·후진 0 → 멈춘 뒤 0.05 m 는 흔들림으로 보고 '
      f'{first_send(f)} s 에 후진',
      sp_mv and not s20 and sig20 is None and f.sent and 22.0 <= f.sent[0][0] <= 23.0 and f._swap_vacater.get((1, 2)) == 2, str(f.sent))
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=10)
move_partner(f, 0.2); tick(f, 1)
move_partner(f, -0.2); tick(f, upto=50)
check('(R10) 상대가 0.2 m 갔다가 원위치 → vacater 기억으로 50 s 까지 내 후진 0', not f.sent and f._swap_vacater.get((1, 2)) == 1
      and abs(f._cached_agents[1].current_pose.pose.position.x - 1.8) < 1e-9, str(f.sent))

# R11 U5: B 만 켬 (A 끔) — READY 2.63 m, gate 거부 → _cycle_done 없음, BackUp·곡선 0, 5 s 마다 재확인
f = mk(NEW, dict(P_NEW, cycle_swap_gate_enable=False), my_id=1, d=2.63)
tick(f, upto=60)
gl = [m for l, m in f.log.msgs if '[V2 gate]' in m]
check(f'(R11 U5) B 만 켬: READY 2.63 m 순환 검출 {f._cycle_sig}, 후진 0·곡선 0, _cycle_done 없음, gate 보류 {len(gl)}회 (5 s 간격), swap 로그 0',
      f._cycle_sig == (1, 2) and not f.sent and not f.yields and not f._cycle_done and 8 <= len(gl) <= 12
      and not f.log.any('[V2 swap]'), str(gl[:2]))
# R11 U7: READY + B1 pause 의 last goal 100 s STOP — goal 이 없으므로 정지 완료 대기 미무장 (D 적용)
tn0, fn0 = phase1_stop(NEW, P_NEW, False)
check(f'(R11 U7) READY TYPE_12 last goal (pause): STOP {tn0} s, nav_stop_complete_ 미무장 ({fn0.nav_stop_complete_})',
      tn0 == 100 and fn0.nav_stop_complete_ is True and fn0.current_robot_status == 'READY', str(fn0.nav_stop_complete_))

# ======================================================================== (RR) 재검토 반영
print('\n=== (RR) [10-06 D26-A 재검토] 현장 Traj 시야·로봇 단위 누적·상대 다가옴·hold gate·내 정보 없음')
SP = 0.077                                       # 현장 plan_truncated_short 간격 (relay.log: 52점 / 4 m)


def hpath(d, n=10, gap=2):
    """현장 이웃 경로: path[0, gap, 2gap, ...] 10점 (nDrivingPathIndexGap=2 → 시야 ~1.4 m). 나를 향해 -x."""
    return [(d - gap * i * SP, 0.0) for i in range(n)]


def setpath(a, pts):
    a.truncated_path.poses = [NS(pose=NS(position=NS(x=x, y=y, z=0.0))) for x, y in pts]


def cycle_logs(f):
    return [m for _, m in f.log.msgs if '[V2 gate]' in m]


# RR1 (finding 1 [High]) 10점 가득 = 시야 끝 → goal 모름 → hold (예전: 끝점 0.61 을 goal 로 보고 20 s 에 후진)
res = {}
for d in (1.8, 2.0, 2.2, 2.63, 3.0):
    f = mk(NEW, P_NEW, my_id=2, d=d, ppath=hpath(d))
    tick(f, upto=60)
    res[d] = (f._cls._cycle_goal_swap(f, [2, 1], f.now(), True, False), len(f.sent), len(f.yields), len(cycle_logs(f)))
check('(RR1) 현장 10점 시야 경로 (끝 = 시야 끝): 1.8~3.0 m 모두 hold, 맞바꿈 후진 0·예전 순환 후진 0·곡선 0, "10점 가득" 로그',
      all(v[0] == (1, 'hold') and v[1:] == (0, 0, 0) for v in res.values()) and f.log.any('10점 가득'), str(res))
# sim 예전 relay (10점을 goal 까지 늘림, 끝 = 내 뒤 0.6 m 의 진짜 goal) — 10점이면 끝을 믿지 않는다 (보수적 hold)
f = mk(NEW, P_NEW, my_id=2, d=2.0, ppath=[(2.0 - k * (2.6 / 9), 0.0) for k in range(10)])
tick(f, upto=60)
check('(RR1) 10점이 goal 까지 늘린 경로라도 10점이면 hold (후진 0)', not f.sent and not f.yields
      and f._cls._cycle_goal_swap(f, [2, 1], f.now(), True, False) == (1, 'hold'), str(f.sent))
# 10점 미만 = 시야 안에서 끝남 = 끝점이 goal
f = mk(NEW, P_NEW, my_id=2, d=1.8, ppath=hpath(1.8, n=9)[:-1] + [(0.3, 0.0)])          # 9점, 끝 = 내 앞 0.3 m
tick(f, upto=22)
fb = mk(NEW, P_NEW, my_id=2, d=1.8, ppath=[(1.8 - k * (2.4 / 8), 0.0) for k in range(9)])   # 9점, 끝 = 내 뒤 0.6 m
tick(fb, upto=60)
check('(RR1) 10점 미만 (9점): 끝 = goal → 내 앞 0.3 m 면 20 s 에 0.45 / 내 뒤 0.6 m 면 C 필터 거부 (path)',
      f.sent and 20.0 <= f.sent[0][0] <= 21.0 and f.sent[0][1] == 0.45
      and not fb.sent and any('쪽으로 다가감' in m and 'path' in m for _, m in fb.log.msgs), f'{f.sent} {fb.sent}')
# 출처 판정: 10점 → horizon, 9점 → path, 빈 경로 → none
f = mk(NEW, P_NEW, my_id=2)
a = f._cached_agents[1]
setpath(a, hpath(1.8)); s10 = f._cls._swap_partner_goal(f, a)
setpath(a, hpath(1.8, n=9)); s9 = f._cls._swap_partner_goal(f, a)
setpath(a, []); s0 = f._cls._swap_partner_goal(f, a)
check(f'(RR1) 출처: 10점 {s10} / 9점 {s9[1]} / 빈 경로 {s0}',
      s10 == (None, 'horizon') and s9[1] == 'path' and abs(s9[0][0] - (1.8 - 16 * SP)) < 1e-9 and s0 == (None, 'none'))
# 기억: 10점 시야 경로를 보며 기억한 끝은 진짜 끝이 아니다 → PAUSE (빈 경로) 뒤 쓰지 않는다
f = mk(NEW, P_NEW, my_id=2)
a = f._cached_agents[1]
setpath(a, hpath(1.8)); f._cls._swap_note_goal(f, a)
m10 = f._swap_goal_mem.get(1)
setpath(a, []); a.status.phase = 15
tick(f, upto=60)
check(f'(RR1) PAUSE 상대 (빈 경로) + 기억이 10점 시야 끝 {m10} → goal 모름, hold, 후진 0',
      m10 is not None and m10[4] is False and not f.sent and not f.yields and f.log.any('goal 정보 없음'), str(f.sent))
# 기억: 진짜 끝 (9점) 을 본 뒤 10점 시야를 보면 덮어써서 쓰지 않는다 (새 명령일 수 있다)
f = mk(NEW, P_NEW, my_id=2)
a = f._cached_agents[1]
setpath(a, [(1.3, 0.0), (0.8, 0.0), (0.3, 0.0)]); f._cls._swap_note_goal(f, a)
mt = f._swap_goal_mem.get(1)
setpath(a, hpath(1.8)); f._cls._swap_note_goal(f, a)
setpath(a, []); a.status.phase = 15
g = f._cls._swap_partner_goal(f, a)
check(f'(RR1) 진짜 끝 기억 {mt} 뒤 10점 시야 관측 → 덮어씀 (끝 아님) → PAUSE 에서 {g}', mt[4] is True and g == (None, 'mem-horizon'))  # [10-07 P4] 원본 'none'
# phase 3 + 10점 경로 (주행 중 대기): ready_assume 은 경로 없는 phase 3 (현장 READY) 에만 → hold, 사전 점검도 거부
f = mk(NEW, P_NEW, my_id=2, ppath=hpath(1.8))
why = f._cls._swap_step_blocked(f, f.now(), f.pose, -0.45, 0.0, 0.45, f._cached_agents[1])
fr = mk(NEW, P_NEW, my_id=2)                                     # 경로 없는 phase 3 = 현장 READY → (a) 처럼 진행
tick(fr, upto=22)
check(f'(RR1) phase 3 + 10점 경로: ready_assume 적용 안 함 → 사전 점검 "{why}" / 경로 없는 phase 3 은 그대로 20 s',
      why is not None and 'horizon' in why and 'C 필터 평가 불가' in why and fr.sent and 20.0 <= fr.sent[0][0] <= 21.0)
# 두 대 모두 현장 10점 시야만 보는 맞바꿈 → 둘 다 hold, 움직임 0 (예전: 시야 끝을 goal 로 보고 한 대가 20 s 에 후진)
f1, f2 = duo(d=2.0, T=60, k1=dict(ppath=hpath(2.0)), k2=dict(ppath=hpath(2.0)))
check('(RR1) 두 대 연결, 서로 10점 시야 경로: 둘 다 후진·곡선 0', not f1.sent and not f2.sent and not f1.yields and not f2.yields,
      f'{f1.sent} {f2.sent}')

# RR2 (finding 2 [Medium]) 세 번째 로봇과 쌍이 바뀌어도 기준점·누적은 로봇 단위
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=44); step_success(f); tick(f, upto=70)
f._cached_agents[3] = agent(3, -0.9 - 1.5, 0.5, 0.0)
f._cls._v2_swap_step_tick(f, f.now(), (2, 3), 3)              # (2,3) 맞바꿈 한 틱
mid = (f._swap_pair, f._swap_steps, f._swap_anchor, dict(f._swap_vacater))
del f._cached_agents[3]
f.me_still0 = f.now(); f.his_still0 = f.now()
tick(f, upto=150)
check(f'(RR2) 2회 뒤 (2,3) 한 틱 → 쌍 {mid[0]}, 횟수 {mid[1]}, 기준점 {mid[2]} 유지 / (1,2) 로 돌아와 150 s 까지 추가 후진 0 '
      f'(기준점에서 {-f.pose[0]:.2f} m ≤ 0.95)',
      mid[0] == (2, 3) and mid[1] == 2 and mid[2] == (0.0, 0.0) and mid[3].get((1, 2)) == 2 and len(f.sent) == 2
      and abs(f.pose[0] + 0.9) < 1e-9 and f._swap_steps == 2 and f._swap_anchor == (0.0, 0.0), f'{mid} sent {f.sent}')
# 1회 뒤 세 번째 로봇과 1회 → 합 2회 (0.9 m), 그 뒤 어느 쌍에서도 더 없음
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
f._cached_agents[3] = agent(3, -0.45 - 1.6, 0.0, 0.0)
f.his_still0 = f.now() - Duration(seconds=30.0)
for _ in range(40):                                              # 나 (2) 는 3 보다 우선 → 대신 비킴 순번 (28 s)
    f.adv(1.0); refresh(f)
    f._cls._v2_swap_step_tick(f, f.now(), (2, 3), 3)
    if f._swap_step_active and f._backup_state == 'sending':
        step_success(f)
        f.adv(1.0); f._cls._v2_swap_housekeeping(f, f.now())
n23 = len(f.sent)
for _ in range(40):
    f.adv(1.0); refresh(f)
    f._cls._v2_swap_step_tick(f, f.now(), (2, 3), 3)
del f._cached_agents[3]
f.me_still0 = f.now(); f.his_still0 = f.now()
tick(f, upto=200)
check(f'(RR2) (1,2) 1회 → (2,3) 1회 {f.sent} → 합 2회·기준점에서 {-f.pose[0]:.2f} m, 이후 두 쌍 모두 추가 0 (상한 소진)',
      n23 == 2 and len(f.sent) == 2 and abs(f.pose[0] + 0.9) < 1e-9 and f._swap_steps == 2 and f.log.any('상한 2회 소진')
      and f._swap_anchor == (0.0, 0.0), f'{f.sent} steps {f._swap_steps}')
# 후진 진행 중에는 쌍을 바꾸지 않는다
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
f._cached_agents[3] = agent(3, -2.0, 0.0, 0.0)
f._cls._v2_swap_step_tick(f, f.now(), (2, 3), 3)
check('(RR2) 후진 진행 중 다른 쌍 (2,3) → 쌍 그대로 (1,2)·횟수 1', f._swap_pair == (1, 2) and f._swap_steps == 1
      and f._swap_step_active, str(f._swap_pair))
# 기준점은 여전히 2.0 m 정상 주행·SUCCEEDED 에만 지운다 (쌍 바뀜은 아님)
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
f._cached_agents[3] = agent(3, -2.0, 0.0, 0.0)
f._cls._v2_swap_step_tick(f, f.now(), (2, 3), 3)
held_after_switch = (f._swap_hold_since is None and f._swap_freeze_since is None)
f.pose = (2.3, 0.0, 0.0); f.is_processing_agent_pause = False
tick(f, 1)
check('(RR2) 쌍 바뀜은 정지 유지만 끝냄 (기준점 유지) → 기준점에서 2.0 m 넘게 주행하면 그때 지움',
      held_after_switch and f._swap_anchor is None and f._swap_steps == 0 and not f._swap_vacater, str(f._swap_anchor))

# RR3 (finding 3 [Low-Med]) 내 1번째 뒤 상대가 0.3 m 다가와 섬 → 비키는 것 아님, 기준 자세 다시 잡고 2번째 진행
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
move_partner(f, -0.3)
tick(f, upto=120)
check(f'(RR3) 상대가 0.3 m 다가와 섬: 2번째 {f.sent[1:2]} (상대 정지 + 20 s ≈ 43 s), vacater=나 유지, "멀어지지 않음" 로그',
      len(f.sent) == 2 and 43.0 <= f.sent[1][0] <= 44.0 and f._swap_vacater.get((1, 2)) == 2 and f.log.any('멀어지지 않음'),
      str(f.sent))
# 대조: 상대가 0.3 m 멀어지면 (비키는 중 / 지나가는 중) 2번째 없음
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
move_partner(f, +0.3)
tick(f, upto=120)
check('(RR3) 대조: 상대가 0.3 m 멀어짐 → 2번째 없음 (120 s)', len(f.sent) == 1, str(f.sent))
# 내 후진 동안 상대가 0.2 m 다가와 섬 → 정지 유지 시작에 기준 자세 다시 잡음 → 2번째는 정지 유지 + 20 s
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21)
move_partner(f, -0.2)
step_success(f)
tick(f, upto=22)
pa22 = f._swap_partner_anchor
tick(f, upto=60)
check(f'(RR3) 후진 중 상대 0.2 m 다가옴 → 정지 유지 시작에 기준 자세 {pa22} 로 다시 잡음 → 2번째 {f.sent[1:2]}',
      pa22 is not None and abs(pa22[0] - 1.6) < 1e-9 and len(f.sent) == 2 and 42.0 <= f.sent[1][0] <= 43.0, str(f.sent))
# 첫 후진 전 (vacater 미정) 상대가 다가와 섬 → vacater=상대 로 잘못 기억하지 않는다 → 상대 정지 + 20 s 에 내가
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=10)
move_partner(f, -0.2)
tick(f, upto=40)
check(f'(RR3) 첫 후진 전 상대가 0.2 m 다가와 섬 → vacater=상대 아님, {first_send(f)} s 에 내가 (상대 정지 10 s + 20 s)',
      f.sent and 30.0 <= f.sent[0][0] <= 31.0 and f._swap_vacater.get((1, 2)) == 2, str(f.sent))

# RR4 (finding 4 [Low]) 'hold' 에도 swap gate 기억 → STOP 뒤 unwedge·push·standoff 거부
f = mk(NEW, P_NEW, my_id=2)
a = f._cached_agents[1]; a.truncated_path.poses = []; a.status.phase = 15
tick(f, upto=40)
v = f._cls._cycle_goal_swap(f, [2, 1], f.now(), True, False)
f.is_processing_agent_pause = False                             # 100 s STOP 등으로 대기가 풀림 → coord_wait false
rn = {c: f._cls._retreat_gate_check(f, c) for c in ('_v2_unwedge_tick', '_v2_push_tick', '_v2_standoff_tick', '_junction_escape')}
fo = mk(NEW, P_OFF, my_id=2)
ao = fo._cached_agents[1]; ao.truncated_path.poses = []; ao.status.phase = 15
tick(fo, upto=5); fo.is_processing_agent_pause = False
ro = fo._cls._retreat_gate_check(fo, '_v2_unwedge_tick')
f.adv(31.0)
rl = f._cls._retreat_gate_check(f, '_v2_unwedge_tick')
check(f'(RR4) hold (PAUSE 상대, goal 모름) {v}: 쌍 {f._swap_pair}·확인 시각 기억, 후진·시계 정지 없음 → STOP 뒤 unwedge·push·standoff 거부, '
      f'junction 평소대로 / OFF 는 허용 {ro} / 30 s 뒤 평소대로 {rl}',
      v == (1, 'hold') and f._swap_pair == (1, 2) and f._swap_seen_t is not None and not f.sent and f._swap_freeze_since is None
      and rn == {'_v2_unwedge_tick': False, '_v2_push_tick': False, '_v2_standoff_tick': False, '_junction_escape': True}
      and ro is True and rl is True, f'{rn}')
# hold 는 100 s 시계를 멈추지 않는다 (Q26 시계 정지는 후진·정지 유지에만)
tn_h, fh = phase1_stop(NEW, P_NEW, False)
check(f'(RR4) hold 는 대기 시계 정지 아님: STOP {tn_h} s (100)', tn_h == 100)
# 경계 hold (상대 goal 0.9 m) 도 기억
f = mk(NEW, P_NEW, my_id=2, ppath=[(1.3, 0.0), (0.9, 0.0)])
tick(f, upto=10)
check('(RR4) 경계 hold (상대 goal 0.9 m) 도 swap gate 기억', f._swap_pair == (1, 2) and f._swap_seen_t is not None and not f.sent
      and f.states and any('hold vs 1' in s for s in f.states), str(f.states[:3]))

# RR5 (finding 5 [Low]) 내 정보 없음 → 비키지 않는다 (예전: machine_id 로 떨어져 둘 다 vacater)
def _rr5(f1, f2):
    for g in (f1, f2):
        g._agent_pause_since[2] = g.now() - Duration(seconds=70.0)     # 관측 PAUSE 70 s → aging 1 단계 (2 가 우선)
    f2._cached_agents.pop(2, None)                                     # 2 는 관제가 자기 정보를 안 돌려줌


f1, f2 = duo(T=60, setup=_rr5)
pa_ = f1._cls._swap_i_have_priority(f1, f1._cached_agents[2], f1.now())
pb_ = f2._cls._swap_i_have_priority(f2, f2._cached_agents[1], f2.now())
check(f'(RR5) 1 은 내 정보 있음 (prio {pa_}), 2 는 없음 (prio {pb_}): 1 만 20 s 에 비킴, 2 의 후진 0 (동시 이동 0)',
      pa_ is False and pb_ is None and f1.sent and 20.0 <= f1.sent[0][0] <= 21.0 and not f2.sent
      and f2._swap_vacater.get((1, 2)) == 1, f'{f1.sent} {f2.sent}')
# 이미 내가 비키는 로봇이면 (vac == 나) 우선순위를 보지 않으므로 내 정보가 사라져도 2번째는 간다
f = mk(NEW, P_NEW, my_id=2)
tick(f, upto=21); step_success(f); tick(f, upto=23)
f._cached_agents.pop(2, None)
tick(f, upto=50)
check(f'(RR5) vacater=나 확정 뒤 내 정보 없어짐 → 2번째 그대로 {f.sent[1:2]}', len(f.sent) == 2 and 42.0 <= f.sent[1][0] <= 43.0,
      str(f.sent))
# dynamic_priority 끔 → machine_id 그대로 (양쪽이 같은 규칙)
f = mk(NEW, dict(P_NEW, dynamic_priority_enable=False), my_id=2, self_info=False)
tick(f, upto=22)
check('(RR5) dynamic_priority 끔 + 내 정보 없음 → machine_id (2 = vacater) 로 20 s 에', f.sent and 20.0 <= f.sent[0][0] <= 21.0,
      str(f.sent))

# ======================================================================== (B) B1 · B-blocker
print('\n=== (B) B1: READY TYPE_12 는 pause, B-blocker: 잠금 대상 한 대만 3.2 m')


def b1(mod, P, status, last=True, body=2.63):
    f = mk(mod, P, my_id=1, d=body, status=status, latest_agent_target_id=2, latest_agent_collision_xy=(body, 0.0),
           latest_agent_goal_occupied=True, latest_agent_last_goal_occupied=last, _v2_pending_mode='pause',
           _v2_pending_timeout=None, _v2_reason='', _v2_target_moving=False, _v2_mutual_applied=False)
    cmd, st_ = f._cls._decide_v2(f, f._cached_agents[2], f.latest_agent_collision_xy)
    return st_, f._v2_pending_mode, f._v2_goal_occ_wait


for status, last, exp_new in (('READY', True, 'pause'), ('READY', False, 'pause'), ('DRIVING', True, 'slow'),
                              ('PAUSED', True, 'slow')):
    n, o, off = b1(NEW, P_NEW, status, last), b1(OLD, P_OLD, status, last), b1(NEW, P_OFF, status, last)
    check(f'(B1) {status} {"마지막" if last else "중간"} goal 점유 body 2.63: NEW {n[1]} (기대 {exp_new}) / OFF {off[1]} / OLD {o[1]}',
          n[0] == MST.TYPE_12 and n[1] == exp_new and off[1] == 'slow' and o[1] == 'slow' and off == o)
n, o = b1(NEW, P_NEW, 'READY', True, 1.6), b1(OLD, P_OLD, 'READY', True, 1.6)
check('(B1) 2.2 m 안 (body 1.6) 은 원래 pause — NEW == OLD', n[1] == o[1] == 'pause')


def cyc_detect(mod, P, d, phase=3, stop_type=MST.TYPE_12, goal_occ=True, third=None, status='READY'):
    f = mk(mod, P, my_id=1, d=d, pphase=phase, status=status)
    f.current_agent_stop_type = stop_type
    f._v2_goal_occ_wait = goal_occ
    if third is not None:
        f._cached_agents[3] = agent(3, third[0], third[1], third[2], phase=3)
        refresh(f)
    return f, f._cls._detect_cycle(f, f.now())


for d, exp_new, exp_off in ((2.4, [1, 2], [1, 2]), (2.63, [1, 2], None), (3.1, [1, 2], None), (3.3, None, None)):
    _, cn = cyc_detect(NEW, P_NEW, d)
    _, cf = cyc_detect(NEW, P_OFF, d)
    _, co = cyc_detect(OLD, P_OLD, d)
    check(f'(B-blocker) READY TYPE_12 상대 {d} m (cross_agent_id 0): NEW {cn} (기대 {exp_new}) / OFF {cf} / OLD {co}',
          cn == exp_new and cf == exp_off and co == exp_off)
for ph, exp in ((0, None), (10, None), (4, None), (15, [1, 2]), (3, [1, 2])):
    _, cn = cyc_detect(NEW, P_NEW, 2.63, phase=ph)
    check(f'(B-blocker) 상대 phase {ph}: {cn} (기대 {exp}; 0 immobile, 4·10 working 은 사슬 제외)', cn == exp)
_, cn = cyc_detect(NEW, P_NEW, 2.63, stop_type=MST.TYPE_9, goal_occ=False)
check('(B-blocker) 내 잠금이 TYPE_9 (goal 점유 아님) 이면 반경 확장 없음 → None', cn is None)
# 잠금 대상이 아닌 로봇 (3) 은 2.5 m 유지: 3 이 내 옆 2.8 m (0, 2.8) 에서 나를 봐도 (반경 3.2 면 나) 사슬 간선이 아니다
f, _ = cyc_detect(NEW, P_NEW, 2.63, third=(0.0, 2.8, -math.pi / 2))
r3 = f._cls._cycle_blocker_of(f, 3, f.now())
f.cycle_blocker_swap_m = 0.0
r3_off = f._cls._cycle_blocker_of(f, 3, f.now())
f.cycle_blocker_swap_m = 3.2; f._locked_target_id = 3
r3_locked = f._cls._cycle_blocker_of(f, 3, f.now())     # 대조: 3 을 잠갔다면 나
check('(B-blocker) 잠금 대상 아닌 로봇 3 (2.8 m, 나를 봄): NEW 반경 확장 없음 → None (OFF 와 같음) / 대조: 3 을 잠갔으면 나(1)',
      r3 is None and r3_off is None and r3_locked == 1, f'{r3} {r3_off} {r3_locked}')

# U2: 두 READY 로봇 2.63 m — B1 pause 로 잠근 뒤 1 tick 안에 cycle 검출 (flag 끄면 slow 라 대기 아님)
for P, exp in ((P_NEW, True), (P_OFF, False)):
    f = mk(NEW, P, my_id=1, d=2.63, latest_agent_target_id=2, latest_agent_collision_xy=(2.63, 0.0),
           latest_agent_goal_occupied=True, latest_agent_last_goal_occupied=True, _v2_pending_mode='pause',
           _v2_pending_timeout=None, _v2_reason='', _v2_target_moving=False, _v2_mutual_applied=False)
    f._cls._decide_v2(f, f._cached_agents[2], f.latest_agent_collision_xy)
    f._v2_mode = f._v2_pending_mode                       # Phase 0 잠금 (_agent_lock_finish) 이 하는 대입
    tick(f, 1)
    check(f'(B U2) READY 2.63 m 맞바꿈, {"NEW" if exp else "OFF"}: mode {f._v2_mode}, 1 tick 에 cycle 검출 {f._cycle_sig}',
          (f._cycle_sig == (1, 2)) == exp)

# ======================================================================== (C) 꺼짐 == OLD, v2off
print('\n=== (C) 모든 enable 끔 → OLD 와 같음, v2_enable=false 무영향')


def scenario(mod, P, d, status='READY'):
    f = mk(mod, P, my_id=2, d=d, status=status)
    tick(f, upto=70)
    return f.sent, f.states, [m for _, m in f.log.msgs if '[V2 gate]' in m or '[V2 cycle]' in m], f.yields


for d, status in ((1.2, 'READY'), (1.8, 'READY'), (1.2, 'DRIVING'), (2.4, 'PAUSED')):
    a_, b_ = scenario(NEW, P_OFF, d, status), scenario(OLD, P_OLD, d, status)
    check(f'(C) OFF == OLD: {status} {d} m 70 s — 후진 {a_[0]} / 곡선 {len(a_[3])}, 상태·gate·cycle 로그 같음',
          a_ == b_, f'OFF {a_[0]} {a_[1][:4]} | OLD {b_[0]} {b_[1][:4]}')
# v2_enable=false: cycle tick 무동작, 결정은 v1 트리 (NEW 켬 == OLD)
for P in (P_NEW,):
    f = mk(NEW, dict(P, v2_enable=False), my_id=2)
    f.v2_enable = False
    tick(f, upto=40)
    check('(C) v2_enable=false (NEW yaml): cycle·맞바꿈 무동작 (후진·상태·로그 0)', not f.sent and not f.states and not f.log.msgs)


def v1_decide(mod, P):
    f = mk(mod, dict(P, v2_enable=False), my_id=1, d=2.63, latest_agent_target_id=2, latest_agent_collision_xy=(2.63, 0.0),
           latest_agent_goal_occupied=True, latest_agent_last_goal_occupied=True, _v2_pending_mode='pause',
           _v2_pending_timeout=None, _v2_reason='', use_reroute=False)
    f.v2_enable = False
    f._check_vehicle_rerouting_path = lambda a, xy: False
    r = f._cls._decide_obstacle_action(f, 2, f.latest_agent_collision_xy)
    return r, f._v2_pending_mode


rn, ro = v1_decide(NEW, P_NEW), v1_decide(OLD, P_OLD)
check(f'(C) v2_enable=false READY TYPE_12 결정: NEW {rn} == OLD {ro}', rn == ro)

# ======================================================================== (S3) [10-07 D26-A swap3] 결정 불필요 수정
print('\n=== (S3) [10-07 D26-A swap3] P1-1 교차로 경계 clip · P2-1 같은 명령 내부 출발 · P2-2 최초 검출 기준점 · P2-3 출발 보류 · P4 출처 문구')
AB_P = STAGED + 'AB/fleet_decision_node.py'                  # 수정 전 (amhs ad089d2b 와 같은 사본)
AB = load(AB_P, 'fd_ab')
P_AB = node_params(AB_P, NEW_Y)


def s3_fields(**k):
    """check_collision_agent (Early Exit) 를 실제 코드로 돌리기 위한 필드."""
    d = dict(status_fields(), agent_collision_status=True, delay_after_agent_action=False, delay_after_agent_start_time=None,
             latest_agent_target_id=1, _v2_pending_mode='pause')
    d.update(k)
    return d


def s3_mk(mod, P, goals=((1.8, 0.0, math.pi),), **kw):
    """d26 형: 나 (2) 는 (0,0), 상대 (1) 는 (1.8,0) = 내 goal 위 (READY, TYPE_12). goals = 내 남은 goal (/remaining_goals)."""
    f = mk(mod, P, my_id=2, **s3_fields(**kw))
    f._prev_goals = [tuple(g) for g in goals]
    f._check_nav_stop_watchdog = lambda now: None
    f._agent_release = lambda now, after_replan=False: None
    return f


def cca(f, n=1, dt=0.1):
    for _ in range(n):
        f.adv(dt)
        f._cls.check_collision_agent(f)


def after_first_hold(f):
    """20 s 에 1번째 후진 → 성공 → 22 s 정지 유지 시작."""
    tick(f, upto=21); step_success(f); tick(f, upto=22)


# ---- P2-1
f = s3_mk(NEW, P_NEW, goals=((6.0, 3.0, 0.0),))               # 내 goal 이 상대 자리가 아님 → P2-3 무관, P2-1 만
after_first_hold(f)
h0, g0 = f._swap_hold_since, f._swap_hold_goals
st(f, 'RECEIVED_GOAL')
kept = f._swap_hold_since is not None and f._swap_freeze_since is not None
fa = s3_mk(AB, P_AB, goals=((6.0, 3.0, 0.0),))
after_first_hold(fa)
st(fa, 'RECEIVED_GOAL')
check(f'(S3 P2-1) 같은 명령의 내부 출발 READY→RECEIVED_GOAL (goal 그대로 {g0}): 정지 유지·시계 정지 그대로, "정지 유지 계속" 로그 / '
      f'수정 전 (AB) 은 같은 전환에 해제',
      h0 is not None and g0 == ((6.0, 3.0),) and kept and f.log.any('정지 유지 계속') and not f.log.any('정지 유지 끝 — 새 명령 (READY -> RECEIVED_GOAL)')
      and fa._swap_hold_since is None and fa.log.any('정지 유지 끝 — 새 명령 (READY -> RECEIVED_GOAL)') and f._swap_steps == 1,
      f'{f._swap_hold_since} {f._swap_freeze_since}')
f.current_robot_status = 'DRIVING'
tick(f, upto=51)
h51 = f._swap_hold_since is not None
tick(f, upto=53)
check('(S3 P2-1) 유지된 정지 유지는 예전 해제 조건 (30 s 경과) 으로 끝난다 (51 s 유지, 53 s 해제)',
      h51 and f._swap_hold_since is None and f.log.any('정지 유지 30s 경과'))
# goal 목록이 바뀐 출발 (READY 중 새 명령으로 대체) → 새 명령으로 보고 해제
f = s3_mk(NEW, P_NEW, goals=((6.0, 3.0, 0.0),))
after_first_hold(f)
f._prev_goals = [(7.0, -3.0, 0.0)]
st(f, 'RECEIVED_GOAL')
check('(S3 P2-1) READY 중 goal 목록이 바뀐 뒤 출발 → 새 명령으로 해제 (상한 그대로 step 1)',
      f._swap_hold_since is None and f._swap_freeze_since is None and f.log.any('정지 유지 끝 — 새 명령 (READY -> RECEIVED_GOAL)')
      and f._swap_steps == 1 and f._swap_hold_goals is None)
# 종료 상태를 거친 새 명령 (CANCELED → READY) 은 예전대로 해제
f = s3_mk(NEW, P_NEW, goals=((6.0, 3.0, 0.0),))
after_first_hold(f)
f.current_robot_status = 'READY'
st(f, 'CANCELED')
check('(S3 P2-1) 종료 상태 (READY→CANCELED) 는 예전대로 해제', f._swap_hold_since is None and f.log.any('명령 끝 (READY -> CANCELED)'))
# goal 목록을 모르면 (토픽 없음) 내부 출발로 본다
f = s3_mk(NEW, P_NEW, goals=())
after_first_hold(f)
st(f, 'RECEIVED_GOAL')
check('(S3 P2-1) goal 목록을 모르면 READY→RECEIVED_GOAL 은 내부 출발 (정지 유지 계속)', f._swap_hold_since is not None
      and f.log.any('정지 유지 계속'))
# 정지 유지 전 (후진 진행 중 D23 회수) 은 예전대로 푼다 — (j) 와 같은 경로
f = s3_mk(NEW, P_NEW, goals=((6.0, 3.0, 0.0),))
f._ready_since = f.now()
tick(f, upto=21)
gh = GH(); f._backup_goal_handle = gh
st(f, 'RECEIVED_GOAL')
check('(S3 P2-1) 후진 중 출발 (정지 유지 전): 회수·미산입·시계 정지 해제는 예전대로', gh.cancels == 1 and f._swap_steps == 0
      and f._swap_freeze_since is None and f._swap_hold_since is None)

# ---- P2-2
def d12_like(mod, P, ppath=None):
    """처음엔 TYPE_11 (술어 mine 거짓) 로 순환만 검출 → 예전 순환 후진처럼 0.46 m 물러난 자리로 옮김 → TYPE_12 잠금 → 맞바꿈."""
    f = mk(mod, P, my_id=2, d=1.2, _v2_goal_occ_wait=False, ppath=ppath)
    f.current_agent_stop_type = MST.TYPE_11
    tick(f, upto=3)
    sig3 = f._cycle_sig
    f.pose = (-0.46, 0.0, 0.0)                               # 예전 [V2 cycle] BackUp 0.46 m (sim d12 23:18:21.9)
    f.me_still0 = f.now()
    f._v2_goal_occ_wait = True; f.current_agent_stop_type = MST.TYPE_12
    tick(f, upto=4)
    anchor = f._swap_anchor
    auto_run(f, 120)
    return f, sig3, anchor


fn, sg, an = d12_like(NEW, P_NEW)
fo, _, ao = d12_like(AB, P_AB)
check(f'(S3 P2-2) d12 형: 기준점 = 최초 순환 검출 자리 {an} (수정 전 {ao}). 예전 후진 0.46 포함 누적: 수정 후 {fn.sent} → 출발점에서 '
      f'{-fn.pose[0]:.2f} m (≤ 0.95) / 수정 전 {fo.sent} → {-fo.pose[0]:.2f} m',
      sg == (1, 2) and an == (0.0, 0.0) and ao == (-0.46, 0.0) and -fn.pose[0] <= 0.95 + 1e-9 and len(fn.sent) == 1
      and fn.log.any('최초 순환 검출 자리') and fn.log.any('누적 상한') and -fo.pose[0] > 1.3, f'{fn.sent} {fo.sent}')
# 술어의 상대 goal 거리도 같은 자리에서 잰다: 상대 goal (진짜 끝, 3점) 이 최초 자리 앞 0.5 m → 0.46 m 물러난 지금 자리에선 0.96 m
fn, _, _ = d12_like(NEW, P_NEW, ppath=[(1.0, 0.0), (0.5, 0.0)])
fo, _, _ = d12_like(AB, P_AB, ppath=[(1.0, 0.0), (0.5, 0.0)])
vn = fn.states[[i for i, s in enumerate(fn.states) if 'swap' in s][0]] if any('swap' in s for s in fn.states) else None
vo = fo.states[[i for i, s in enumerate(fo.states) if 'swap' in s][0]] if any('swap' in s for s in fo.states) else None
check(f'(S3 P2-2) 상대 goal 거리 기준: 수정 후 최초 자리에서 0.5 m → "{vn}" / 수정 전 지금 자리에서 0.96 m (경계) → "{vo}"',
      vn == '[V2 swap] detected vs 1' and vo == '[V2 swap] hold vs 1', f'{vn} {vo}')
# 최초 검출 기록은 2.0 m 넘게 주행하면 잊고, SUCCEEDED 에 지운다. OFF 는 기록하지 않는다
f = mk(NEW, P_NEW, my_id=2, **status_fields())
tick(f, upto=3)
rec = dict(f._swap_first_xy or {})
f.pose = (-2.2, 0.0, 0.0); tick(f, 1)
gone = dict(f._swap_first_xy or {})
f2 = mk(NEW, P_NEW, my_id=2, **status_fields())
tick(f2, upto=3)
f2.current_robot_status = 'DRIVING'; st(f2, 'SUCCEEDED')
fo = mk(NEW, P_OFF, my_id=2)
tick(fo, upto=5)
check(f'(S3 P2-2) 기록 {rec} → 2.2 m 주행 뒤 {gone} / SUCCEEDED 뒤 {f2._swap_first_xy} / OFF 기록 없음 {fo._swap_first_xy}',
      rec == {(1, 2): (0.0, 0.0)} and gone == {} and not f2._swap_first_xy and not fo._swap_first_xy)

# ---- P2-3
def d26_like(mod, P, goals=((1.8, 0.0, math.pi),), **kw):
    """1번째 후진·정지 유지 뒤 상대가 검출 거리 밖 (AgentCollision Clear) — 상대는 그대로 내 goal 위."""
    f = s3_mk(mod, P, goals=goals, **kw)
    after_first_hold(f)
    f.agent_collision_status = False
    return f


f = d26_like(NEW, P_NEW)
p0 = len(f.pub_cmd_pause.sent)
cca(f, 50)                                                    # 5 s — 예전이면 3 s 에 Early Resume
blk_ready = (f.is_processing_agent_pause and not f.pub_cmd_resume.sent and f._swap_start_block_since is not None
             and len(f.pub_cmd_pause.sent) == p0 + 1)
st(f, 'RECEIVED_GOAL')                                        # navigation_manager 가 goal 점유 해제로 출발
blk_start = (f.is_processing_agent_pause and not f.pub_cmd_resume.sent and len(f.pub_cmd_pause.sent) == p0 + 2
             and f._swap_hold_since is not None and not f.log.any('[V2 reset] 새 상태 RECEIVED_GOAL'))
f.current_robot_status = 'PAUSED'
cca(f, 50); tick(f, 3)
still = f.is_processing_agent_pause and not f.pub_cmd_resume.sent
move_partner(f, -1.0); f.partner_moving = True             # 상대가 내 goal (1.8) 에서 1.0 m 비킴 (자기 goal 쪽으로)
tick(f, 1); f.partner_moving = False
rel = f._swap_start_block_since is None and f.log.any('출발 보류 끝')
cca(f, 35)
fa = d26_like(AB, P_AB)
cca(fa, 50)
check(f'(S3 P2-3) d26 형: 상대가 검출 밖이지만 내 goal 위 → Early Exit 안 함 (5 s, resume 0) {blk_ready} → 출발 (READY→RECEIVED_GOAL) '
      f'에도 대기 유지·pause 재발행·[V2 reset] 건너뜀 {blk_start} → 그대로 {still} → 상대가 1.0 m 비키면 보류 끝 {rel} → Early Exit 이 '
      f'resume {len(f.pub_cmd_resume.sent)} / 수정 전 (AB) 은 3 s 에 resume {len(fa.pub_cmd_resume.sent)}',
      blk_ready and blk_start and still and rel and len(f.pub_cmd_resume.sent) == 1 and not f.is_processing_agent_pause
      and len(fa.pub_cmd_resume.sent) == 1 and not fa.is_processing_agent_pause
      and any(s.startswith('[V2 swap] START BLOCK (Early Exit') for s in f.states)
      and any(s.startswith('[V2 swap] START BLOCK (출발 READY -> RECEIVED_GOAL') for s in f.states),
      str([s for s in f.states if 'START' in s]))
# 시한: 상대가 끝내 안 비키면 cycle_swap_start_block_sec (100 s) 뒤 풀고 (Early Exit 이 resume), 이 상황에선 다시 걸지 않는다
f = d26_like(NEW, P_NEW)
t0 = sec(f.now())
t_res = None
for _ in range(1100):
    cca(f, 1)
    if f.pub_cmd_resume.sent and t_res is None:
        t_res = sec(f.now()) - t0
eng_after = f._swap_start_block_engage(f.now(), 't')
check(f'(S3 P2-3) 상대가 안 비키면 {t_res and round(t_res)} s 에 resume (보류 100 s + Early Exit 3 s), 소진 기억으로 다시 걸지 않음',
      t_res is not None and 102.0 <= t_res <= 104.5 and f._swap_start_block_expired and eng_after is False
      and f.log.has('warn', '출발 보류 100s 소진'), str(t_res))
# 상대가 내 goal 위가 아니면 (goal 이 다른 곳) 예전대로 3 s Early Exit
f = d26_like(NEW, P_NEW, goals=((6.0, 3.0, 0.0),))
cca(f, 35)
check('(S3 P2-3) 내 goal 이 상대 자리가 아니면 출발 보류 없음 → 3 s Early Exit (예전과 같음)', len(f.pub_cmd_resume.sent) == 1
      and f._swap_start_block_since is None and not f.log.any('출발 보류'))
# 내가 비키지 않았으면 (passer, 후진 0회) 보류 없음
f = s3_mk(NEW, P_NEW)
f._swap_pair = (1, 2); f._swap_anchor = (0.0, 0.0); f._swap_steps = 0
f.agent_collision_status = False
cca(f, 35)
check('(S3 P2-3) 후진 0회 (passer) 는 출발 보류 없음 → 3 s Early Exit', len(f.pub_cmd_resume.sent) == 1 and not f.log.any('출발 보류'))
# OFF (gate 끔) == 수정 전: 3 s Early Exit
f = s3_mk(NEW, P_OFF)
f._swap_pair = (1, 2); f._swap_steps = 1
f.agent_collision_status = False
cca(f, 35)
check('(S3 P2-3) gate 끔: 출발 보류 없음 (3 s Early Exit)', len(f.pub_cmd_resume.sent) == 1 and not f.log.any('출발 보류'))
# 대기가 이미 풀린 뒤 (정지 유지 30 s 끝·Early Exit 지난 뒤) 출발해도 상대가 내 goal 위면 pause → 상대가 비키면 보류가 직접 resume
f = s3_mk(NEW, P_NEW)
after_first_hold(f)
f.is_processing_agent_pause = False; f._v2_mode = 'run'
st(f, 'RECEIVED_GOAL')
b1_ = (len(f.pub_cmd_pause.sent) == 1 and not f.pub_cmd_resume.sent and f._swap_start_block_paused)
f.current_robot_status = 'PAUSED'
move_partner(f, -1.0); f.partner_moving = True
tick(f, 1)
check(f'(S3 P2-3) 대기 없음 + 출발: pause {b1_} → 상대가 비키면 보류가 resume 1 ({len(f.pub_cmd_resume.sent)})',
      b1_ and len(f.pub_cmd_resume.sent) == 1 and f._swap_start_block_since is None)
# READY 중 goal 목록이 바뀐 출발 (새 명령) 은 내부 출발이 아니다 → 보류를 지우고 [V2 reset] 이 예전대로 푼다
f = d26_like(NEW, P_NEW)
cca(f, 10)
eng = f._swap_start_block_since is not None
f._prev_goals = [(1.8, 0.1, math.pi)]
st(f, 'RECEIVED_GOAL')
check(f'(S3 P2-3) goal 이 바뀐 출발 (보류 중이었음 {eng}) → 보류 지움·[V2 reset] resume·정지 유지 해제',
      eng and f._swap_start_block_since is None and not f.is_processing_agent_pause and len(f.pub_cmd_resume.sent) == 1
      and f._swap_hold_since is None and f.log.any('[V2 reset] 새 상태 RECEIVED_GOAL'))
# 새 명령 (종료 상태 거침) 이면 보류를 지우고 소진 기억도 지운다
f = d26_like(NEW, P_NEW)
cca(f, 10)
f.current_robot_status = 'READY'
st(f, 'CANCELED')
check('(S3 P2-3) 새 명령·명령 끝 (CANCELED) → 출발 보류 지움', f._swap_start_block_since is None and not f._swap_start_block_expired
      and f.log.any('출발 보류 끝 — 명령 끝'))

# ---- P1-1
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: x < -0.2
tick(f, upto=40)
check(f'(S3 P1-1) 목표 (-0.45) 가 교차로 안, 경계 -0.20 → 0.20 − 0.05 = 0.15 m 로 줄여 20 s 에 보냄 {f.sent}',
      len(f.sent) == 1 and f.sent[0][1] == 0.15 and 20.0 <= f.sent[0][0] <= 21.0 and f.log.any('경계 앞까지 0.45 → 0.15 m'),
      str(f.sent))
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: x < -0.1
tick(f, upto=40)
tries = [m for l, m in f.log.msgs if '사전 점검 불통과' in m and '교차로 안' in m]
check('(S3 P1-1) 경계 -0.10 → 줄인 거리 0.05 < 0.1 → 예전대로 생략 (20 s·36 s 두 번 "교차로 안" 거부, 후진 0)',
      not f.sent and len(tries) == 2, str(tries))
f = mk(NEW, P_NEW, my_id=2)
f.junc = lambda x, y: True                                    # 지금 자리부터 교차로
tick(f, upto=40)
check('(S3 P1-1) 지금 자리가 이미 교차로 → 줄이지 않음 (거부, 후진 0)', not f.sent and f.log.any('교차로 안'))
f = mk(NEW, dict(P_NEW, cycle_swap_junction_margin_m=-1.0), my_id=2)
f.junc = lambda x, y: x < -0.2
tick(f, upto=40)
check('(S3 P1-1) 여유 음수 = clip 끔 → 예전대로 거부 (후진 0)', not f.sent)
# 누적 상한과 함께: 기준점에서 0.46 m 뒤 (d18 형), 경계가 0.32 m 뒤 → min(0.45, 0.49) = 0.45 → clip 0.27
f = mk(NEW, P_NEW, my_id=2)
f._swap_pair = (1, 2); f._swap_anchor = (0.46, 0.0); f._swap_partner_anchor = (1.8, 0.0, math.pi); f._swap_steps = 1
f.junc = lambda x, y: x < -0.32
tick(f, upto=25)
check(f'(S3 P1-1) d18 형 2번째: 경계 -0.32 → 0.27 m {f.sent} (교차로를 넘지 않음, step 0.45 증가 없음)',
      f.sent and f.sent[0][1] == 0.27 and f._swap_steps == 2, str(f.sent))
# 실제 _in_junction (0.25 m·2 s 캐시) 으로: 경계 칸 캐시를 물려받지 않는다
f = mk(NEW, P_NEW, my_id=2, _map_msg=object(), junction_probe_m=1.2, junction_open_dirs=3, _junc_cache=None)
del f.__dict__['_in_junction']
f._map_free = lambda x, y, cl=None: abs(y) <= 0.6 or (-1.0 <= x <= -0.4)   # 차선 y=0, 세로 통로 x∈[-1.0,-0.4]
tick(f, upto=22)
check(f'(S3 P1-1) 실제 교차로 판정·캐시: 경계 -0.40 → 0.34 m {f.sent} (줄인 목표가 경계 캐시로 거부되지 않음)',
      f.sent and abs(f.sent[0][1] - 0.34) < 1e-6, str([m for _, m in f.log.msgs if '교차로' in m][:3]))
fo = mk(AB, P_AB, my_id=2, _map_msg=object(), junction_probe_m=1.2, junction_open_dirs=3, _junc_cache=None)
del fo.__dict__['_in_junction']
fo._map_free = f._map_free
tick(fo, upto=40)
check('(S3 P1-1) 같은 지도에서 수정 전 (AB) 은 단계를 통째로 버림 (후진 0, "교차로 안")', not fo.sent and fo.log.any('교차로 안'))

# ---- P4
def p4(mod, P, mem=None, path=None, phase=15):
    f = mk(mod, P, my_id=2)
    a = f._cached_agents[1]
    if mem is not None:
        setpath(a, mem); f._cls._swap_note_goal(f, a)
    setpath(a, path or []); a.status.phase = phase
    tick(f, upto=40)
    return f, f._cls._swap_partner_goal(f, a), [m for _, m in f.log.msgs if 'goal 정보 없음' in m]


fn, gn, ln = p4(NEW, P_NEW, mem=hpath(1.8))
fo, go, lo = p4(AB, P_AB, mem=hpath(1.8))
check(f'(S3 P4) PAUSE 상대 + 기억이 10점 시야 끝: 출처 {gn[1]} (수정 전 {go[1]}), 로그 "{ln[0] if ln else ""}" / 판정·후진 같음',
      gn == (None, 'mem-horizon') and go == (None, 'none') and ln and 'mem-horizon' in ln[0] and '경로·기억 없음' not in ln[0]
      and lo and '경로·기억 없음' in lo[0] and fn.sent == fo.sent == [] and fn.states == fo.states, str(ln[:1]))
fn, gn, ln = p4(NEW, P_NEW)
check(f'(S3 P4) 경로·기억 없음: 출처 none, 로그 "{ln[0] if ln else ""}"', gn == (None, 'none') and ln and 'no path' in ln[0]
      and '기억 없음' in ln[0])
fn, gn, ln = p4(NEW, P_NEW, path=hpath(1.8), phase=3)
check(f'(S3 P4) 지금 경로 10점 가득: 출처 horizon, 로그 "{ln[0] if ln else ""}"', gn == (None, 'horizon') and ln
      and ln[0].count('horizon') >= 1 and '10점 가득' in ln[0])
fn, gn, ln = p4(NEW, P_NEW, mem=[(1.3, 0.0), (0.8, 0.0), (0.3, 0.0)])
fn.cycle_swap_ready_assume_goal = True
a = fn._cached_agents[1]
a.current_pose.pose.position.x = 4.5                          # 기억 자리에서 2.7 m → 진짜 끝 기억 무효
fn._cls._cycle_goal_swap(fn, [2, 1], fn.now(), True, False)
check('(S3 P4) 진짜 끝 기억이 무효 (2.0 m 넘게 이동) → 출처 none, 로그 "기억은 무효"', fn.log.any('진짜 끝 기억은 무효'))
# ready_assume 판정 불변: phase 3·경로 없음·기억은 10점 시야 끝 → 수정 전과 같이 'swap'
res = []
for mod, P in ((NEW, P_NEW), (AB, P_AB)):
    f = mk(mod, P, my_id=2)
    a = f._cached_agents[1]
    setpath(a, hpath(1.8)); f._cls._swap_note_goal(f, a); setpath(a, [])
    res.append((f._cls._cycle_goal_swap(f, [2, 1], f.now(), True, False),
                f._cls._swap_step_blocked(f, f.now(), f.pose, -0.45, 0.0, 0.45, a)))
check(f'(S3 P4) ready_assume (phase 3·경로 없음·10점 기억) 판정 불변: 수정 후 {res[0]} == 수정 전 {res[1]}',
      res[0] == res[1] and res[0][0] == (1, 'swap'), str(res))

# ---- 새 파라미터 기본값
check('(S3) 새 파라미터: 선언 기본값 (gate 켤 때 적용) junction_margin 0.05·start_block_m 0.8·start_block_sec 100, '
      '클래스 기본값은 꺼짐 (-1.0 / 0.0), gate 기본 false 그대로',
      all(f'declare_parameter("{k}", {v})' in open(NEW_P, encoding='utf-8').read()
          for k, v in (('cycle_swap_junction_margin_m', '0.05'), ('cycle_swap_start_block_m', '0.8'),
                       ('cycle_swap_start_block_sec', '100.0'), ('cycle_swap_gate_enable', 'False')))
      and node_cls(NEW).cycle_swap_junction_margin_m < 0 and node_cls(NEW).cycle_swap_start_block_m == 0.0
      and P_NEW['cycle_swap_junction_margin_m'] == 0.05 and P_NEW['cycle_swap_start_block_m'] == 0.8)
# OFF == 수정 전 (AB, P_OFF 상당): 같은 시나리오에서 상태·후진·gate 로그 같음
for d, status in ((1.2, 'READY'), (1.8, 'READY'), (1.2, 'DRIVING')):
    a_ = scenario(NEW, P_OFF, d, status)
    b_ = scenario(AB, node_params(AB_P, OLD_Y), d, status)
    check(f'(S3) OFF == 수정 전 AB (OFF): {status} {d} m', a_ == b_)

# 로거 심각도 함정 정적 검사 + 바뀐 함수 목록
src = open(NEW_P, encoding='utf-8').read()
tree = ast.parse(src)
FN = ('_v2_swap_step_tick', '_swap_step_done', '_swap_release', '_swap_reset', '_v2_swap_housekeeping', '_swap_on_command',
      '_swap_gate_note', '_swap_step_blocked', '_cycle_goal_swap', '_swap_partner_goal', '_v2_cycle_tick', '_v2_phase1_tick',
      '_agent_lock_finish', '_retreat_gate_check', '_decide_v2', '_cycle_blocker_of', 'check_collision_obstacle',
      'robot_status_callback', '_backup_send', '_swap_collect', '_swap_note_goal', '_swap_path_end', '_swap_i_have_priority',
      'on_agents', '_swap_enter', '_swap_note_hold',
      # [10-07 D26-A swap3] 새·바뀐 함수
      '_swap_goal_sig', '_swap_goal_changed', '_swap_start_block_reason', '_swap_start_block_engage', '_swap_start_block_clear',
      '_swap_note_first', '_swap_first_pos', '_swap_src_text', '_swap_clip_to_junction', 'check_collision_agent')
bad, seen = [], set()
for fnode in ast.walk(tree):
    if isinstance(fnode, ast.FunctionDef) and fnode.name in FN:
        seen.add(fnode.name)
        for c in ast.walk(fnode):
            if isinstance(c, ast.Call) and (isinstance(c.func, ast.IfExp)
                                             or (isinstance(c.func, ast.Name) and c.func.id == 'getattr' and len(c.args) >= 2
                                                 and isinstance(c.args[1], ast.IfExp))):
                bad.append((fnode.name, c.lineno))
check(f'(C) 바뀐·새 함수 {len(seen)}/{len(FN)} 에 warn/error 를 조건으로 고르는 한 호출 지점 없음 (severity trap)',
      not bad and len(seen) == len(FN), str(bad))
check('(C) 새 파라미터 코드 기본값 = 꺼짐/예전 동작',
      all(f'declare_parameter("{k}", {v})' in src for k, v in (('cycle_swap_gate_enable', 'False'), ('ready_goal_occ_as_pause', 'False'),
                                                              ('cycle_blocker_swap_m', '0.0'), ('cycle_swap_mutual_sec', '20.0'),
                                                              ('cycle_swap_step_m', '0.45'), ('cycle_swap_max_steps', '2'),
                                                              ('cycle_swap_hold_sec', '30.0'), ('cycle_swap_pass_m', '1.0'),
                                                              ('cycle_swap_partner_goal_m', '0.8'),
                                                              ('cycle_swap_ready_assume_goal', 'False')))
      and P_OFF['cycle_swap_gate_enable'] is False and P_OFF['ready_goal_occ_as_pause'] is False and P_OFF['cycle_blocker_swap_m'] == 0.0)
check('(C) yaml 제안값', P_NEW['cycle_swap_gate_enable'] is True and P_NEW['ready_goal_occ_as_pause'] is True
      and P_NEW['cycle_blocker_swap_m'] == 3.2 and P_NEW['cycle_swap_max_steps'] == 2 and P_NEW['cycle_swap_hold_sec'] == 30.0)

# ========================================================================
print()
print('md5 NEW', hashlib.md5(open(NEW_P, 'rb').read()).hexdigest()[:8], 'OLD', hashlib.md5(open(OLD_P, 'rb').read()).hexdigest()[:8],
      'yaml NEW', hashlib.md5(open(NEW_Y, 'rb').read()).hexdigest()[:8], 'OLD', hashlib.md5(open(OLD_Y, 'rb').read()).hexdigest()[:8])
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
