#!/usr/bin/env python3
# [10-06 D21 (가)] fleet_decision_node P1·P5·P6·P8·P9 단위 시험 — 새 코드(amhs) 와 bk261006(이전, md5 8b6002b2) 를 같은 입력으로 비교
#   python3 test_d21a.py   (ROS 환경 source 필요: rclpy·robot_interfaces import)
#   ROS spin·sim 없음. 노드 메서드를 가짜 self(Fake) 에 붙여 그대로 부른다 (없는 속성은 클래스에서 찾아 bind — 실제 코드 경로).
#   P5 만 조건식이 거대한 _v2 agent pause 함수 안에 있어서, 소스에서 그 if 조건 문자열을 그대로 뽑아 eval 한다.
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import hashlib, importlib.util, math, sys, types
from rclpy.time import Time
from rclpy.duration import Duration

A = _SP.AMHS + '/software/multi_agent_behavior/multi_agent_behavior/'
NEW_P, OLD_P = A + 'fleet_decision_node.py', A + 'fleet_decision_node_bk261006.py'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(NEW_P, 'fd_new')
OLD = load(OLD_P, 'fd_old')


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


class Log:
    def __init__(self):
        self.msgs = []

    def _rec(self, lvl):
        return lambda m, *a, **k: self.msgs.append((lvl, m))

    def __getattr__(self, n):
        if n in ('info', 'warn', 'warning', 'error', 'debug', 'fatal'):
            return self._rec(n)
        raise AttributeError(n)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(getattr(m, 'data', m))


class Fake:
    """가짜 self. 인스턴스에 없는 이름은 노드 클래스에서 찾아 bind 한다 (실제 메서드가 실제 메서드를 부른다)."""

    def __init__(self, cls, **kw):
        object.__setattr__(self, '_cls', cls)
        self.t_ns = 100 * 10**9
        self.pose = (0.0, 0.0, 0.0)
        self.log = Log()
        self.__dict__.update(kw)

    def __getattr__(self, n):
        a = getattr(self._cls, n)               # 없으면 AttributeError → 스텁 누락을 바로 드러낸다
        return types.MethodType(a, self) if isinstance(a, types.FunctionType) else a

    # 공통 스텁
    def get_clock(self):
        f = self
        return types.SimpleNamespace(now=lambda: Time(nanoseconds=f.t_ns))

    def get_logger(self):
        return self.log

    def _own_pose(self):
        return self.pose

    def _publish_state(self, *a, **k):
        pass

    def _ang_wrap(self, a):
        return math.atan2(math.sin(a), math.cos(a))


RES = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'} {name}{'  — ' + detail if detail else ''}")


# ======================================================================== P1
class Svc:
    def service_is_ready(self):
        return False


def p1_fake(mod):
    cls = node_cls(mod)
    f = Fake(cls,
             current_robot_status='IDLE', _ready_since=None, operator_priority=True, _nav_paused=False,
             _backup_state='idle', _yield_active=False, _maneuver=None, _man_ctx=None, _unwedge_active=False,
             _last_end=None, _active_since=None, stuck_ready_reset=10.0,
             stuck_carry_window=180.0, stuck_carry_same_spot=0.3,
             _recov_step=0, _recov_last=None, _recov_xy=None, _bt_errs=__import__('collections').deque(maxlen=64),
             _planner_override_until=None, pub_planner_sel=Pub(), default_planner='GridBased',
             recovery_planner_a='RecoveryGridBased1', recovery_planner_b='RecoveryGridBased2', recovery_planner_hold=20.0,
             _static_replan_retry=0, _agent_replan_retry=0, _static_last_release_t=None, _agent_last_release_t=None,
             _backoff_done_for=None,
             v2_enable=True, bt_error_react=True, bt_error_cooldown=25.0, bt_error_window=12.0, bt_error_burst_n=4,
             bt_error_stuck_sec=12.0, recovery_cmd_enable=False, _clear_local=Svc(), _clear_global=Svc(),
             _unwedge_last=None, static_same_spot_leave=2.0,
             is_processing_agent_pause=False, is_processing_replan_pause=False,
             is_processing_goal_occupied_pause=False, is_processing_last_goal_occupied_pause=False)
    f._stuck_sec = lambda now, dist_m=0.3: 100.0        # 계속 제자리라고 본다 (단계 상승 조건)
    return f


def st(f, s, dt=0.1):
    f.t_ns += int(dt * 1e9)
    f._cls.robot_status_callback(f, types.SimpleNamespace(data=s))


def escalate(f, dt=26.0):
    """BT 오류 4개를 넣고 cooldown 을 넘겨 tick → 한 단계 올린다."""
    f.t_ns += int(dt * 1e9)
    t = f.t_ns * 1e-9
    for _ in range(4):
        f._bt_errs.append((t, 103))
    f._cls._v2_bt_error_tick(f)


def tick(f, dt):
    f.t_ns += int(dt * 1e9)
    f._cls._v2_bt_error_tick(f)


def p1_seq_succeeded(mod):
    f = p1_fake(mod)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    escalate(f); escalate(f); escalate(f)
    s_before = f._recov_step
    hold_before = f._planner_override_until is not None
    st(f, 'SUCCEEDED', 3.0)
    s_end = f._recov_step
    st(f, 'IDLE', 5.0); st(f, 'RECEIVED_GOAL', 5.0)
    return dict(before=s_before, hold_before=hold_before, at_end=s_end, new_cmd=f._recov_step,
                errs=len(f._bt_errs), hold=f._planner_override_until is not None, pub=list(f.pub_planner_sel.sent))


def p1_seq_canceled(mod, move):
    f = p1_fake(mod)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    active0 = f._active_since
    escalate(f); escalate(f)
    st(f, 'CANCELED', 1.0)
    s_end = f._recov_step
    f.pose = (move, 0.0, 0.0)
    st(f, 'RECEIVED_GOAL', 5.0)
    return dict(at_end=s_end, new_cmd=f._recov_step, carried=(f._active_since == active0),
                errs=len(f._bt_errs), hold=f._planner_override_until is not None)


def p1_seq_leave(mod, move):
    f = p1_fake(mod)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    escalate(f); escalate(f)                         # 2단계, 예비 플래너 hold 20 s
    s0, hold0 = f._recov_step, f._planner_override_until is not None
    f.pose = (move, 0.0, 0.0)
    tick(f, 4.0)                                     # hold·cooldown 아직 안 끝남
    return dict(before=s0, hold_before=hold0, after=f._recov_step, hold=f._planner_override_until is not None,
                pub=list(f.pub_planner_sel.sent), errs=len(f._bt_errs))


def p1_seq_ready_long(mod):
    """CANCELED → 같은 자리 READY(이어 세기) → 12 s 뒤 RECEIVED_GOAL(READY 10 s 넘음 = 새 시계)."""
    f = p1_fake(mod)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    escalate(f); escalate(f)
    st(f, 'CANCELED', 1.0)
    st(f, 'READY', 2.0)
    s_ready = f._recov_step
    st(f, 'RECEIVED_GOAL', 12.0)
    return dict(ready=s_ready, rg=f._recov_step)


def p1_seq_failed_end(mod):
    f = p1_fake(mod)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    escalate(f)
    st(f, 'FAILED', 1.0)
    return f._recov_step


print('=== P1: V2 recovery 단계 명령 단위 초기화')
n, o = p1_seq_succeeded(NEW), p1_seq_succeeded(OLD)
print(f'  NEW {n}\n  OLD {o}')
check('P1-a 3단계 도달 (양쪽)', n['before'] == 3 and o['before'] == 3 and n['hold_before'] and o['hold_before'])
check('P1-a SUCCEEDED → NEW 0단계·오류 이력 0·hold 해제·기본 플래너 발행',
      n['at_end'] == 0 and n['errs'] == 0 and not n['hold'] and n['pub'][-1] == 'GridBased')
check('P1-a 새 명령 → NEW 0 / OLD 3 이어짐', n['new_cmd'] == 0 and o['new_cmd'] == 3, f"OLD {o['new_cmd']}")
n, o = p1_seq_canceled(NEW, 0.1), p1_seq_canceled(OLD, 0.1)
print(f'  NEW {n}\n  OLD {o}')
check('P1-b CANCELED 그 자체는 초기화 안 함 (D11 대비)', n['at_end'] == 2)
check('P1-b 같은 자리(0.1 m) 재명령 = D11 이어 세기 → 시계·단계 모두 유지 (NEW 2, OLD 2)',
      n['carried'] and n['new_cmd'] == 2 and o['new_cmd'] == 2 and n['hold'])
n, o = p1_seq_canceled(NEW, 0.5), p1_seq_canceled(OLD, 0.5)
print(f'  NEW {n}\n  OLD {o}')
check('P1-c 0.5 m 옮긴 뒤 재명령 = 새 시계 → NEW 0 / OLD 2',
      (not n['carried']) and n['new_cmd'] == 0 and not n['hold'] and o['new_cmd'] == 2)
n, o = p1_seq_leave(NEW, 2.5), p1_seq_leave(OLD, 2.5)
print(f'  NEW {n}\n  OLD {o}')
check('P1-d 단계 자리에서 2.5 m 벗어나 tick → NEW 0·hold 해제·GridBased 발행 / OLD 2 유지',
      n['before'] == 2 and n['after'] == 0 and not n['hold'] and n['pub'][-1] == 'GridBased'
      and o['after'] == 2 and o['hold'])
n = p1_seq_leave(NEW, 1.5)
check('P1-e 1.5 m (< 2.0) 이동은 같은 상황 → NEW 2 유지', n['after'] == 2 and n['hold'], str(n))
n, o = p1_seq_ready_long(NEW), p1_seq_ready_long(OLD)
check('P1-f CANCELED → 같은 자리 READY 이어 세기(2 유지) → READY 12 s 뒤 RECEIVED_GOAL 새 시계 → NEW 0',
      n['ready'] == 2 and n['rg'] == 0, f'NEW {n} OLD {o}')
check('P1-g FAILED 종료는 초기화 안 함 (D11 대비, NEW 1)', p1_seq_failed_end(NEW) == 1)

# ======================================================================== P5
print('=== P5: phase-1 "BackUp 응답 없음" guard (소스의 if 조건을 그대로 eval)')


def guard_expr(path):
    lines = open(path, encoding='utf-8').read().split('\n')
    i = [k for k, l in enumerate(lines) if 'BackUp 응답 없음 → 취소하고 대기 계속' in l][0]
    j = i - 1
    while not lines[j].strip().startswith('if '):
        j -= 1
    src = ' '.join(l.strip().rstrip('\\') for l in lines[j:i]).strip()
    assert src.startswith('if ') and src.endswith(':'), src
    return src[3:-1], j + 1


def guard(path, yield_active, started_ago, state='running'):
    expr, ln = guard_expr(path)
    now = Time(nanoseconds=1000 * 10**9)
    s = types.SimpleNamespace(_yield_active=yield_active, _backup_state=state, backup_time_allowance=15.0,
                              _backup_started_at=None if started_ago is None else now - Duration(seconds=started_ago))
    return eval(expr, {}, {'self': s, 'now': now})


print('  NEW 조건 (line %d): %s' % (guard_expr(NEW_P)[1], guard_expr(NEW_P)[0]))
print('  OLD 조건 (line %d): %s' % (guard_expr(OLD_P)[1], guard_expr(OLD_P)[0]))
for ya, ago, stt, exp_new, exp_old in [
        (True, 300.0, 'running', False, True),     # 곡선 후퇴 중 + 지난 직선 기동 시각 300 s 전 → 예전엔 즉시 '응답 없음'
        (True, 300.0, 'sending', False, True),
        (False, 300.0, 'running', True, True),     # 진짜 직선 BackUp 이 25 s 넘게 응답 없음 → 둘 다 취소
        (False, 5.0, 'running', False, False),     # 직선 BackUp 5 s 째 → 둘 다 기다림
        (False, 300.0, 'waiting', False, False),   # waiting 은 대상 아님
        (True, None, 'running', False, False)]:
    rn, ro = guard(NEW_P, ya, ago, stt), guard(OLD_P, ya, ago, stt)
    check(f'P5 yield_active={ya} started_ago={ago} state={stt} → NEW {rn} (기대 {exp_new}) / OLD {ro} (기대 {exp_old})',
          rn == exp_new and ro == exp_old)

# ======================================================================== P6
print('=== P6: _plan_retreat 0.3 m 이력 후보 문턱')
H_STRAIGHT = [(t, -1.0 + 0.1 * t, 0.0) for t in range(11)]
# 반지름 1 m 원호로 와서 (0,0) heading 0 에 도착 (경로 0.3 m 의 현 = 2 sin 0.15 = 0.2989 m)
H_ARC = [(k, math.sin(s), 1.0 - math.cos(s)) for k, s in enumerate([-1.0 + 0.05 * i for i in range(21)])]
# 직선 + 횡방향 ±2 cm 지그재그 (실측 이력 잡음)
H_JIT = [(t, -1.0 + 0.1 * t, (0.02 if t % 2 else -0.02) if t < 10 else 0.0) for t in range(11)]


def p6_fake(mod, hist):
    cls = node_cls(mod)
    return Fake(cls, retreat_away_ratio=0.5, _plan_retreat_why='', _own_hist=hist)


for hname, hist in (('직선', H_STRAIGHT), ('원호 R1', H_ARC), ('지그재그 ±2cm', H_JIT)):
    for away in (None, (0.7, 0.0)):
        fn, fo = p6_fake(NEW, hist), p6_fake(OLD, hist)
        rn = fn._cls._plan_retreat(fn, 0.3, away)
        ro = fo._cls._plan_retreat(fo, 0.3, away)
        tgt = fn._cls._retreat_target(fn, 0.3)
        chord = math.hypot(*tgt)
        cn, co = rn and rn['cand'], ro and ro['cand']
        check(f'P6 {hname} away={away}: 이력 직선거리 {chord:.6f} → NEW {cn} / OLD {co}', cn == 'hist',
              f"NEW target {tuple(round(v, 3) for v in rn['target'])}" if rn else '')
        if hname != '직선':
            check(f'P6 {hname} away={away}: OLD 는 hist 못 고름 (결함 재현)', co != 'hist')
        else:
            print(f'  (참고) 직선 이력 OLD 결과 {co} — 부동소수 {chord!r} >= 0.3 여부에 달림')

# [10-06 검토 wf_fe855872 반영] 새로 받는 짧은 이력 후보는 바로 뒤(±25°)만 — 옆·앞 이력은 전진·회전이 되므로 받지 않는다
_c40, _s40 = math.cos(math.radians(40)), math.sin(math.radians(40))
# 뒤-옆 40° 방향에서 지그재그로 들어옴 (현 < 0.3, 방향 |rel+π| = 40°)
H_SIDE = [(10 - k, -0.1 * k * _c40 + (0.02 if k % 2 else -0.02) * _s40 * (k < 10 and k > 0),
           -0.1 * k * _s40 - (0.02 if k % 2 else -0.02) * _c40 * (k < 10 and k > 0)) for k in range(10, -1, -1)]
# 방금 후진해서 옴: 이력이 로봇 앞(+x) 에 있음 (지그재그로 현 < 0.3)
H_AHEAD = [(t, 1.0 - 0.1 * t, (0.02 if t % 2 else -0.02) if t < 10 else 0.0) for t in range(11)]
for hname, hist in (('뒤-옆 40°', H_SIDE), ('앞쪽(직전 후진)', H_AHEAD)):
    for away in (None, (0.7, 0.0)):
        fn, fo = p6_fake(NEW, hist), p6_fake(OLD, hist)
        rn = fn._cls._plan_retreat(fn, 0.3, away)
        ro = fo._cls._plan_retreat(fo, 0.3, away)
        tgt = fn._cls._retreat_target(fn, 0.3)
        chord = math.hypot(*tgt)
        cn, co = rn and rn['cand'], ro and ro['cand']
        check(f'P6 {hname} away={away}: 현 {chord:.4f} → NEW {cn} (hist 아님) / OLD {co}', cn != 'hist' and co != 'hist',
              f"NEW steps {rn['steps']}" if rn else '')
        if rn is not None:
            check(f'P6 {hname} away={away}: NEW 기동은 후진 또는 (상대가 뒤면) 전진 — 회전 없음',
                  rn['steps'][0][0] in ('backup', 'drive') and len(rn['steps']) == 1, str(rn['steps']))

# ======================================================================== P8
print('=== P8: _yield_candidates 멀어짐 문턱·잘린 점 기준·탈락 사유')


def p8_fake(mod, away_goals, hist=H_STRAIGHT):
    cls = node_cls(mod)
    f = Fake(cls, retreat_away_ratio=0.5, _plan_retreat_why='', _own_hist=hist, _passed_goals=away_goals,
             yield_passed_goal_max=3, yield_goal_min_m=0.8, yield_goal_max_m=2.5, yield_bt_enable=True,
             yield_rear_cone_deg=75.0, push_retreat_m=0.5, retreat_need_enable=False, _yield_cands_why='')
    f._yield_target_ok = lambda me, x, y: True
    f._goal_occupied_by_agent = lambda x, y: False
    return f


def cands(mod, away, goals):
    f = p8_fake(mod, goals)
    out = f._cls._yield_candidates(f, away)
    return [(round(c[0], 3), round(c[1], 3), c[3]) for c in out], getattr(f, '_yield_cands_why', None)


def srcs(lst):
    return [c[2] for c in lst]


# (a) 상대 앞 45° (0.7,0.7), 지나온 goal 5 m 뒤 → 2.5 m 로 잘림
n, wn = cands(NEW, (0.7, 0.7), [(-5.0, 0.0, 0.0)])
o, _ = cands(OLD, (0.7, 0.7), [(-5.0, 0.0, 0.0)])
print(f'  (a) NEW {n}\n      OLD {o}')
check('P8-a 잘린 지나온 goal (-2.5,0) 양쪽 포함', (-2.5, 0.0) in [c[:2] for c in n] and (-2.5, 0.0) in [c[:2] for c in o])
check('P8-a 바로 뒤 0.35 m (gain 0.272) / 0.25 m (gain 0.19): NEW 포함, OLD 탈락(0.3 문턱)',
      sum('바로 뒤' in s for s in srcs(n)) == 3 and sum('바로 뒤' in s for s in srcs(o)) == 1,
      f"NEW 바로뒤 {[s for s in srcs(n) if '바로 뒤' in s]} OLD {[s for s in srcs(o) if '바로 뒤' in s]}")
# (b) 상대 정면 0.7 m
n, _ = cands(NEW, (0.7, 0.0), [])
o, _ = cands(OLD, (0.7, 0.0), [])
nb, ob = [c for c in n if '바로 뒤' in c[2]], [c for c in o if '바로 뒤' in c[2]]
print(f'  (b) NEW {nb}\n      OLD {ob}')
check('P8-b 정면 상대: 바로 뒤 0.5/0.35/0.25 NEW 3개 / OLD 2개 (0.25 탈락)', len(nb) == 3 and len(ob) == 2)
# (c) 잘린 점 기준: 상대가 후퇴 차선 옆 (-2.5, 1.0), 지나온 goal 8 m 뒤 → 원래 goal 은 멀어지나 잘린 점은 상대 1 m 옆
n, wn = cands(NEW, (-2.5, 1.0), [(-8.0, 0.0, 0.0)])
o, _ = cands(OLD, (-2.5, 1.0), [(-8.0, 0.0, 0.0)])
print(f'  (c) NEW {n} why={wn}\n      OLD {o}')
check('P8-c 잘린 점이 상대 쪽이면 NEW 제외(goal 멀어짐 부족) / OLD 포함',
      not any('지나온 goal' in s for s in srcs(n)) and any('지나온 goal' in s for s in srcs(o)) and 'goal 멀어짐 부족' in wn)
# (d) 후보 없음 → 오류 문구
for mod, tag in ((NEW, 'NEW'), (OLD, 'OLD')):
    f = p8_fake(mod, [])
    ok = f._cls._yield_start(f, Time(nanoseconds=10**9), (-0.7, 0.0))
    err = [m for l, m in f.log.msgs if l == 'error']
    print(f'  (d) {tag} 반환 {ok} 오류 {err}')
    if tag == 'NEW':
        check('P8-d NEW 오류 문구에 탈락 사유 (이력 후보 뒤쪽 아님 1, 바로 뒤 멀어짐 부족 3)',
              ok is False and err and '이력 후보 뒤쪽 아님 1' in err[0] and '바로 뒤 멀어짐 부족 3' in err[0])
    else:
        check('P8-d OLD 는 옛 문구 (지나온 goal·이력 모두 없음)', ok is False and err and '모두 없음' in err[0])
# (e) away 없음: NEW == OLD
n, _ = cands(NEW, None, [(-5.0, 0.0, 0.0), (-1.5, 0.3, 0.0)])
o, _ = cands(OLD, None, [(-5.0, 0.0, 0.0), (-1.5, 0.3, 0.0)])
# [10-06] 후보 이름의 거리 표기가 .1f → .2f 로 바뀌어 좌표만 비교한다
check('P8-e away_from 없음: NEW·OLD 후보 좌표 동일', [tuple(c[:2]) for c in n] == [tuple(c[:2]) for c in o], str(n))

# ======================================================================== P9
print('=== P9: _backoff_done_for 1회성 후진 표시 해제')


def p9_fake(mod, last_t_ago, last_target, elapsed=3.0):
    cls = node_cls(mod)
    f = Fake(cls, agent_rejoin_window_sec=5.0, _agent_last_elapsed=elapsed, _agent_replan_retry=1,
             _agent_last_target_id=last_target, _backoff_done_for=7)
    now = Time(nanoseconds=f.t_ns)
    f._agent_last_release_t = None if last_t_ago is None else now - Duration(seconds=last_t_ago)
    return f, now


# [10-06 2차] P9: 표시는 (1) 다른 상대를 만났을 때 (2) 명령 단위(무진전 시계를 새로 시작하는 새 명령, SUCCEEDED/IDLE) 로만 푼다.
#   _agent_reset_osc([V2 reset]·관제 보고 등)·같은 상대 재잠금(해제 기록 없음 포함)으로는 풀지 않는다 (D7 r1 반복 후진 재발 방지)
for mod, tag in ((NEW, 'NEW'), (OLD, 'OLD')):
    f, _ = p9_fake(mod, 2.0, 7)
    f._cls._agent_reset_osc(f)
    check(f'P9 _agent_reset_osc 는 표시를 안 지움 → {tag} {f._backoff_done_for}', f._backoff_done_for == 7)
for desc, ago, last, target, el, exp_new in [
        ('같은 상대 2 s 뒤 재차단 (경과 이어받기)', 2.0, 7, 7, 3.0, 7),
        ('같은 상대 2 s 뒤 재차단 (replan 직후, 경과 0)', 2.0, 7, 7, 0.0, 7),
        ('다른 상대(8) 2 s 뒤', 2.0, 7, 8, 3.0, None),
        ('같은 상대 8 s 뒤 (창 5 s 넘김)', 8.0, 7, 7, 3.0, 7),
        ('같은 상대, 직전 해제 기록 없음 (goal 종료·[V2 reset] 뒤)', None, None, 7, 0.0, 7),
        ('다른 상대, 직전 해제 기록 없음', None, None, 9, 0.0, None)]:
    fn, now = p9_fake(NEW, ago, last, el)
    fo, now2 = p9_fake(OLD, ago, last, el)
    fn._cls._agent_pause_start(fn, now, target)
    fo._cls._agent_pause_start(fo, now2, target)
    check(f'P9 _agent_pause_start {desc} → NEW {fn._backoff_done_for} (기대 {exp_new}) / OLD {fo._backoff_done_for}',
          fn._backoff_done_for == exp_new and fo._backoff_done_for == 7)
# 상태 경로: 명령 단위로만 푼다 (retry 기록 유무와 무관), D11 같은 자리 재명령·[V2 reset] 류 RECEIVED_GOAL 은 유지
for has_state in (True, False):
    f = p1_fake(NEW)
    st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
    f._backoff_done_for = 7
    if has_state:
        f._agent_replan_retry = 1
    st(f, 'SUCCEEDED', 1.0)
    check(f'P9 SUCCEEDED (retry 기록 {"있음" if has_state else "없음"}) → NEW {f._backoff_done_for} (기대 None)',
          f._backoff_done_for is None)
f = p1_fake(NEW)
st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
f._backoff_done_for = 7
st(f, 'CANCELED', 1.0); st(f, 'RECEIVED_GOAL', 2.0)            # 같은 자리 2 s 뒤 재명령 = D11 이어 세기
check(f'P9 CANCELED → 같은 자리 재명령(D11) → NEW {f._backoff_done_for} (기대 7 유지)', f._backoff_done_for == 7)
f = p1_fake(NEW)
st(f, 'RECEIVED_GOAL'); st(f, 'DRIVING')
f._backoff_done_for = 7
st(f, 'RECEIVED_GOAL', 1.0)                                     # DRIVING → RECEIVED_GOAL (자기 후퇴 끝 등, 새 명령 아님)
check(f'P9 DRIVING → RECEIVED_GOAL (새 명령 아님) → NEW {f._backoff_done_for} (기대 7 유지)', f._backoff_done_for == 7)

# ========================================================================
print()
print('md5 NEW', hashlib.md5(open(NEW_P, 'rb').read()).hexdigest()[:8], 'OLD', hashlib.md5(open(OLD_P, 'rb').read()).hexdigest()[:8])
fail = [n for n, ok in RES if not ok]
print(f'통과 {len(RES) - len(fail)} / 실패 {len(fail)}')
for n in fail:
    print('  FAIL', n)
sys.exit(1 if fail else 0)
