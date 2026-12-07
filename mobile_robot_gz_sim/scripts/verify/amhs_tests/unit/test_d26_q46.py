#!/usr/bin/env python3
# [10-07 Q46] 사용자 "항상 관제 명령 절대 우선 원칙을 지켜야돼" — 관제 resume (/nav_pause_flag true→false) 에 fleet 의 양보 정지 유지
#   (Q42 비켜 준 뒤 유지·A 맞바꿈 후진 뒤 유지/시계 정지) 를 푼다. 안전 대기 (agent·static pause) 는 그대로 판단을 이어 간다.
#   NEW = staged_1006/AB7 (+ AB7 on yaml), OLD = staged_1006/AB6. 도우미는 test_d26_q42.py 의 앞부분 (H1 전까지) 을 경로만 바꿔 쓴다.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_q46.py   (ROS 환경 source 필요)
import ast, os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(HERE, 'test_d26_q42.py'), encoding='utf-8').read()
cut = src.index('# ======================================================================== (H1)')
pre = (src[:cut].replace("NEW_P = STAGED + 'AB5/", "NEW_P = STAGED + 'AB7/").replace("NEW_Y = STAGED + 'AB5/", "NEW_Y = STAGED + 'AB7/")
       .replace("OLD_P = STAGED + 'AB4/", "OLD_P = STAGED + 'AB6/").replace("OLD_Y = STAGED + 'AB4/", "OLD_Y = STAGED + 'AB7/"))
assert pre.count("'AB7/") == 3 and pre.count("'AB6/") == 1
g = {'__name__': 'q42_helpers', '__file__': os.path.join(HERE, 'test_d26_q42.py')}
exec(compile(pre, 'test_d26_q42.py(helpers)', 'exec'), g)
globals().update({k: v for k, v in g.items() if not k.startswith('__')})
P_OLD = node_params(OLD_P, NEW_Y)          # AB6 노드 + 같은 on yaml


def op(f, on):
    f._cls._on_nav_pause(f, NS(data=on))


def swap_hold(f, pid=1):
    """A 맞바꿈 후진 1회 끝난 뒤 정지 유지 중인 vacater (나)."""
    f.cycle_swap_gate_enable = True
    f._swap_pair = (1, 2); f._swap_steps = 1; f._swap_anchor = (0.3, 0.0, 0.0)
    f._swap_vacater = {(1, 2): int(f.my_id)}
    f._swap_hold_since = f.now(); f._swap_hold_partner = (3.3, 0.0); f._swap_hold_goals = None
    f.is_processing_goal_occupied_pause = True               # A vacater 는 goal 점유 대기 중


print('\n=== (Q46-1) Q42 정지 유지 중 관제 pause → resume: 상대가 안 움직여도 유지 해제·resume')
res = {}
for nm, mod, P in (('NEW', NEW, P_NEW), ('OLD', OLD, P_OLD)):
    f = mk(mod, P)
    push_bt_done(f)
    f.current_robot_status = 'DRIVING'
    hold_tick(f, 3.0)
    op(f, True); f.current_robot_status = 'PAUSED'; hold_tick(f, 60.0)
    kept = f._yh_since is not None
    n0 = len(f.topic)
    op(f, False); f.current_robot_status = 'DRIVING'
    after = flags(f)[n0:]
    hold_tick(f, 3.0)
    res[nm] = (kept, f._yh_since is None, after, flags(f)[n0 + len(after):], f.log.any('관제 resume (관제 명령 우선, Q46)'))
n = res['NEW']
check('(Q46-1) 관제 pause 60 s 동안은 유지 (판단 정지)', n[0], str(n))
check('(Q46-1) 관제 resume 즉시 Q42 유지 해제 + resume 1회 (상대 그대로)', n[1] and n[2] == [False] and n[4], str(n))
check('(Q46-1) 해제 뒤 3 s 동안 pause 재발행 없음 (관제 resume 을 덮지 않는다)', n[3] == [], str(n[3]))
o = res['OLD']
check('(Q46-1) AB6 (수정 전) 은 관제 resume 뒤에도 유지·resume 보류 — 고친 것', o[0] and not o[1] and False not in o[2] + o[3], str(o))

print('\n=== (Q46-2) 안전 대기 (agent pause) 가 함께 걸려 있으면 유지만 풀고 resume 은 안전 대기가 판단')
f = mk(NEW, P_NEW)
push_bt_done(f)
f.current_robot_status = 'DRIVING'
op(f, True)
f.is_processing_agent_pause = True; f._v2_mode = 'pause'; f._locked_target_id = 1
n0 = len(f.topic)
op(f, False)
check('(Q46-2) Q42 유지 해제, resume 없음 (agent pause 대기 중 — 상대가 비키면 그 대기가 resume)',
      f._yh_since is None and flags(f)[n0:] == [] and f.log.any('대기 True'), str(flags(f)[n0:]))

print('\n=== (Q46-3) A 맞바꿈 후진 뒤 정지 유지 중 관제 resume → 유지 해제, 상황 (쌍·누적 횟수·기준점) 은 그대로')
f = mk(NEW, P_NEW, status='PAUSED')
swap_hold(f)
op(f, True); f.adv(20.0)
n0 = len(f.topic)
op(f, False)
check('(Q46-3) A 정지 유지 해제 (_swap_hold_since None), 쌍 (1, 2)·후진 1회·기준점·vacater 유지, 토픽 발행 없음',
      f._swap_hold_since is None and f._swap_freeze_since is None and f._swap_pair == (1, 2) and f._swap_steps == 1
      and f._swap_anchor == (0.3, 0.0, 0.0) and f._swap_vacater.get((1, 2)) == 2 and flags(f)[n0:] == []
      and '[V2 swap] HOLD end (관제 resume (관제 명령 우선, Q46))' in f.states, str(f.states[-2:]))
f = mk(OLD, P_OLD, status='PAUSED')
swap_hold(f)
op(f, True); f.adv(20.0); op(f, False)
check('(Q46-3) AB6 는 A 정지 유지가 남았다 — 고친 것', f._swap_hold_since is not None)
f = mk(NEW, P_NEW, status='PAUSED')
swap_hold(f); f._swap_hold_since = None; f._swap_freeze_since = f.now()
op(f, True); f.adv(5.0); op(f, False)
check('(Q46-3) A 시계 정지 (freeze) 도 관제 resume 에 해제', f._swap_freeze_since is None)

print('\n=== (Q46-4) 관제 pause 가 아닐 때·operator_priority 끔·같은 값 반복 → 아무것도 하지 않음')
f = mk(NEW, P_NEW)
push_bt_done(f); f.current_robot_status = 'DRIVING'
n0 = len(f.topic)
op(f, False)
check('(Q46-4) false → false (전이 없음): 유지 그대로, 발행 없음', f._yh_since is not None and flags(f)[n0:] == [])
f = mk(NEW, P_NEW)
push_bt_done(f); f.current_robot_status = 'DRIVING'
f.operator_priority = False
op(f, True); op(f, False)
check('(Q46-4) operator_priority false → 유지 그대로 (예전 동작)', f._yh_since is not None)
f = mk(NEW, P_NEW)
push_bt_done(f); f.current_robot_status = 'DRIVING'
op(f, True); op(f, True)
check('(Q46-4) 관제 pause 중 (true → true) → 유지 그대로', f._yh_since is not None)

print('\n=== (Q46-5) 관제 resume 뒤 새로 비켜 주면 Q42 는 다시 건다 (규칙 자체는 유지)')
f = mk(NEW, P_NEW)
push_bt_done(f); f.current_robot_status = 'DRIVING'
op(f, True); op(f, False)
f._push_done = {}
push_bt_done(f)
check('(Q46-5) 다음 후퇴 끝에 다시 유지 시작', f._yh_since is not None and f._yh_mid == 1)

print('\n=== (Q46-6) 꺼짐 (yield_hold·A 끔) 이면 AB6 와 같다')
P_OFF7 = dict(P_NEW, yield_hold_enable=False, cycle_swap_gate_enable=False)
P_OFF6 = dict(P_OLD, yield_hold_enable=False, cycle_swap_gate_enable=False)


def scen_off(mod, P):
    f = mk(mod, P, status='PAUSED')
    swap_hold(f); f.cycle_swap_gate_enable = False
    op(f, True); f.adv(10.0); op(f, False); f.adv(1.0); op(f, True); op(f, False)
    return (flags(f), f.states, f.log.msgs, f._swap_hold_since is not None)


a, b = scen_off(NEW, P_OFF7), scen_off(OLD, P_OFF6)
check('(Q46-6) 꺼짐: 토픽·상태·로그·A 기억 모두 AB6 와 같다', a == b, f'{a[3]} {b[3]}')


def funcs(path):
    t = ast.parse(open(path, encoding='utf-8').read())
    return {n.name: ast.dump(n) for n in ast.walk(t) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}


fa, fb = funcs(NEW_P), funcs(OLD_P)
changed = sorted(k for k in fa if fa[k] != fb.get(k))
check('(Q46-7) AB6 대비 바뀐 함수: _on_nav_pause (호출 1줄) + 새 _op_resume_release_holds',
      changed == ['_on_nav_pause', '_op_resume_release_holds'] and set(fb) <= set(fa), str(changed))
check('(Q46-7) 로그 심각도: 새 함수는 warn/error 를 섞지 않는다 (rclpy severity trap)',
      'get_logger()' not in ast.unparse([n for n in ast.walk(ast.parse(open(NEW_P, encoding='utf-8').read()))
                                         if isinstance(n, ast.FunctionDef) and n.name == '_op_resume_release_holds'][0]))
fails = [n for n, ok in RES if not ok]
print(f'\nPASS {len(RES) - len(fails)}  FAIL {len(fails)}')
sys.exit(1 if fails else 0)
