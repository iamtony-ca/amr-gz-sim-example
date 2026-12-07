#!/usr/bin/env python3
# [10-07 Q35] "이웃 경로 4 m 로 통일" 뒤 D26-A 상대 goal 판정 — 10점 가득이어도 표본 길이 < cycle_swap_path_goal_len_m 이면 끝점 = goal.
#   NEW = staged_1006/AB6 (AB5 + 길이 판정), BASE = staged_1006/AB5. sim·ROS spin 없음.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_d26_q35len.py   (ROS 환경 source 필요)
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import ast, importlib.util, math, sys
from types import SimpleNamespace as NS
import yaml

sys.dont_write_bytecode = True
STAGED = _SP.VERIFY + '/staged_1006/'
RELAY = _SP.VERIFY + '/fleet_relay_server.py'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(STAGED + 'AB6/fleet_decision_node.py', 'fd_ab6')
BASE = load(STAGED + 'AB5/fleet_decision_node.py', 'fd_ab5')
RES = []


def check(c, what):
    RES.append(bool(c)); print(('PASS ' if c else 'FAIL ') + what)


def cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_swap_path_end')][0]


def fake(mod, glen):
    f = cls(mod).__new__(cls(mod))
    f.cycle_swap_path_goal_len_m = glen
    f._swap_goal_mem = {}
    f.my_id = 1
    return f


def agent(mid, x, y, pts):
    return NS(machine_id=mid, current_pose=NS(pose=NS(position=NS(x=x, y=y, z=0.0))),
              truncated_path=NS(poses=[NS(pose=NS(position=NS(x=px, y=py, z=0.0))) for px, py in pts]))


def relay_sample(path):
    """relay field 모드 TRAJ_GAP 0 (Q35 기본) 과 같은 솎기 — 10점 넘으면 pts[int(i·len/10)]."""
    if len(path) > 10:
        step = len(path) / 10
        return [path[int(i * step)] for i in range(10)]
    return list(path)


def straight(L, sp=0.077, x0=0.0):
    n = int(round(L / sp)) + 1
    return [(x0 + sp * i, 0.0) for i in range(n)]


# 1) 길이 판정 (glen 3.0, sim yaml 값)
f = fake(NEW, 3.0)
p4 = relay_sample(straight(4.0))
a = agent(2, 0.0, 0.0, p4)
pe = f._swap_path_end(a)
check(len(p4) == 10 and pe is not None and pe[2] is False, f'4 m 가득 (52점 → 10점, 끝 {p4[-1][0]:.2f} m) → 시야 끝 (goal 아님)')
p25 = relay_sample(straight(2.5))
pe = f._swap_path_end(agent(2, 0.0, 0.0, p25))
check(len(p25) == 10 and pe[2] is True and abs(pe[0] - p25[-1][0]) < 1e-9, f'2.5 m 경로 (10점, 끝 {p25[-1][0]:.2f} m) → 진짜 끝 = goal')
p33 = relay_sample(straight(3.4))
pe = f._swap_path_end(agent(2, 0.0, 0.0, p33))
check(pe[2] is False, f'3.4 m 경로 (표본 끝 {p33[-1][0]:.2f} m ≥ 3.0) → 시야 끝 (보수적)')
p6 = straight(0.5)
pe = f._swap_path_end(agent(2, 0.0, 0.0, p6))
check(len(p6) < 10 and pe[2] is True, '10점 미만 (0.5 m) → 예전처럼 진짜 끝')
pe = f._swap_path_end(agent(2, 0.0, 0.0, [(0.1, 0.0)] * 10))
check(pe is None, '몸체 0.3 m 안에 뭉친 경로 → 정보 없음 (예전과 같음)')
# 본체에서 첫 표본까지 거리도 길이에 넣는다 (경로가 본체에서 떨어져 시작해도)
pe = f._swap_path_end(agent(2, -1.0, 0.0, p25))
check(pe[2] is False, '본체가 경로 시작에서 1 m 뒤 → 1 m + 2.25 m ≥ 3.0 → 시야 끝')
# 꺾인 경로: 길이는 꺾임을 따라 잰다
bent = [(0.3 * i, 0.0) for i in range(6)] + [(1.5, 0.3 * j) for j in range(1, 5)]   # 1.5 m + 1.2 m = 2.7 m, 직선거리 1.9 m
pe = f._swap_path_end(agent(2, 0.0, 0.0, bent))
check(len(bent) == 10 and pe[2] is True, '꺾인 10점 경로 2.7 m < 3.0 → goal')
bent2 = [(0.4 * i, 0.0) for i in range(6)] + [(2.0, 0.4 * j) for j in range(1, 5)]  # 2.0 + 1.6 = 3.6 m, 직선 2.6 m
pe = f._swap_path_end(agent(2, 0.0, 0.0, bent2))
check(pe[2] is False, '꺾인 10점 경로 3.6 m (직선거리 2.6 m) → 길이로 재서 시야 끝')

# 2) 끔 (0) = AB5 와 같다
for nm, pts in (('4 m', p4), ('2.5 m', p25), ('0.5 m', p6), ('꺾임', bent)):
    a = agent(2, 0.0, 0.0, pts)
    check(fake(NEW, 0.0)._swap_path_end(a) == fake(BASE, 0.0)._swap_path_end(a), f'끔 (0) 이면 AB5 와 같다 ({nm})')

# 3) _swap_partner_goal 연결: 'path' / 'horizon', 기억 (mem) 도 같은 판정
f = fake(NEW, 3.0)
g, src = f._swap_partner_goal(agent(2, 0.0, 0.0, p25))
check(src == 'path' and g == p25[-1], "2.5 m 경로 → 상대 goal 출처 'path'")
g, src = f._swap_partner_goal(agent(2, 0.0, 0.0, p4))
check(src == 'horizon' and g is None, "4 m 가득 → 'horizon' (goal 모름)")
fo = fake(BASE, 0.0); fo._swap_goal_mem = {}
g, src = fo._swap_partner_goal(agent(2, 0.0, 0.0, p25))
check(src == 'horizon', "AB5 (끔) 에서는 2.5 m 10점 경로도 'horizon' — 이번 수정이 고치는 것")
f._swap_note_goal(agent(2, 0.0, 0.0, p25))
g, src = f._swap_partner_goal(agent(2, 0.5, 0.0, []))
check(src == 'mem' and g == p25[-1], "주행 중 본 2.5 m 경로 끝을 기억 → 경로가 빈 뒤 'mem' 으로 쓴다")
f2 = fake(NEW, 3.0)
f2._swap_note_goal(agent(2, 0.0, 0.0, p4))
g, src = f2._swap_partner_goal(agent(2, 0.5, 0.0, []))
check(src == 'mem-horizon' and g is None, "4 m 가득 기억 → 'mem-horizon' (예전과 같음)")
check('3.0 m 이상' in f._swap_src_text(agent(2, 0, 0, p4), 'horizon'), 'horizon 로그 문구에 길이 기준 표시')
check('3.0' not in fake(NEW, 0.0)._swap_src_text(agent(2, 0, 0, p4), 'horizon'), '끔이면 로그 문구 예전 그대로')

# 4) relay 기본 솎기와 맞는지 (live relay 소스 확인) — 표본 끝은 경로의 약 90 %
src = open(RELAY, encoding='utf-8').read()
check("'--traj-gap', type=int, default=0" in src and 'pts = [pts[int(i * step)] for i in range(MAX_TRAJ)]' in src,
      'live relay: --traj-gap 기본 0, pts[int(i·step)] 솎기 (이 시험의 relay_sample 과 같음)')
for L in (3.8, 4.0, 4.4):
    s = relay_sample(straight(L))
    check(fake(NEW, 3.0)._swap_path_end(agent(2, 0.0, 0.0, s))[2] is False, f'{L} m 경로 (BT 4.0 m 자르기 근처) → 시야 끝')

# 5) 파라미터: 코드 기본 0 (꺼짐), AB6 on yaml 3.0, amhs yaml 에는 없음
tree = ast.parse(open(STAGED + 'AB6/fleet_decision_node.py', encoding='utf-8').read())
dflt = [ast.literal_eval(n.args[1]) for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
        and n.func.attr == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)
        and n.args[0].value == 'cycle_swap_path_goal_len_m']
check(dflt == [0.0], '코드 기본 cycle_swap_path_goal_len_m = 0.0 (꺼짐, amhs 동작 불변)')
y = yaml.safe_load(open(STAGED + 'AB6/fleet_decision_ab_on.yaml'))
y = y[list(y)[0]]['ros__parameters']
check(y.get('cycle_swap_path_goal_len_m') == 3.0, 'AB6 on yaml: 3.0')
amhs_y = yaml.safe_load(open(_SP.AMHS + '/software/multi_agent_behavior/config/fleet_decision.yaml'))
amhs_y = amhs_y[list(amhs_y)[0]]['ros__parameters']
# [10-08] amhs yaml 에 새 키를 꺼진 값으로 넣었다 (82b76d0a) — 키가 있고 0.0 (꺼짐) 인지 본다
check(amhs_y.get('cycle_swap_path_goal_len_m') == 0.0, 'amhs fleet_decision.yaml: 0.0 (꺼짐)')

# 6) AB5 대비 바뀐 함수는 __init__·_swap_path_end·_swap_src_text 뿐
def funcs(path):
    t = ast.parse(open(path, encoding='utf-8').read())
    return {n.name: ast.dump(n) for n in ast.walk(t) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
fa, fb = funcs(STAGED + 'AB6/fleet_decision_node.py'), funcs(STAGED + 'AB5/fleet_decision_node.py')
changed = sorted(k for k in fa if fa[k] != fb.get(k))
check(set(fa) == set(fb) and changed == ['__init__', '_swap_path_end', '_swap_src_text'], f'AB5 대비 바뀐 함수: {changed}')

print(f'PASS {sum(RES)}  FAIL {len(RES) - sum(RES)}')
sys.exit(0 if all(RES) else 1)
