#!/usr/bin/env python3
# [10-08 Q58 A] 사용자 결정 "A 먼저: 4 m 보다 짧은 경로는 늘리지 않습니다." — 이웃 경로를 본체에서 잰 길이가 agent_path_ended_m 보다
#   짧으면 진짜 끝 (상대가 거기서 선다) → _agent_future_points 가 직선 연장하지 않는다 (PIBT 발자국 검사·교차 예측 감속).
#   같은 경로 판정 (_same_path_v2) 은 예전처럼 연장한다 (extend_ended=True).
#   NEW = staged_1006/AB8 (+ AB8 yaml, 3.8), OLD = staged_1006/AB7 (= amhs d7b1c7ef) + amhs yaml. sim·ROS spin 없음.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_q58a_ended_path.py   (ROS 환경 source 필요)
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import ast, collections, inspect, math, random, sys, types
import yaml
from rclpy.time import Time

sys.dont_write_bytecode = True
STAGED = _SP.VERIFY + '/staged_1006/'
AMHS_Y = _SP.AMHS + '/software/multi_agent_behavior/config/fleet_decision.yaml'
NEW_P, NEW_Y = STAGED + 'AB8/fleet_decision_node.py', STAGED + 'AB8/fleet_decision.yaml'
OLD_P = STAGED + 'AB7/fleet_decision_node.py'
NS = types.SimpleNamespace


def load(path, name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_agent_future_points')][0]


def node_params(src_path, yaml_path):
    """test_d26_q42.node_params 와 같은 방식 — declare 기본값 + yaml 값을 self 속성 이름으로."""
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
        val = y[pname] if pname in y else defaults.get(pname)
        if val is None and pname not in defaults:
            continue
        if conv in ('float', 'int', 'bool') and val is not None and not isinstance(val, (list, dict)):
            val = {'float': float, 'int': int, 'bool': bool}[conv](val)
        out[attr] = val
    return out


NEW = load(NEW_P, 'fd_ab8')
OLD = load(OLD_P, 'fd_ab7')
P_NEW = node_params(NEW_P, NEW_Y)
P_OLD = node_params(OLD_P, AMHS_Y)
RES = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'} {name}{'  — ' + detail if detail else ''}")


class Log:
    def __init__(self):
        self.msgs = []

    def __getattr__(self, n):
        if n in ('info', 'warn', 'warning', 'error', 'debug', 'fatal'):
            return lambda m, *a, **k: self.msgs.append((n, m))
        raise AttributeError(n)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m)


class Fake:
    """가짜 self. 인스턴스에 없는 이름은 노드 클래스에서 찾아 bind (staticmethod 는 그대로)."""

    def __init__(self, cls, params, **kw):
        object.__setattr__(self, '_cls', cls)
        self.t_ns = 1000 * 10**9
        self.pose = (0.0, 0.0, 0.0)
        self.log = Log()
        self.states = []
        self.my_id = 2
        self._agent_hist = {}
        self._cached_agents = {}
        self.__dict__.update(params)
        self.__dict__.update(kw)

    def __getattr__(self, n):
        raw = inspect.getattr_static(self._cls, n)
        if isinstance(raw, staticmethod):
            return raw.__func__
        a = getattr(self._cls, n)
        return types.MethodType(a, self) if isinstance(a, types.FunctionType) else a

    def get_clock(self):
        f = self
        return NS(now=lambda: Time(nanoseconds=f.t_ns))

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


def mk(which, th=None, **kw):
    mod, P = (NEW, P_NEW) if which == 'NEW' else (OLD, P_OLD)
    P = dict(P)
    if th is not None:
        P['agent_path_ended_m'] = th
    kw.setdefault('my_id', 2)                      # 나 = 2 (yaml my_machine_id 1 을 덮는다), 이웃 = 1·3·4
    return Fake(node_cls(mod), P, **kw)


def agent(mid, x, y, yaw, path=(), phase=3, cross=0):
    pose = NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))))
    tp = NS(poses=[NS(pose=NS(position=NS(x=px, y=py, z=0.0))) for px, py in path])
    return NS(machine_id=mid, status=NS(phase=phase), current_pose=pose, truncated_path=tp, cross_agent_id=cross,
              current_twist=NS(linear=NS(x=0.0), angular=NS(z=0.0)), reroute=False)


def straight(x0, y0, yaw, L, n):
    """(x0,y0) 에서 yaw 방향 L m, n 점 (첫 점 = 본체, 끝점 = 진짜 끝)."""
    return [(x0 + L * k / (n - 1) * math.cos(yaw), y0 + L * k / (n - 1) * math.sin(yaw)) for k in range(n)]


def length_from_body(a):
    c = a.current_pose.pose.position
    pts = [(q.pose.position.x, q.pose.position.y) for q in a.truncated_path.poses]
    ln, px, py = 0.0, c.x, c.y
    for x, y in pts:
        ln += math.hypot(x - px, y - py); px, py = x, y
    return ln


SP_PIBT = 4.0 / 8.0                      # _target_blocked_by_me 가 쓰는 sp (predict_horizon 8 s)
print('파라미터: NEW agent_path_ended_m', P_NEW.get('agent_path_ended_m'), '/ OLD (AB7 키 없음)', P_OLD.get('agent_path_ended_m', '(없음)'),
      '/ mutual_block_radius', P_NEW['mutual_block_radius'], '/ predict_horizon', P_NEW['predict_horizon'])

# ============================================================== (1) 끝난 경로 2.0 m (8점) 는 연장하지 않는다
print('\n=== (1) 끝난 경로 2.0 m (8점) → 받은 점만')
p20 = straight(0.0, 0.0, 0.0, 2.0, 8)
a = agent(1, 0.0, 0.0, 0.0, p20)
n_out = mk('NEW')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12))
o_out = mk('OLD')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12))
check('(1) NEW 3.8: 2.0 m 8점 → 8점 그대로 (연장 0)', n_out == p20, f'{len(n_out)}점, 끝 {n_out[-1]}')
check('(1) AB7: 같은 경로를 4.0 m 까지 연장 (8 + 8점, 끝 x=4.0)', len(o_out) == 16 and abs(o_out[-1][0] - 4.0) < 1e-9,
      f'{len(o_out)}점, 끝 {o_out[-1]}')
check('(1) NEW 결과는 AB7 결과의 앞부분 (받은 점은 같다)', o_out[:len(n_out)] == n_out)
bent = [(0.3 * i, 0.0) for i in range(5)] + [(1.2, 0.3 * j) for j in range(1, 5)]          # 1.2 + 1.2 = 2.4 m 꺾인 9점
a = agent(1, 0.0, 0.0, 0.0, bent)
check('(1) 꺾인 9점 2.4 m (직선거리 1.7 m) → 연장 안 함 (길이는 꺾임을 따라)',
      mk('NEW')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12)) == bent)
a = agent(1, -1.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 3.0, 10))                              # 본체 → 첫 점 1.0 m + 3.0 m
check('(1) 본체에서 첫 점까지 1.0 m + 받은 점 3.0 m = 4.0 m ≥ 3.8 → 예전처럼 연장 (본체 → 첫 점 거리 포함)',
      mk('NEW')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12))
      == mk('OLD')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12)))
a = agent(1, -0.7, 0.0, 0.0, straight(0.0, 0.0, 0.0, 3.0, 10))                              # 0.7 + 3.0 = 3.7 m
check('(1) 0.7 m + 3.0 m = 3.7 m < 3.8 → 끝난 경로',
      len(mk('NEW')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12))) == 10)
a = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 0.45, 7))                               # recovery 0.45 m 7점
check('(1) recovery 짧은 경로 0.45 m 7점 → 연장 안 함 (지금 동작. 정상이라 굳힌 것이 아니다 — 참 양성을 잃는 경우는 (9d), 사용자 판단 대기)',
      len(mk('NEW')._agent_future_points(a, SP_PIBT, Time(nanoseconds=10**12))) == 7)

# ============================================================== (2) 4 m 경로는 예전처럼 연장
print('\n=== (2) 4 m (시야 끝) 경로는 AB7 과 같다')
T = Time(nanoseconds=10**12)
for nm, path in (('직선 4.0 m 10점 (진짜 끝 표본)', straight(0.0, 0.0, 0.0, 4.0, 10)),
                 ('직선 3.85 m 10점', straight(0.0, 0.0, 0.0, 3.85, 10)),
                 ('꺾인 4.2 m 10점', [(0.6 * i, 0.0) for i in range(6)] + [(3.0, 0.3 * j) for j in range(1, 5)])):
    a = agent(1, 0.0, 0.0, 0.0, path)
    for sp in (SP_PIBT, 0.3, 0.8):
        n_, o_ = mk('NEW')._agent_future_points(a, sp, T), mk('OLD')._agent_future_points(a, sp, T)
        check(f'(2) {nm}, sp {sp:.2f}: AB7 과 같다 ({len(o_)}점)', n_ == o_)
# 지금 relay (TRAJ_GAP 0 비례 솎기) 는 4 m 경로를 약 3.6 m 로 보인다 → 3.8 이면 '끝남' 으로 본다 (relay 수정 전 주의점을 고정)
full4 = [(0.077 * i, 0.0) for i in range(53)]
relay = [full4[int(i * len(full4) / 10)] for i in range(10)]
a = agent(1, 0.0, 0.0, 0.0, relay)
ln_r = length_from_body(a)
check(f'(2) [주의] 지금 relay 비례 표본 4 m → {ln_r:.2f} m < 3.8 → 끝남으로 본다 (relay 수정 뒤 3.8 유효, 수정 전엔 ≤ 3.35)',
      len(mk('NEW')._agent_future_points(a, SP_PIBT, T)) == 10 and len(mk('NEW', th=3.35)._agent_future_points(a, SP_PIBT, T)) > 10)

# ============================================================== (3) 끔 (0) = AB7, 빈 경로 = AB7 (무작위)
print('\n=== (3) 끔 (0) 이면 AB7 과 같다 · 빈 경로는 3.8 에서도 AB7 과 같다 (무작위)')
rng = random.Random(58)


def rand_agent(rng, empty=False):
    x, y, yaw = rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi)
    pts = []
    if not empty:
        n = rng.choice([0, 1, 2, 3, 5, 7, 9, 10, 10, 10])
        cx, cy, h = x + rng.uniform(-0.2, 0.2), y + rng.uniform(-0.2, 0.2), yaw
        for _ in range(n):
            pts.append((cx, cy))
            h += rng.uniform(-0.6, 0.6)
            st = rng.choice([0.0, 0.01, 0.05, 0.08, 0.2, 0.4, 0.6])
            cx, cy = cx + st * math.cos(h), cy + st * math.sin(h)
        if n and rng.random() < 0.1:
            pts = [(x, y)] * n                                       # relay legacy: 본체 자리로 채운 경로
        if n and rng.random() < 0.05:
            pts[rng.randrange(n)] = (float('nan'), 0.0)
    return agent(rng.choice([1, 3, 4]), x, y, yaw, pts)


def rand_hist(rng, a, t):
    p = a.current_pose.pose.position
    if rng.random() < 0.3:
        return {}
    vx, vy = rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6)
    return {int(a.machine_id): collections.deque([(t - 2.0 + 0.2 * k, p.x - vx * (2.0 - 0.2 * k), p.y - vy * (2.0 - 0.2 * k))
                                                  for k in range(11)], maxlen=64)}


N = 3000
same_off = same_empty = same_keep = prefix_ok = 0
n_diff = n_diff_ok = 0
for i in range(N):
    empty = i % 5 == 0
    a = rand_agent(rng, empty=empty)
    t = 1000.0 + i
    T = Time(nanoseconds=int(t * 1e9))
    h = rand_hist(rng, a, t)
    sp = rng.choice([SP_PIBT, rng.uniform(0.0, 1.0)])
    o = mk('OLD', _agent_hist=dict(h))._agent_future_points(a, sp, T)
    n0 = mk('NEW', th=0.0, _agent_hist=dict(h))._agent_future_points(a, sp, T)
    n8 = mk('NEW', _agent_hist=dict(h))._agent_future_points(a, sp, T)
    nk = mk('NEW', _agent_hist=dict(h))._agent_future_points(a, sp, T, extend_ended=True)
    same_off += (n0 == o)
    same_keep += (nk == o)
    if empty:
        same_empty += (n8 == o)
    if n8 != o:
        n_diff += 1
        recv = [(q.pose.position.x, q.pose.position.y) for q in a.truncated_path.poses
                if math.isfinite(q.pose.position.x) and math.isfinite(q.pose.position.y)]
        n_diff_ok += (len(recv) >= 2 and n8 == recv and o[:len(recv)] == recv and length_from_body(
            agent(1, a.current_pose.pose.position.x, a.current_pose.pose.position.y, 0.0, recv)) < 3.8)
check(f'(3) 끔 (0): {N} 개 무작위 입력 모두 AB7 과 같다', same_off == N, f'{same_off}/{N}')
check(f'(3) 빈 경로 ({N // 5} 개): 3.8 에서도 AB7 과 같다 (자세 기반 연장)', same_empty == N // 5, f'{same_empty}/{N // 5}')
check(f'(3) extend_ended=True (같은 경로 판정용): 3.8 에서도 {N} 개 모두 AB7 과 같다', same_keep == N, f'{same_keep}/{N}')
check(f'(3) 3.8 에서 AB7 과 다른 {n_diff} 개는 모두 "받은 점 ≥2·길이 < 3.8·결과 = 받은 점 = AB7 의 앞부분"',
      n_diff > 100 and n_diff_ok == n_diff, f'{n_diff_ok}/{n_diff}')
a = agent(1, 1.0, 2.0, 0.5, [(1.0, 2.0)] * 10)
check('(3) 본체 자리로 채운 10점 (relay legacy 빈 경로) → AB7 과 같다 (자세 방향 연장)',
      mk('NEW')._agent_future_points(a, SP_PIBT, T) == mk('OLD')._agent_future_points(a, SP_PIBT, T)
      and len(mk('NEW')._agent_future_points(a, SP_PIBT, T)) > 10)
a = agent(1, 1.0, 2.0, 0.5, [(1.0, 2.0)])
check('(3) 받은 점 1개 → AB7 과 같다', mk('NEW')._agent_future_points(a, SP_PIBT, T) == mk('OLD')._agent_future_points(a, SP_PIBT, T))

# ============================================================== (4) PIBT 발자국 검사 (_target_blocked_by_me)
print('\n=== (4) PIBT: 상대의 진짜 끝 너머 1.0~1.5 m 에 나 → AB7 True, AB8 False')
r = P_NEW['mutual_block_radius'] + 0.315
for beyond in (1.0, 1.25, 1.5):
    for nm, path in (('2.0 m 8점', straight(0.0, 0.0, 0.0, 2.0, 8)), ('2.5 m 10점', straight(0.0, 0.0, 0.0, 2.5, 10))):
        end = path[-1][0]
        me = (end + beyond, 0.1, math.pi)
        a = agent(1, 0.0, 0.0, 0.0, path)
        o = mk('OLD', pose=me)._target_blocked_by_me(a)
        n = mk('NEW', pose=me)._target_blocked_by_me(a)
        n0 = mk('NEW', th=0.0, pose=me)._target_blocked_by_me(a)
        check(f'(4) {nm}, 나 = 끝 + {beyond} m: AB7 {o} → AB8 {n} (끔이면 {n0})', o is True and n is False and n0 is True)

# d38_r2 두 번째 사건 (13:31:09.8) 재구성: r1 recovery 경로 7점 (first/last·자세는 bridge/poses 로그 값, 중간 5점 보간)
r1p, r2p = (-10.752, 0.311, math.radians(-145.3)), (-7.743, 0.368, math.radians(178.9))
d38 = [(-10.975, -0.025), (-10.97, 0.05), (-10.955, 0.125), (-10.93, 0.2), (-10.89, 0.265), (-10.84, 0.318), (-10.775, 0.325)]
a = agent(1, r1p[0], r1p[1], r1p[2], d38, phase=15)
o = mk('OLD', pose=r2p)._target_blocked_by_me(a)
n = mk('NEW', pose=r2p)._target_blocked_by_me(a)
dmin_real = min(math.hypot(x - r2p[0], y - r2p[1]) for x, y in d38)
check(f'(4) d38_r2 13:31:09.8 재구성 (r1 recovery 7점 길이 {length_from_body(a):.2f} m, 실제 점 최소 {dmin_real:.2f} m): '
      f'AB7 {o} → AB8 {n}', o is True and n is False)
f = mk('NEW', pose=r2p)
ext_n = f._target_blocked_by_me_ext(a, f.now(), 0.0)
ext_o = mk('OLD', pose=r2p)._target_blocked_by_me_ext(a, f.now(), 0.0)
check(f'(4) Phase-1 (b) 재확인 _target_blocked_by_me_ext (dt 0): AB7 {ext_o} → AB8 {ext_n}', ext_o is True and ext_n is False)
a_cross = agent(1, r1p[0], r1p[1], r1p[2], d38, phase=15, cross=2)
check('(4) 관제 cross_agent_id = 나 이면 경로와 무관하게 True (그대로)',
      mk('NEW', pose=r2p)._target_blocked_by_me_ext(a_cross, f.now(), 0.0) is True)

print('\n=== (4b) 끝난 경로의 실제 점이 반경 안을 지나면 그대로 True')
for nm, path, me in (('2.0 m 8점, 끝점 0.5 m 앞에 나', straight(0.0, 0.0, 0.0, 2.0, 8), (2.5, 0.0, math.pi)),
                     ('2.0 m 8점, 중간점 옆 0.6 m 에 나', straight(0.0, 0.0, 0.0, 2.0, 8), (1.0, 0.6, -math.pi / 2)),
                     ('U-turn 호 모양 10점, 끝점 0.6 m 옆에 나 (d38 첫 사건 모양)',
                      [(-11.1 + 0.3 * i, 0.11) for i in range(8)] + [(-8.75, 0.35), (-8.32, 0.28)], (-7.70, 0.36, math.pi))):
    a = agent(1, path[0][0], path[0][1], 0.0, path)
    n, o = mk('NEW', pose=me)._target_blocked_by_me(a), mk('OLD', pose=me)._target_blocked_by_me(a)
    check(f'(4b) {nm} (길이 {length_from_body(a):.2f} m): AB8 {n}, AB7 {o}', n is True and o is True)
a = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 4.0, 10))
me = (4.5, 0.0, math.pi)
check('(4b) 4 m 경로 (시야 끝) 끝 0.5 m 너머에 나 → 예전처럼 연장해 True',
      mk('NEW', pose=me)._target_blocked_by_me(a) is True and mk('OLD', pose=me)._target_blocked_by_me(a) is True)
a = agent(1, 0.0, 0.0, 0.0, [])
me = (2.0, 0.0, math.pi)
check('(4b) 경로 없음 (PAUSE 상대) 이면 자세 방향 연장 그대로 → AB7 과 같이 True',
      mk('NEW', pose=me)._target_blocked_by_me(a) is True and mk('OLD', pose=me)._target_blocked_by_me(a) is True)

# 무작위 PIBT: 끔이면 AB7 과 같다, 3.8 은 True → False 쪽으로만 바뀐다
rng = random.Random(4)
same0 = only_tf = 0
NP = 2000
for i in range(NP):
    a = rand_agent(rng, empty=(i % 6 == 0))
    me = (rng.uniform(-6, 6), rng.uniform(-6, 6), 0.0)
    T_ns = int((2000.0 + i) * 1e9)
    h = rand_hist(rng, a, 2000.0 + i)
    o = mk('OLD', pose=me, t_ns=T_ns, _agent_hist=dict(h))._target_blocked_by_me(a)
    n0 = mk('NEW', th=0.0, pose=me, t_ns=T_ns, _agent_hist=dict(h))._target_blocked_by_me(a)
    n8 = mk('NEW', pose=me, t_ns=T_ns, _agent_hist=dict(h))._target_blocked_by_me(a)
    same0 += (o == n0)
    only_tf += (o == n8 or (o is True and n8 is False))
check(f'(4c) 무작위 {NP}: 끔 (0) 이면 _target_blocked_by_me 가 AB7 과 같다', same0 == NP, f'{same0}/{NP}')
check(f'(4c) 무작위 {NP}: 3.8 은 AB7 의 True 를 False 로만 바꾼다 (False → True 없음)', only_tf == NP, f'{only_tf}/{NP}')

# ============================================================== (5) 교차 예측 감속 (_check_predicted_conflicts)
print('\n=== (5) 교차 예측 감속: 끝난 경로 너머의 가짜 교차 → AB7 감속, AB8 없음')


def pred_fake(which, th=None, nb_path=None, my_path=None):
    t = 3000.0
    f = mk(which, th=th, t_ns=int(t * 1e9), operator_priority=True, _nav_paused=False, is_processing_agent_pause=False,
           is_processing_replan_pause=False, is_processing_goal_occupied_pause=False,
           is_processing_last_goal_occupied_pause=False, nav_stop_complete_=True, current_robot_status='DRIVING',
           _own_path=None, _own_path_t=None, _own_twist=NS(linear=NS(x=0.5)), _pre_slow_active=False, _pre_slow_v=0.0,
           _pre_slow_target=None, _predict_dbg_t=None, _own_speed_hist=collections.deque(maxlen=64), pub_speed_ctrl=Pub(),
           _speed_limited=False, _external_speed_ctrl=None, _last_speed_cmd=None, _v2_mode='pause', v2_enable=True,
           predict_enable=True)
    f._i_have_priority = lambda a, now: False
    nb = agent(1, 0.0, 0.0, 0.0, nb_path)
    f._cached_agents = {1: nb, 2: agent(2, my_path[0][0], my_path[0][1], math.pi / 2, my_path)}
    f._agent_hist = {1: collections.deque([(t - 2.0 + 0.2 * k, -0.5 * (2.0 - 0.2 * k), 0.0) for k in range(11)], maxlen=64)}
    return f


nb15 = straight(0.0, 0.0, 0.0, 1.5, 10)                       # 0.5 m/s 로 오는 이웃, 1.5 m 앞에서 진짜 끝
my = [(3.0, -3.2 + 0.1 * k) for k in range(41)]               # 나: (3,-3.2) → (3,0.8), 상대 연장선 x=3 을 3.2 m 앞에서 가로지름 (도착 시차 < 3 s)
fo, fn, f0 = pred_fake('OLD', nb_path=nb15, my_path=my), pred_fake('NEW', nb_path=nb15, my_path=my), \
    pred_fake('NEW', th=0.0, nb_path=nb15, my_path=my)
for f in (fo, fn, f0):
    f._check_predicted_conflicts()
check('(5) AB7: 끝난 1.5 m 경로를 4 m 로 늘려 x=3 교차 예상 → 미리 감속', fo._pre_slow_active and len(fo.pub_speed_ctrl.sent) == 1,
      str(fo.states))
check('(5) AB8 3.8: 상대는 x=1.5 에서 선다 → 교차 없음·감속 없음', not fn._pre_slow_active and fn.pub_speed_ctrl.sent == [],
      str([m for l, m in fn.log.msgs if 'predict' in m][:1]))
check('(5) AB8 끔 (0): AB7 과 같이 감속', f0._pre_slow_active and len(f0.pub_speed_ctrl.sent) == 1)
nb4 = straight(0.0, 0.0, 0.0, 4.0, 10)
fo, fn = pred_fake('OLD', nb_path=nb4, my_path=my), pred_fake('NEW', nb_path=nb4, my_path=my)
fo._check_predicted_conflicts(); fn._check_predicted_conflicts()
check('(5) 4 m 경로 (시야 끝) 는 둘 다 같은 감속', fo._pre_slow_active and fn._pre_slow_active
      and fo.states == fn.states, f'{fo.states} / {fn.states}')

# ============================================================== (6) 같은 경로 판정은 그대로
print('\n=== (6) _same_path_v2 는 3.8 에서도 AB7 과 같다 (끝난 경로도 연장)')


def sp_fake(which, me_path, nb):
    f = mk(which, _own_path=None, _own_path_t=None)
    f._cached_agents = {2: agent(2, me_path[0][0], me_path[0][1], 0.0, me_path), 1: nb}
    return f


lead = agent(1, 1.2, 0.0, 0.0, straight(1.2, 0.0, 0.0, 0.6, 6))          # 1.2 m 앞서 가는 선두, goal 0.6 m 앞 (끝난 경로)
mine = straight(0.0, 0.0, 0.0, 4.0, 40)
o, n = sp_fake('OLD', mine, lead)._same_path_v2(lead), sp_fake('NEW', mine, lead)._same_path_v2(lead)
fx = sp_fake('NEW', mine, lead)
fx._agent_future_points = lambda a, sp, now, extend_ended=False: node_cls(NEW)._agent_future_points(fx, a, sp, now)   # 모든 호출에 적용했다면
alt = fx._same_path_v2(lead)
check(f'(6) goal 0.6 m 앞인 선두 (같은 차선): AB7 {o} = AB8 {n} (SAME=1). 모두 적용했다면 {alt} (교차로로 바뀜 — 그래서 제외)',
      o == n == NEW.SAME_PATH and alt == NEW.DIFFERENT_PATH)
rng = random.Random(6)
same = 0
NS6 = 800
for i in range(NS6):
    nb = rand_agent(rng)
    mp = [(rng.uniform(-5, 5), rng.uniform(-5, 5))]
    hh = rng.uniform(-math.pi, math.pi)
    for _ in range(rng.choice([1, 5, 20, 40])):
        hh += rng.uniform(-0.3, 0.3)
        mp.append((mp[-1][0] + 0.1 * math.cos(hh), mp[-1][1] + 0.1 * math.sin(hh)))
    T_ns = int((4000.0 + i) * 1e9)
    h = rand_hist(rng, nb, 4000.0 + i)
    fo, fn = sp_fake('OLD', mp, nb), sp_fake('NEW', mp, nb)
    for f in (fo, fn):
        f.t_ns = T_ns; f._agent_hist = dict(h)
    same += (fo._same_path_v2(nb) == fn._same_path_v2(nb))
check(f'(6) 무작위 {NS6}: _same_path_v2 결과 AB7 과 같다 (3.8)', same == NS6, f'{same}/{NS6}')

# ============================================================== (7) 로그: 이웃마다 바뀔 때만, 심각도 info 하나
print('\n=== (7) 로그')
f = mk('NEW')
a_end = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 2.0, 8))
a_full = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 4.0, 10))
for _ in range(30):
    f.adv(0.1); f._agent_future_points(a_end, SP_PIBT, f.now()); f._target_blocked_by_me(a_end)
q58 = [(l, m) for l, m in f.log.msgs if 'Q58' in m]
check('(7) 3 s 동안 60 번 호출 → 로그 1줄 "[V2] 이웃 1 경로 2.00 m < 3.80 → 끝난 경로, 연장 안 함 (Q58 A)"',
      len(q58) == 1 and q58[0][1] == '[V2] 이웃 1 경로 2.00 m < 3.80 → 끝난 경로, 연장 안 함 (Q58 A)', str(q58))
f = mk('NEW')
f._agent_future_points(a_end, SP_PIBT, f.now())                      # t0: 끝남 → 1줄
f.adv(0.5); f._agent_future_points(a_full, SP_PIBT, f.now())         # +0.5 s 시야 끝: 2 s 안이라 안 찍음
f.adv(0.1); f._agent_future_points(a_end, SP_PIBT, f.now())          # +0.6 s 다시 끝남: 찍힌 상태와 같음
f.adv(0.5); f._agent_future_points(a_full, SP_PIBT, f.now())         # +1.1 s 시야 끝: 아직 2 s 안
q58 = [(l, m) for l, m in f.log.msgs if 'Q58' in m]
f.adv(1.0); f._agent_future_points(a_full, SP_PIBT, f.now())         # +2.1 s 시야 끝 → 1줄
f.adv(0.1); f._agent_future_points(a_full, SP_PIBT, f.now())         # 같은 상태 → 없음
q58b = [(l, m) for l, m in f.log.msgs if 'Q58' in m]
check('(7) 2 s 안의 깜빡임은 찍지 않고, 2 s 뒤 바뀐 상태 (시야 끝) 를 1줄', len(q58) == 1 and len(q58b) == 2
      and q58b[1][1] == '[V2] 이웃 1 경로 4.00 m ≥ 3.80 → 시야 끝, 예전처럼 연장 (Q58 A)', str(q58b))
a3 = agent(3, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 1.0, 5))
f.adv(0.1); f._agent_future_points(a3, SP_PIBT, f.now())
check('(7) 다른 이웃 (3) 은 따로 1줄', sum('이웃 3 경로 1.00 m' in m for _, m in f.log.msgs) == 1)
check('(7) Q58 로그 심각도는 info 하나뿐', {l for l, m in f.log.msgs if 'Q58' in m} == {'info'})
f = mk('NEW', th=0.0)
for _ in range(10):
    f.adv(0.1); f._agent_future_points(a_end, SP_PIBT, f.now())
check('(7) 끔 (0) 이면 로그 없음', not any('Q58' in m for _, m in f.log.msgs))
f = mk('NEW')
fx = node_cls(NEW)
f._same_path_v2  # noqa: 존재 확인
f._cached_agents = {2: agent(2, -1.0, 0.0, 0.0, straight(-1.0, 0.0, 0.0, 4.0, 40)), 1: a_end}
f._own_path = None; f._own_path_t = None
f._same_path_v2(a_end)
check('(7) 같은 경로 판정 (연장 유지) 은 Q58 로그를 내지 않는다', not any('Q58' in m for _, m in f.log.msgs))

# ============================================================== (8) 파라미터·AST
print('\n=== (8) 파라미터·AST')
tree = ast.parse(open(NEW_P, encoding='utf-8').read())
dflt = [ast.literal_eval(n.args[1]) for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
        and n.func.attr == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)
        and n.args[0].value == 'agent_path_ended_m']
check('(8) 코드 기본 agent_path_ended_m = 0.0 (꺼짐 = 예전 동작)', dflt == [0.0], str(dflt))
y = yaml.safe_load(open(NEW_Y)); y = y[list(y)[0]]['ros__parameters']
ytxt = open(NEW_Y, encoding='utf-8').read()
check('(8) AB8 yaml: 3.8 + 주석 "nav2 상위 경로는 보통 4 m — 이보다 짧으면 진짜 끝 (Q58 A), 0 = 예전처럼 늘 연장"',
      y.get('agent_path_ended_m') == 3.8 and 'nav2 상위 경로는 보통 4 m — 이보다 짧으면 진짜 끝 (Q58 A), 0 = 예전처럼 늘 연장' in ytxt)
ya = yaml.safe_load(open(AMHS_Y)); ya = ya[list(ya)[0]]['ros__parameters']
y_wo = dict(y); y_wo.pop('agent_path_ended_m')
check('(8) AB8 yaml = amhs yaml + agent_path_ended_m 한 키 (amhs yaml 에는 키 없음)',
      'agent_path_ended_m' not in ya and y_wo == ya)
check('(8) node_params: AB8 + AB8 yaml → self.agent_path_ended_m 3.8', P_NEW.get('agent_path_ended_m') == 3.8)


def funcs(path):
    t = ast.parse(open(path, encoding='utf-8').read())
    return {n.name: ast.dump(n) for n in ast.walk(t) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}


def class_assigns(path):
    t = ast.parse(open(path, encoding='utf-8').read())
    out = {}
    for c in ast.walk(t):
        if isinstance(c, ast.ClassDef):
            for s in c.body:
                if isinstance(s, (ast.Assign, ast.AnnAssign)):
                    tg = s.targets[0] if isinstance(s, ast.Assign) else s.target
                    if isinstance(tg, ast.Name):
                        out[(c.name, tg.id)] = ast.dump(s)
    return out


fa, fb = funcs(NEW_P), funcs(OLD_P)
changed = sorted(k for k in fa if k in fb and fa[k] != fb[k])
added = sorted(set(fa) - set(fb))
check('(8) AB7 대비 바뀐 함수: __init__ (선언·읽기·시작 로그) · _same_path_v2 (extend_ended=True) · _agent_future_points, 새 함수 _agent_path_ended',
      changed == ['__init__', '_agent_future_points', '_same_path_v2'] and added == ['_agent_path_ended'] and not (set(fb) - set(fa)),
      f'changed {changed}, added {added}')
ca, cb = class_assigns(NEW_P), class_assigns(OLD_P)
cadd = sorted(k[1] for k in set(ca) - set(cb))
check('(8) 클래스 속성 추가: _Q58_MIN_SPAN_M · _q58_log · 진단 _Q58_DIAG_SPAN_M · _Q58_DIAG_N · _q58_diag 뿐, 기존 클래스 속성 불변',
      cadd == ['_Q58_DIAG_N', '_Q58_DIAG_SPAN_M', '_Q58_MIN_SPAN_M', '_q58_diag', '_q58_log'] and all(ca.get(k) == v for k, v in cb.items()), str(cadd))
src_new = open(NEW_P, encoding='utf-8').read()
calls = [ln.strip() for ln in src_new.splitlines() if '_agent_future_points(' in ln and 'def ' not in ln]
check('(8) _agent_future_points 호출 3곳 그대로 (same_path·PIBT·예측), extend_ended=True 는 same_path 한 곳',
      len(calls) == 3 and sum('extend_ended=True' in c for c in calls) == 1, str(calls))

# ============================================================== (9) 검토 보강 (10-08): 표본 방식별 4 m 가득 경로, recovery 참 양성, 진단 경고
print('\n=== (9) 표본 방식별 4 m 가득 경로 (격자 0.05 m 반올림·곡선), recovery 참 양성, 문턱 불일치 경고')
SPC, RES_G = 0.078, 0.05


def nav2_dense(kind, L=60.0):
    """본체 (0,0)·+x 에서 시작하는 0.078 m 간격 nav2 경로 (straight / turn90 / uturn)."""
    pts, x, y, h, s_ = [(0.0, 0.0)], 0.0, 0.0, 0.0, 0.0
    while s_ < L:
        k = 0.0
        if kind == 'turn90' and 1.0 < s_ < 1.0 + math.pi / 2 * 0.5:
            k = 1 / 0.5
        if kind == 'uturn' and 0.8 < s_ < 0.8 + math.pi * 0.4:
            k = 1 / 0.4
        h += k * SPC; x += SPC * math.cos(h); y += SPC * math.sin(h); s_ += SPC
        pts.append((x, y))
    return pts


def truncate_local(pts, fwd=4.0):
    """BT TruncatePathLocal 과 같게: 누적 거리가 fwd 를 처음 넘는 점은 빼고 그 앞까지 (끝 미포함 → 4.0 m 이하)."""
    d = 0.0
    for i in range(len(pts) - 1):
        d += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if d > fwd:
            return pts[:i + 1]
    return pts


def sample10(tr, mode, gap=0):
    n = len(tr)
    if mode == 'prop':                                    # 지금 relay (TRAJ_GAP 0): 마지막 표본이 약 90 % 지점
        return [tr[int(i * n / 10)] for i in range(10)] if n > 10 else tr
    if mode == 'trueend':                                 # staged relay 끝점 수정: 마지막 표본 = 진짜 끝
        return [tr[round(i * (n - 1) / 9)] for i in range(10)] if n > 10 else tr
    return [tr[i * gap] for i in range(10) if i * gap < n]          # 현장 GlobalPath[i·gap]


def cell(p, ox, oy):
    return (math.floor((p[0] - ox) / RES_G) * RES_G + ox + RES_G / 2, math.floor((p[1] - oy) / RES_G) * RES_G + oy + RES_G / 2)


tr_len = {k: truncate_local(nav2_dense(k)) for k in ('straight', 'turn90', 'uturn')}
check('(9) TruncatePathLocal 모사: 4 m 가득 경로는 4.0 m 이하 (끝 미포함)',
      all(sum(math.hypot(t[i + 1][0] - t[i][0], t[i + 1][1] - t[i][1]) for i in range(len(t) - 1)) <= 4.0 for t in tr_len.values()))
rng = random.Random(958)
T9 = Time(nanoseconds=9 * 10**12)
for mode, gap, expect_ended in (('trueend', 0, False), ('prop', 0, True)):
    for kind, tr in tr_len.items():
        lens, same_ab7, ended_n = [], 0, 0
        for _ in range(300):
            ox, oy = rng.random() * RES_G, rng.random() * RES_G
            smp = [cell(q, ox, oy) for q in sample10(tr, mode, gap)]
            body = cell((rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04)), ox, oy)
            a = agent(1, body[0], body[1], 0.0, smp)
            lens.append(length_from_body(a))
            n_ = mk('NEW')._agent_future_points(a, SP_PIBT, T9)
            same_ab7 += (n_ == mk('OLD')._agent_future_points(a, SP_PIBT, T9))
            ended_n += (n_ == smp)
        if not expect_ended:
            check(f'(9a) 끝점 수정 relay {kind}: 4 m 가득 300개 길이 {min(lens):.2f}~{max(lens):.2f} m (여유 {min(lens) - 3.8:.2f} m) '
                  f'→ 모두 시야 끝, AB7 과 같다', min(lens) >= 3.8 and same_ab7 == 300, f'{same_ab7}/300')
        else:
            check(f'(9b) [의존성] 지금 relay 비례 솎기 {kind}: 4 m 가득 300개 길이 {min(lens):.2f}~{max(lens):.2f} m '
                  f'→ 3.8 이면 모두 끝남 (relay 끝점 수정 전에 3.8 을 쓰면 연장이 다 꺼진다)', max(lens) < 3.8 and ended_n == 300,
                  f'{ended_n}/300')
for gap, lo, hi in ((6, 3.6, 3.85), (2, 1.3, 1.5)):
    smp = sample10(tr_len['straight'], 'gap', gap)
    a = agent(1, 0.0, 0.0, 0.0, smp)
    ln = length_from_body(a)
    check(f'(9c) [현장 위험] 현장 gap {gap} 표본: 4 m 가득이 {len(smp)}점 {ln:.2f} m → 3.8 이면 끝남으로 본다 (Q55 답 "4 m 그대로" 와 Windows 코드 차이)',
          lo < ln < hi and mk('NEW')._agent_future_points(a, SP_PIBT, T9) == smp)

# (9d) recovery 0.45 m alt path 인데 실제 노선이 나를 지나는 경우 — AB8 은 이 참 양성을 잃는다 (사용자 판단 대기)
rec = straight(0.0, 0.0, 0.0, 0.45, 7)                     # r1: recovery 중 (phase 3, 속도 0), alt path 0.45 m (+x)
me = (2.5, 0.0, math.pi)                                    # 나: 그 실제 노선 (+x 로 계속) 위 2.5 m
a = agent(1, 0.0, 0.0, 0.0, rec, phase=3, cross=0)
o, n = mk('OLD', pose=me)._target_blocked_by_me(a), mk('NEW', pose=me)._target_blocked_by_me(a)
rep = mk('NEW', pose=me)._target_reports_me(a)
check(f'(9d) [참 양성 손실] recovery 0.45 m 7점, 실제 노선이 2.5 m 앞의 나를 지남: AB7 {o} → AB8 {n}, '
      f'관제 cross_agent_id 0 이라 _target_reports_me {rep} → PIBT 대신 "target stopped and has priority" 대기 (M-8 만 남음)',
      o is True and n is False and rep is False)

# (9e) 문턱 불일치 1회 경고 (warn 하나, 별도 call site)
def run_diag(th, paths, n):
    f = mk('NEW', th=th)
    for i in range(n):
        f.adv(0.5)
        f._agent_future_points(paths[i % len(paths)], SP_PIBT, f.now())
    return [(l, m) for l, m in f.log.msgs if '확인 필요' in m]


tr_s = tr_len['straight']
a_prop = agent(1, 0.0, 0.0, 0.0, sample10(tr_s, 'prop'))
a_true = agent(1, 0.0, 0.0, 0.0, sample10(tr_s, 'trueend'))
a_short = agent(3, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 0.45, 7))     # 받은 점 사이 < 1.0 m → 진단에 안 셈
N_D = node_cls(NEW)._Q58_DIAG_N
d1 = run_diag(3.8, [a_prop], N_D - 1)
d2 = run_diag(3.8, [a_prop], N_D)
d3 = run_diag(3.8, [a_prop], 2 * N_D + 5)
check(f'(9e) 비례 솎기 4 m 만 {N_D - 1}회 → 경고 없음, {N_D}회 → warn 1줄, {2 * N_D + 5}회 → 그래도 1줄',
      d1 == [] and len(d2) == 1 and len(d3) == 1 and d2[0][0] == 'warn', str(d2))
L_PROP = length_from_body(a_prop)
check(f'(9e) 경고 문구 "[V2] Q58 A 확인 필요: 이웃 경로 {N_D}회 중 가장 긴 것 {L_PROP:.2f} m < 문턱 3.80 m → ..."',
      len(d2) == 1 and d2[0][1].startswith(f'[V2] Q58 A 확인 필요: 이웃 경로 {N_D}회 중 가장 긴 것 {L_PROP:.2f} m < 문턱 3.80 m'), d2[0][1] if d2 else '')
check('(9e) 문턱 이상 경로를 한 번이라도 보면 경고 없음 (끝점 수정 relay 1 + 비례 1199)',
      run_diag(3.8, [a_true] + [a_prop] * (2 * N_D - 1), 2 * N_D) == [])
check('(9e) 받은 점 사이 < 1.0 m (recovery 0.45 m) 와 빈 경로는 진단에 안 센다',
      run_diag(3.8, [a_short, agent(4, 0.0, 0.0, 0.0, [])], 2 * N_D) == [])
check('(9e) 끔 (0) 이면 진단도 없음', run_diag(0.0, [a_prop], N_D + 5) == [])
check('(9e) 3.35 이면 비례 솎기 4 m 도 시야 끝 → 경고 없음', run_diag(3.35, [a_prop], N_D + 5) == [])

# (9f) 로그 문턱 소수 둘째 자리 (3.35 문턱에서 3.37 m 가 "≥ 3.4" 로 틀려 보이지 않게)
f = mk('NEW', th=3.35)
a3 = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 3.0, 10))
a337 = agent(1, 0.0, 0.0, 0.0, straight(0.0, 0.0, 0.0, 3.37, 10))
f._agent_future_points(a3, SP_PIBT, f.now())
f.adv(3.0)
f._agent_future_points(a337, SP_PIBT, f.now())
q = [m for _, m in f.log.msgs if 'Q58 A)' in m]
check('(9f) 문턱 3.35: "3.00 m < 3.35" 뒤 "3.37 m ≥ 3.35" (예전 .1f 면 "3.37 m ≥ 3.4" 로 틀려 보였다)',
      q == ['[V2] 이웃 1 경로 3.00 m < 3.35 → 끝난 경로, 연장 안 함 (Q58 A)',
            '[V2] 이웃 1 경로 3.37 m ≥ 3.35 → 시야 끝, 예전처럼 연장 (Q58 A)'], str(q))

# (9g) _agent_path_ended 의 logger call site: 이웃 상태 줄 = info 한 곳, 진단 = warn 한 곳 (심각도 함정 없음)
fn_ast = [n for n in ast.walk(ast.parse(open(NEW_P, encoding='utf-8').read()))
          if isinstance(n, ast.FunctionDef) and n.name == '_agent_path_ended'][0]
sev = sorted(c.func.attr for c in ast.walk(fn_ast) if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)
             and isinstance(c.func.value, ast.Call) and isinstance(c.func.value.func, ast.Attribute)
             and c.func.value.func.attr == 'get_logger')
check('(9g) _agent_path_ended logger 호출: info 1곳 + warn 1곳 (각 call site 심각도 고정)', sev == ['info', 'warn'], str(sev))
src_fn = ast.get_source_segment(open(NEW_P, encoding='utf-8').read(), [n for n in ast.walk(ast.parse(open(NEW_P, encoding='utf-8').read()))
                                                                     if isinstance(n, ast.FunctionDef) and n.name == '_agent_future_points'][0])
check('(9g) _agent_future_points docstring 에 옛 "4 m 경로의 앞 0.8 m 만" 이 없다', '앞 0.8 m 만' not in src_fn)

print(f"\nPASS {sum(ok for _, ok in RES)}  FAIL {sum(not ok for _, ok in RES)}")
sys.exit(0 if all(ok for _, ok in RES) else 1)
