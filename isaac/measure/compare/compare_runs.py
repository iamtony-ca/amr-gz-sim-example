#!/usr/bin/env python3
"""[SIM_LAYOUT S0] 두 판 폴더를 정규화해 비교한다 (stdlib, yaml 은 있으면 씀).

    python3 -I compare_runs.py <판 A> <판 B> [--allow RE]... [--allow-file F] [--path-prefix P]...
                               [--tol 이름=abs:X|rel:X]... [--skip-sec 300] [--json out.json] [--diff-lines 40]

판 폴더: RUN_INFO 가 있는 폴더 (예 results/runs/isf_scale_n2_v_cad_a_amcl/n2). RUN_INFO 가 없고 RUN_INFO 를 가진
하위 폴더가 하나뿐이면 그 폴더로 내려간다 (results/runs/<이름> 을 줘도 된다).

구조 비교 (같아야 함): RUN_INFO (키 단위), PREFLIGHT (줄 multiset), AMHS_DEVIATION.txt (줄 multiset),
  effective_r*/ 와 r*/ 의 파일 목록과 내용 (yaml 은 키 평탄화, lua·기타는 줄), robots.json (domain 등 정규화),
  launch.log (하네스 줄: 모드·인자·점검 결과), r*.log 의 노드 목록 ('process started' 의 노드 이름 집합).
동작 비교 (허용 범위): relay [OK] 수·[FAIL:abort] 수·노선 완주 (임무 완료) 수, 노드 사망 (r*.log 'process has died',
  watch.log 요약), 재기동 수 (같은 노드 이름의 'process started' 추가분), watch.log 요약 수치, Isaac RTF
  (isaac_stats.json, 없으면 world.log), res_monitor cpu1m 평균 (릴레이 기동 + skip-sec 이후), 주행 거리 (poses.log).

정규화 (항상): 두 판의 폴더 경로 (호스트·컨테이너 표기 둘 다) → <RUN>, 시각 HH:MM:SS → <T>, 날짜 → <D>,
  pid → <PID>, 도메인 번호 (도메인 N, ROS_DOMAIN_ID=N, "domains") → <DOM>, ros_logs 폴더 이름, 임시 폴더 접미사.
  --path-prefix P: P 를 <WS> 로 바꾼다 (여러 번; 호스트 표기 /home/.../volume 와 /isaac-sim/volume 둘 다 넣는다).
허용 차이: --allow RE (여러 번) / --allow-file (한 줄에 정규식 하나, # 주석). 구조 차이 항목은
  "<출처>| <내용>" 문자열로 만들어지고, 정규식이 그 문자열에 search 로 걸리면 '허용된 구조 차이' 로 따로 보고한다
  (실패로 치지 않는다). 예: --allow '^RUN_INFO\\| code_md5\\.' --allow '^PREFLIGHT\\| INFO env SIM_'
동작 허용 범위: --tol 이름=abs:X 또는 rel:X (기본값은 아래 DEFAULT_TOL). rel 은 |A-B| / max(|A|,|B|).

종료 코드: 0 = 구조 같음 + 동작 범위 안, 1 = 구조 차이 있음, 2 = 구조는 같고 동작만 범위 밖, 3 = 입력 오류.
"""
import argparse, collections, fnmatch, json, os, re, shlex, sys

try:
    import yaml  # noqa
except Exception:  # pragma: no cover
    yaml = None

DEFAULT_TOL = collections.OrderedDict([
    ('node_died_total', 'abs:0'),
    ('respawn_total', 'abs:0'),
    ('watch_node_died', 'abs:0'),
    ('watch_collision_suspect', 'abs:2'),
    ('watch_jam_total', 'abs:1'),
    ('relay_ok_total', 'rel:0.25'),
    ('relay_abort_total', 'abs:6'),
    ('route_done_total', 'rel:0.25'),
    ('route_done.*', 'rel:0.35'),
    ('node_pass_total', 'rel:0.25'),
    ('rtf', 'abs:0.02'),
    ('rtf_steady', 'abs:0.02'),
    ('kit_cpu_one_core', 'rel:0.15'),
    ('cpu1m_mean', 'rel:0.15'),
    ('dist_total_m', 'rel:0.2'),
    ('dist_m.*', 'rel:0.3'),
])


# ---------------------------------------------------------------- 입력
def resolve_run(p):
    p = os.path.abspath(p.rstrip('/'))
    if os.path.isfile(os.path.join(p, 'RUN_INFO')):
        return p
    subs = [os.path.join(p, d) for d in sorted(os.listdir(p)) if os.path.isfile(os.path.join(p, d, 'RUN_INFO'))] \
        if os.path.isdir(p) else []
    if len(subs) == 1:
        return subs[0]
    raise SystemExit(f'[compare_runs] RUN_INFO 를 못 찾음 (하위 후보 {len(subs)} 개): {p}')


UNREADABLE = []   # [S0 11-17] 있는데 못 읽은 파일 (예: 호스트 tony 로 1234 의 0600 effective yaml) — 조용히 같다고 치지 않는다


def read(path):
    try:
        with open(path, errors='replace') as f:
            return f.read()
    except OSError:
        if os.path.exists(path):
            UNREADABLE.append(path)
        return None


def host_container_forms(path):
    """경로 하나의 호스트·컨테이너 두 표기. /home/<u>/docker/<c>/volume/... ↔ /isaac-sim/volume/..."""
    out = {path, os.path.realpath(path)}
    for p in list(out):
        m = re.match(r'^/home/[^/]+/docker/[^/]+/volume(/.*)?$', p)
        if m:
            out.add('/isaac-sim/volume' + (m.group(1) or ''))
        m = re.match(r'^/isaac-sim/volume(/.*)?$', p)
        if m:
            out.add('<HOSTVOL>' + (m.group(1) or ''))
    return sorted((x for x in out if not x.startswith('<')), key=len, reverse=True)


class Normalizer:
    def __init__(self, run_dir, prefixes, extra_masks):
        reps = []
        for d in (run_dir, os.path.dirname(run_dir)):
            tag = '<RUN>' if d == run_dir else '<RUNP>'
            for f in host_container_forms(d):
                reps.append((f, tag))
        for p in prefixes:
            for f in host_container_forms(os.path.abspath(p.rstrip('/'))) if p.startswith('/') else [p]:
                reps.append((f, '<WS>'))
        self.reps = sorted(reps, key=lambda x: len(x[0]), reverse=True)
        self.masks = [
            (re.compile(r'\b\d{4}-\d\d-\d\d[-_ T]\d\d[-:]\d\d[-:]\d\d(?:[-.]\d+)?(?:-[A-Za-z0-9_.]+-\d+)?'), '<DT>'),
            (re.compile(r'\b\d{4}-\d\d-\d\d\b'), '<D>'),
            (re.compile(r'\b\d\d:\d\d:\d\d(?:\.\d+)?\b'), '<T>'),
            (re.compile(r'(?i)(\bpid\b[ =:\[]*|kit_pid=|kit pid |pidnum[ =:]*)\d+'), r'\1<PID>'),
            (re.compile(r'(도메인 |ROS_DOMAIN_ID=|domain_id[=: ]+)\d+'), r'\1<DOM>'),
            (re.compile(r'\b(carto_lua|tmp)_[A-Za-z0-9_]{6,}\b'), r'\1_<RND>'),
            (re.compile(r'(/tmp/)[A-Za-z0-9_.-]+'), r'\1<RND>'),
        ] + [(re.compile(a), b) for a, b in extra_masks]

    def __call__(self, s):
        for a, b in self.reps:
            if a:
                s = s.replace(a, b)
        for rx, b in self.masks:
            s = rx.sub(b, s)
        return s.rstrip()


# ---------------------------------------------------------------- 구조 항목
def run_info_items(text, norm):
    """RUN_INFO 한 줄 = '<첫 토큰이 = 없으면 그 이름>' 섹션 + key=value 토큰. 키마다 항목 하나."""
    items = []
    seen = collections.Counter()
    for line in (text or '').splitlines():
        line = norm(line)
        if not line.strip():
            continue
        try:
            toks = shlex.split(line, posix=True)
        except ValueError:
            toks = line.split()
        sec = ''
        if toks and '=' not in toks[0]:
            sec = toks[0]
            toks = toks[1:]
        kv = [t for t in toks if '=' in t]
        if not kv:
            key = f'{sec}.' if sec else '.'
            seen[key] += 1
            items.append(f'{key}#{seen[key]} {" ".join(toks)}'.rstrip())
            continue
        rest = ' '.join(t for t in toks if '=' not in t)
        for t in kv:
            k, v = t.split('=', 1)
            key = f'{sec}.{k}' if sec else k
            seen[key] += 1
            suffix = f'#{seen[key]}' if seen[key] > 1 else ''
            items.append(f'{key}{suffix}={v}')
        if rest:
            items.append(f'{sec}.+ {rest}')
    return items


def flatten_yaml(text):
    data = yaml.safe_load(text)
    out = []

    def rec(prefix, v):
        if isinstance(v, dict):
            if not v:
                out.append(f'{prefix}: {{}}')
            for k in v:
                rec(f'{prefix}.{k}' if prefix else str(k), v[k])
        else:
            out.append(f'{prefix}: {json.dumps(v, ensure_ascii=False, sort_keys=True, default=str)}')
    rec('', data)
    return out


def file_lines(path, norm):
    text = read(path)
    if text is None:
        return None
    norm_text = '\n'.join(norm(l) for l in text.splitlines())
    if yaml is not None and path.endswith(('.yaml', '.yml')):
        try:
            return flatten_yaml(norm_text)
        except Exception:
            pass
    return [l for l in norm_text.splitlines() if l.strip()]


def list_files(D, pattern_dirs):
    out = {}
    for d in sorted(os.listdir(D)):
        if not any(fnmatch.fnmatch(d, p) for p in pattern_dirs) or not os.path.isdir(os.path.join(D, d)):
            continue
        for root, dirs, files in os.walk(os.path.join(D, d)):
            dirs.sort()
            for f in sorted(files):
                full = os.path.join(root, f)
                out[os.path.relpath(full, D)] = full
    return out


def launch_items(text, norm):
    items = []
    for line in (text or '').splitlines():
        s = norm(line)
        s = re.sub(r'RTF \{.*?\}', 'RTF {…}', s)
        s = re.sub(r'\(\d+(?:\.\d+)? s', '(<N> s', s)
        s = re.sub(r'(relay at |running )\d+', r'\1<N>', s)
        if s.strip():
            items.append(s.strip())
    return items


START_RE = re.compile(r'^\[INFO\] \[([A-Za-z0-9_.]+)-(\d+)\]: process started with pid')
DIED_RE = re.compile(r'^\[(?:ERROR|INFO)\] \[([A-Za-z0-9_.]+)-(\d+)\]: process has died')


def robot_logs(D):
    return sorted(f for f in os.listdir(D) if re.fullmatch(r'r\d+\.log', f))


def node_info(D):
    nodes = {}
    for f in robot_logs(D):
        started = collections.Counter(); died = []
        with open(os.path.join(D, f), errors='replace') as fh:
            for line in fh:
                m = START_RE.match(line)
                if m:
                    started[f'{m.group(1)}-{m.group(2)}'] += 1   # 같은 name-N 이 다시 나오면 respawn
                    continue
                m = DIED_RE.match(line)
                if m:
                    died.append(f'{m.group(1)}-{m.group(2)}')
        nodes[f[:-4]] = {'started': started, 'died': died}
    return nodes


def multiset_diff(a, b):
    ca, cb = collections.Counter(a), collections.Counter(b)
    only_a = sorted((ca - cb).elements())
    only_b = sorted((cb - ca).elements())
    return only_a, only_b


def structure(DA, DB, na, nb, diff_lines):
    """[(출처, 'A만'|'B만'|'내용', 문자열)] 목록."""
    diffs = []

    def add_ms(src, a, b):
        oa, ob = multiset_diff(a, b)
        diffs.extend((src, 'A만', x) for x in oa)
        diffs.extend((src, 'B만', x) for x in ob)

    add_ms('RUN_INFO', run_info_items(read(os.path.join(DA, 'RUN_INFO')), na),
           run_info_items(read(os.path.join(DB, 'RUN_INFO')), nb))
    for fn in ('PREFLIGHT', 'AMHS_DEVIATION.txt'):
        ta, tb = read(os.path.join(DA, fn)), read(os.path.join(DB, fn))
        if ta is None and tb is None:
            continue
        if (ta is None) != (tb is None):
            diffs.append((fn, '파일', f'{"A" if ta is None else "B"} 에 없음'))
            continue
        add_ms(fn, [na(l) for l in ta.splitlines() if l.strip()], [nb(l) for l in tb.splitlines() if l.strip()])
    # effective_r*/, r*/ (판이 만든 로봇별 설정)
    fa, fb = list_files(DA, ['effective_r*', 'r[0-9]*']), list_files(DB, ['effective_r*', 'r[0-9]*'])
    ka = {na(k): v for k, v in fa.items()}
    kb = {nb(k): v for k, v in fb.items()}
    for k in sorted(set(ka) - set(kb)):
        diffs.append(('files', 'A만', k))
    for k in sorted(set(kb) - set(ka)):
        diffs.append(('files', 'B만', k))
    for k in sorted(set(ka) & set(kb)):
        la, lb = file_lines(ka[k], na), file_lines(kb[k], nb)
        if la is None or lb is None:
            continue
        if la != lb:
            oa, ob = multiset_diff(la, lb)
            if not oa and not ob:
                diffs.append((k, '순서', '같은 줄, 순서만 다름'))
            diffs.extend((k, 'A만', x) for x in oa[:diff_lines])
            diffs.extend((k, 'B만', x) for x in ob[:diff_lines])
            if len(oa) > diff_lines or len(ob) > diff_lines:
                diffs.append((k, '생략', f'A만 {len(oa)} / B만 {len(ob)} 줄 중 {diff_lines} 줄만 보임'))
    # robots.json
    ja, jb = read(os.path.join(DA, 'robots.json')), read(os.path.join(DB, 'robots.json'))
    if ja is not None and jb is not None:
        def rj(t, n):
            try:
                o = json.loads(t)
            except ValueError:
                return [n(l) for l in t.splitlines()]
            s = json.dumps(o, indent=0, sort_keys=True, ensure_ascii=False)
            s = re.sub(r'"(domain|ros_domain_id)": \d+', r'"\1": <DOM>', s)
            return [n(l) for l in s.splitlines() if l.strip()]
        add_ms('robots.json', rj(ja, na), rj(jb, nb))
    add_ms('launch.log', launch_items(read(os.path.join(DA, 'launch.log')), na),
           launch_items(read(os.path.join(DB, 'launch.log')), nb))
    # 노드 목록 (이름 집합; 재기동 수는 동작 쪽)
    ia, ib = node_info(DA), node_info(DB)
    for r in sorted(set(ia) | set(ib)):
        if r not in ia or r not in ib:
            diffs.append((f'{r}.log', '파일', f'{"A" if r not in ia else "B"} 에 없음'))
            continue
        # 실행 파일 이름 multiset (launch 번호 -N 은 기동 순서라 빼고 센다)
        add_ms(f'{r}.log 노드', [k.rsplit('-', 1)[0] for k in ia[r]['started']],
               [k.rsplit('-', 1)[0] for k in ib[r]['started']])
    return diffs, ia, ib


# ---------------------------------------------------------------- 동작 항목
def sod(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)


WATCH_KEYS = [('watch_collision_suspect', r'충돌 의심 (\d+)회'), ('watch_jam_allstop', r'전원정지 잼 (\d+)회'),
              ('watch_jam_single', r'개별 잼 (\d+)회'), ('watch_jam_nofinish', r'완주없음 잼 (\d+)회'),
              ('watch_node_died', r'노드 사망 (\d+)대'), ('watch_checks', r'점검 (\d+)회')]


def behaviour(D, nodes, skip_sec):
    m = collections.OrderedDict()
    launch = read(os.path.join(D, 'launch.log')) or ''
    mt = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', launch)
    relay_t = sod(mt.group(1)) if mt else None
    # relay
    ok = collections.Counter(); route = collections.Counter(); npass = collections.Counter(); abort = collections.Counter()
    fail_other = collections.Counter()
    for line in (read(os.path.join(D, 'relay.log')) or '').splitlines():
        mm = re.search(r'\[(r\d+)\] \[(OK|FAIL:[a-z_]+)\] (.*)', line)
        if not mm:
            continue
        r, kind, rest = mm.groups()
        if kind == 'OK':
            ok[r] += 1
            if '노선 완주' in rest: route[r] += 1
            elif '중간 노드 통과' in rest: npass[r] += 1
        elif kind == 'FAIL:abort':
            abort[r] += 1
        else:
            fail_other[f'{r}:{kind}'] += 1
    m['relay_ok_total'] = sum(ok.values())
    m['relay_abort_total'] = sum(abort.values())
    m['relay_fail_other_total'] = sum(fail_other.values())
    m['route_done_total'] = sum(route.values())
    m['node_pass_total'] = sum(npass.values())
    for r in sorted(set(ok) | set(abort)):
        m[f'route_done.{r}'] = route[r]
        m[f'relay_ok.{r}'] = ok[r]
        m[f'relay_abort.{r}'] = abort[r]
    # 노드 사망 / 재기동
    m['node_died_total'] = sum(len(v['died']) for v in nodes.values())
    m['respawn_total'] = sum(c - 1 for v in nodes.values() for c in v['started'].values() if c > 1)
    m['nodes_started_names'] = sum(len(v['started']) for v in nodes.values())
    # watch
    wl = read(os.path.join(D, 'watch.log')) or ''
    summ = [l for l in wl.splitlines() if '요약' in l]
    if summ:
        s = summ[-1]
        for k, rx in WATCH_KEYS:
            x = re.search(rx, s)
            if x: m[k] = int(x.group(1))
        m['watch_jam_total'] = sum(m.get(k, 0) for k in ('watch_jam_allstop', 'watch_jam_single', 'watch_jam_nofinish'))
    m['watch_alerts'] = sum(1 for l in wl.splitlines() if '!!' in l)
    # RTF
    st = read(os.path.join(D, 'isaac_stats.json'))
    if st:
        try:
            o = json.loads(st)
            for k_src, k in (('rtf', 'rtf'), ('rtf_steady', 'rtf_steady'), ('cpu_pct_one_core_steady', 'kit_cpu_one_core')):
                if o.get(k_src) is not None: m[k] = o[k_src]
        except ValueError:
            pass
    if 'rtf' not in m:
        rt = []
        for line in (read(os.path.join(D, 'world.log')) or '').splitlines():
            if line.startswith('[fleet] RTF '):
                try: rt.append(json.loads(line[len('[fleet] RTF '):]))
                except ValueError: pass
        if len(rt) > 1:
            w = rt[-1]['wall'] - rt[0]['wall']; s = rt[-1]['sim'] - rt[0]['sim']
            m['rtf'] = round(s / w, 4) if w > 0 else None
            m['kit_cpu_one_core'] = round(sum(r['cpu_pct_one_core'] for r in rt[1:]) / (len(rt) - 1), 1)
    # res_monitor cpu1m
    cpu = []
    for line in (read(os.path.join(D, 'res_monitor.log')) or '').splitlines():
        mm = re.match(r'(\d\d:\d\d:\d\d) cpu1m +([\d.]+)%', line)
        if mm:
            t = sod(mm.group(1))
            if relay_t is not None and t < relay_t - 43200: t += 86400
            if relay_t is None or t >= relay_t + skip_sec: cpu.append(float(mm.group(2)))
    if cpu:
        m['cpu1m_mean'] = round(sum(cpu) / len(cpu), 2)
        m['cpu1m_n'] = len(cpu)
    # 거리
    dist = collections.defaultdict(float); last = {}
    for line in (read(os.path.join(D, 'poses.log')) or '').splitlines():
        p = line.split()
        if len(p) < 5: continue
        try: x, y = float(p[2]), float(p[3])
        except ValueError: continue
        r = p[1]
        if r in last: dist[r] += ((x - last[r][0]) ** 2 + (y - last[r][1]) ** 2) ** 0.5
        last[r] = (x, y)
    if dist:
        m['dist_total_m'] = round(sum(dist.values()), 1)
        for r in sorted(dist): m[f'dist_m.{r}'] = round(dist[r], 1)
    return m


def parse_tol(s):
    kind, _, val = s.partition(':')
    if kind not in ('abs', 'rel'):
        raise SystemExit(f'[compare_runs] --tol 형식: 이름=abs:X 또는 rel:X ({s})')
    return kind, float(val)


def tol_for(name, tols):
    for pat, t in tols.items():
        if fnmatch.fnmatchcase(name, pat):
            return t
    return None


def judge(a, b, tol):
    if a is None or b is None:
        return 'MISSING' if (a is None) != (b is None) else 'n/a', None
    if tol is None:
        return 'info', None
    kind, x = tol
    d = abs(a - b)
    if kind == 'abs':
        return ('OK' if d <= x + 1e-12 else 'OUT'), d
    den = max(abs(a), abs(b))
    r = 0.0 if den == 0 else d / den
    return ('OK' if r <= x + 1e-12 else 'OUT'), r


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run_a'); ap.add_argument('run_b')
    ap.add_argument('--allow', action='append', default=[], help='구조 차이 허용 정규식 ("<출처>| <내용>" 에 search)')
    ap.add_argument('--allow-file', action='append', default=[])
    ap.add_argument('--path-prefix', action='append', default=[], help='<WS> 로 바꿀 경로 접두 (여러 번)')
    ap.add_argument('--mask', action='append', default=[], help='추가 정규화 RE=>REPL (두 판 모두)')
    ap.add_argument('--tol', action='append', default=[], help='동작 허용 범위 이름=abs:X|rel:X (fnmatch 이름)')
    ap.add_argument('--skip-sec', type=float, default=300)
    ap.add_argument('--diff-lines', type=int, default=40)
    ap.add_argument('--width', type=int, default=300, help='화면에 보이는 차이 줄 최대 글자 (JSON 은 전체)')
    ap.add_argument('--json', default=None)
    a = ap.parse_args()
    try:
        DA, DB = resolve_run(a.run_a), resolve_run(a.run_b)
    except SystemExit as e:
        print(e, file=sys.stderr); return 3
    allows = list(a.allow)
    for f in a.allow_file:
        for line in (read(f) or '').splitlines():
            line = line.strip()
            if line and not line.startswith('#'):
                allows.append(line)
    allow_rx = [(s, re.compile(s)) for s in allows]
    masks = []
    for s in a.mask:
        if '=>' not in s:
            print(f'[compare_runs] --mask 형식 RE=>REPL: {s}', file=sys.stderr); return 3
        masks.append(tuple(s.split('=>', 1)))
    tols = collections.OrderedDict()
    for s in a.tol:
        k, _, v = s.partition('=')
        tols[k] = parse_tol(v)
    for k, v in DEFAULT_TOL.items():
        tols.setdefault(k, parse_tol(v))
    na = Normalizer(DA, a.path_prefix, masks); nb = Normalizer(DB, a.path_prefix, masks)

    diffs, ia, ib = structure(DA, DB, na, nb, a.diff_lines)
    hard, allowed = [], []
    allow_hits = collections.Counter()
    for src, side, text in diffs:
        key = f'{src}| {text}'
        hit = next((s for s, rx in allow_rx if rx.search(key)), None)
        if hit:
            allowed.append((src, side, text, hit)); allow_hits[hit] += 1
        else:
            hard.append((src, side, text))

    ma, mb = behaviour(DA, ia, a.skip_sec), behaviour(DB, ib, a.skip_sec)
    rows = []
    for k in list(ma) + [k for k in mb if k not in ma]:
        va, vb = ma.get(k), mb.get(k)
        t = tol_for(k, tols)
        verdict, d = judge(va, vb, t)
        rows.append({'metric': k, 'a': va, 'b': vb, 'tol': f'{t[0]}:{t[1]:g}' if t else '-', 'diff': d, 'verdict': verdict})
    warn = []
    for name, mm in (('A', ma), ('B', mb)):
        if mm.get('node_died_total') or mm.get('watch_node_died'):
            warn.append(f'{name}: 노드 사망 {mm.get("node_died_total")} (watch {mm.get("watch_node_died")})')
        if mm.get('respawn_total'):
            warn.append(f'{name}: 재기동 {mm.get("respawn_total")} 회')
    out_beh = [r for r in rows if r['verdict'] in ('OUT', 'MISSING')]

    print(f'A = {DA}\nB = {DB}')
    print(f'정규화: <RUN>/<RUNP> 판 경로, <WS> 접두 {a.path_prefix or "(없음)"}, 시각·날짜·pid·도메인; yaml 평탄화 {"켬" if yaml else "끔 (yaml 없음)"}')
    print(f'\n== 구조 차이 (실패) {len(hard)} 건')
    cut = lambda t: t if len(t) <= a.width else t[:a.width] + f' …(+{len(t) - a.width})'
    for src, side, text in hard:
        print(f'  [{side}] {src}| {cut(text)}')
    print(f'\n== 구조 차이 (허용 목록) {len(allowed)} 건')
    for s, n in allow_hits.items():
        print(f'  허용 /{s}/ : {n} 건')
    for src, side, text, hit in allowed[:a.diff_lines]:
        print(f'  [{side}] {src}| {cut(text)}')
    if len(allowed) > a.diff_lines:
        print(f'  … {len(allowed) - a.diff_lines} 건 생략')
    unused = [s for s, _ in allow_rx if s not in allow_hits]
    if unused:
        print(f'  (걸린 것 없는 허용 규칙: {unused})')
    print(f'\n== 동작 차이 (허용 범위)  범위 밖 {len(out_beh)} 건')
    print(f'  {"지표":28s} {"A":>12s} {"B":>12s} {"범위":>10s} {"차":>8s}  판정')
    for r in rows:
        d = '' if r['diff'] is None else f'{r["diff"]:.3g}'
        print(f'  {r["metric"]:28s} {str(r["a"]):>12s} {str(r["b"]):>12s} {r["tol"]:>10s} {d:>8s}  {r["verdict"]}')
    for w in warn:
        print(f'  경고: {w}')
    rc = 1 if hard else (2 if out_beh else 0)
    if UNREADABLE:
        warn.append(f'읽지 못한 파일 {len(UNREADABLE)} 개 (비교 안 됨): ' + ' '.join(sorted(set(UNREADABLE))))
        print(f'\n== 읽지 못한 파일 {len(set(UNREADABLE))} 개 — 비교하지 못했으므로 입력 오류로 끝낸다 '
              f'(컨테이너 안 isaac-sim 으로 돌리거나 fix-perms 뒤 다시)')
        for u in sorted(set(UNREADABLE)):
            print(f'  {u}')
        rc = 3
    print(f'\n결과: {["같음 (PASS)", "구조 차이 (FAIL)", "동작 범위 밖 (FAIL)", "입력 오류 (읽지 못한 파일)"][rc]}  rc={rc}')
    if a.json:
        o = {'a': DA, 'b': DB, 'path_prefix': a.path_prefix, 'allow': allows,
             'structure_fail': [dict(src=s, side=d, text=t) for s, d, t in hard],
             'structure_allowed': [dict(src=s, side=d, text=t, rule=h) for s, d, t, h in allowed],
             'behaviour': rows, 'warnings': warn, 'rc': rc}
        with open(a.json, 'w') as f:
            json.dump(o, f, ensure_ascii=False, indent=1)
    return rc


if __name__ == '__main__':
    sys.exit(main())
