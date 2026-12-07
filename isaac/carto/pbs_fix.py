#!/usr/bin/env python3
"""[SR 사본 11-24: 원본 PRIV history/measure_layout/dflt2h/mapfix/pbs_fix.py — 입력·출력 경로는 그 폴더 기준 (OUT = 이 파일 폴더이니 여기서 돌리면 isaac/carto 에 쓴다; 다시 만들 때는 PRIV 원본을 쓴다). 결과 isaac/maps/net_grid34_carto_fixA.*]
[mapfix 11-24] sim-only corrected COPIES of the frozen grid34 pbstream (old file is read only, never changed).
  python3 -B pbs_fix.py      -> net_grid34_carto_fixR.bag.pbstream, net_grid34_carto_fixA.bag.pbstream, pbs_fix.txt, pbs_fix_corr.json
Wire format (cartographer io/proto_stream.cc, mapping/proto/*.proto, read from amhs/software/cartographer, read only):
  uint64 LE magic 0x7b1d1f7b5bf501db, then per message: uint64 LE size + gzip(level 1 = boost best_speed) of one SerializedData.
  SerializedData: 1 pose_graph | 2 builder options | 3 submap | 4 node | 5 trajectory_data.
  PoseGraph(1): 2 constraint (frozen file: 0 of them) , 4 trajectory { 1 node {7 node_index, 1 timestamp, 5 pose=GLOBAL tracking->map},
                                                                      2 submap {2 submap_index, 1 pose=GLOBAL submap->map} }
  Submap(3): 2 submap_2d {1 local_pose, 2 num_range_data, 3 finished, 4 grid}     Node(4): 5 node_data {1 timestamp, 2 gravity_alignment, 7 local_pose}
  Rigid3d: 1 translation {1 x,2 y,3 z double}, 2 rotation {1 x,2 y,3 z,4 w double}  -> fixed 8-byte fields, patched in place.
Only GLOBAL poses (pose graph chunk) are changed. A correction D = 2D rigid (dx, dy, dyaw) is applied by LEFT multiplication
  (t' = R_D t + d, q' = q_z(dyaw) * q), so z / roll / pitch / gravity part are kept; ZYX yaw grows by dyaw exactly.
Membership (which nodes are in which submap) = INTRA_SUBMAP constraints of the raw mapping pbstream (the frozen file has none).
Truth = Isaac base_link pose (= imu_link = tracking frame, offset 0) from pairs.jsonl, interpolated at node time (same as mapchk node_vs_truth.py).
  R: one global C_R fitted on (node global, truth) of all matched nodes, applied to every submap and node global pose.
  A: per submap C_s fitted on (T_s * L_n, truth_n), T_s = G_s * S_s^-1 (submap local->global), L_n node local pose; G_s' = C_s * G_s.
     Node global poses := truth_n (matched nodes); nodes without truth get C of their first submap.
  fit: min sum |C p - q|^2 + RYAW^2 sum (yaw_p + dyaw - yaw_q)^2 (RYAW = 2 m: a yaw error moves scan points ~1-3 m away)."""
import sys; sys.dont_write_bytecode = True
import struct, zlib, math, json, hashlib, os
import numpy as np

OLD = os.path.expanduser('~/docker/isaac-sim-620/volume/work/sim_ws/maps/net_grid34_carto.bag.pbstream')
OLD2 = os.path.expanduser('~/docker/isaac-sim-620/volume/work/v2_ws/src/amr-gz-sim-example/isaac/maps/net_grid34_carto.bag.pbstream')
RAW = os.path.expanduser('~/docker/isaac-sim-620/volume/work/v2_ws/src/amr_sim_private/history/ifw/carto/runs/map_v2/raw/grid34_raw.bag.pbstream')
PAIRS = os.path.expanduser('~/docker/isaac-sim-620/volume/work/v2_ws/src/amr_sim_private/history/ifw/carto/runs/map_v2/pairs.jsonl')
OUT = os.path.dirname(os.path.abspath(__file__))
MAGIC = 0x7b1d1f7b5bf501db
RYAW = 2.0                  # m, yaw weight lever
NRD = 45                    # lua TRAJECTORY_BUILDER_2D.submaps.num_range_data (configs/cartographer_sim_mapping.lua:78)
GUARD_N, GUARD_SPREAD, GUARD_RMS = 20, 0.30, 0.03   # A per-submap fit guard: matched nodes, position spread rms (m), residual rms (m)

# ---------------------------------------------------------------- wire
def varint(b, i):
    r = s = 0
    while True:
        c = b[i]; i += 1; r |= (c & 0x7f) << s; s += 7
        if c < 0x80: return r, i

def walk(b, lo, hi):
    """yield (field, wiretype, start, end, int_value) over b[lo:hi]; start/end are absolute offsets of the payload."""
    i = lo
    while i < hi:
        k, i = varint(b, i); f, wt = k >> 3, k & 7
        if wt == 0: v, j = varint(b, i); yield f, wt, i, j, v; i = j
        elif wt == 1: yield f, wt, i, i + 8, None; i += 8
        elif wt == 5: yield f, wt, i, i + 4, None; i += 4
        elif wt == 2:
            L, i = varint(b, i); yield f, wt, i, i + L, None; i += L
        else: raise ValueError(f'wire type {wt}')
    assert i == hi, 'overrun'

def sub(b, lo, hi):
    d = {}
    for f, wt, s, e, v in walk(b, lo, hi): d.setdefault(f, []).append((wt, s, e, v))
    return d

def rigid_offsets(b, lo, hi):
    """Rigid3d -> {'tx','ty','tz','qx','qy','qz','qw': absolute offset of the 8-byte double (missing = proto3 default 0 / w... )}"""
    o = {}
    d = sub(b, lo, hi)
    for fno, names in ((1, ('tx', 'ty', 'tz')), (2, ('qx', 'qy', 'qz', 'qw'))):
        if fno not in d: continue
        wt, s, e, _ = d[fno][0]; assert wt == 2
        for g, wt2, s2, e2, _ in walk(b, s, e):
            assert wt2 == 1, 'pose field not a double'
            o[names[g - 1]] = s2
    return o

def rd(b, o, k, default=0.0):
    return struct.unpack_from('<d', b, o[k])[0] if k in o else default

def pose3(b, o):
    t = [rd(b, o, 'tx'), rd(b, o, 'ty'), rd(b, o, 'tz')]
    q = [rd(b, o, 'qx'), rd(b, o, 'qy'), rd(b, o, 'qz'), rd(b, o, 'qw')]
    return t, q

def yaw_zyx(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

def p2(b, o):
    t, q = pose3(b, o); return np.array([t[0], t[1], yaw_zyx(q)])

def gunzip(c): return zlib.decompress(c, 15 + 32)

def gzip_like_carto(data, hdr):
    co = zlib.compressobj(1, zlib.DEFLATED, -15, 8, zlib.Z_DEFAULT_STRATEGY)
    return hdr + co.compress(data) + co.flush() + struct.pack('<II', zlib.crc32(data) & 0xffffffff, len(data) & 0xffffffff)

def read_stream(path):
    raw = open(path, 'rb').read()
    assert struct.unpack('<Q', raw[:8])[0] == MAGIC, 'magic'
    i = 8; ch = []
    while i < len(raw):
        L = struct.unpack('<Q', raw[i:i + 8])[0]; ch.append(raw[i + 8:i + 8 + L]); i += 8 + L
    assert i == len(raw)
    return raw, ch

# ---------------------------------------------------------------- 2D rigid
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2]); return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])
def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2]); return np.array([-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2]])

def fit2d(P, Q, r=RYAW):
    """C with C*P ~ Q. returns C (tx, ty, phi), stats"""
    c = P[:, :2].mean(0); qb = Q[:, :2].mean(0)
    pt = P[:, :2] - c; qt = Q[:, :2] - qb
    A = float((pt * qt).sum()); B = float((pt[:, 0] * qt[:, 1] - pt[:, 1] * qt[:, 0]).sum())
    dl = wrap(Q[:, 2] - P[:, 2]); n = len(P)
    phi = float(np.mean(dl)) if r > 0 else math.atan2(B, A)
    for _ in range(30):
        g = 2 * (A * math.sin(phi) - B * math.cos(phi)) + 2 * r * r * float((phi - dl).sum())
        h = 2 * (A * math.cos(phi) + B * math.sin(phi)) + 2 * r * r * n
        st = g / h; phi -= st
        if abs(st) < 1e-13: break
    R = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])
    t = qb - R @ c
    C = np.array([t[0], t[1], phi])
    res = np.array([comp(C, p) - q for p, q in zip(P, Q)]); res[:, 2] = wrap(res[:, 2])
    pe = np.hypot(res[:, 0], res[:, 1])
    spread = math.sqrt(float((pt ** 2).sum(1).mean()))
    sig_phi_pos = 0.01 / math.sqrt(max(1e-12, float((pt ** 2).sum())))   # rad, positions only, 1 cm per coordinate
    disp = comp(C, np.array([c[0], c[1], 0.0]))[:2] - c                   # displacement at the centroid
    return C, dict(n=n, c=c, spread=spread, sig_phi_pos_deg=math.degrees(sig_phi_pos), rms=math.sqrt(float((pe ** 2).mean())), max=float(pe.max()),
                   yaw_rms_deg=math.degrees(math.sqrt(float((res[:, 2] ** 2).mean()))), dx=disp[0], dy=disp[1], dyaw=phi,
                   pre_rms=math.sqrt(float(((P[:, :2] - Q[:, :2]) ** 2).sum(1).mean())), pre_mean=(Q[:, :2] - P[:, :2]).mean(0),
                   res=res)

def apply_left(buf, o, D):
    """left-multiply the Rigid3d at offsets o by 2D rigid D, in place (fixed-width doubles)."""
    t, q = pose3(buf, o)
    c, s = math.cos(D[2]), math.sin(D[2])
    tn = (c * t[0] - s * t[1] + D[0], s * t[0] + c * t[1] + D[1])
    ch, sh = math.cos(D[2] / 2), math.sin(D[2] / 2)
    qx, qy, qz, qw = q
    qn = (ch * qx - sh * qy, ch * qy + sh * qx, ch * qz + sh * qw, ch * qw - sh * qz)
    for k, v in (('tx', tn[0]), ('ty', tn[1]), ('qx', qn[0]), ('qy', qn[1]), ('qz', qn[2]), ('qw', qn[3])):
        if k not in o:
            assert v == 0.0, f'field {k} absent but would become {v}: cannot patch in place'
            continue
        struct.pack_into('<d', buf, o[k], v)

# ---------------------------------------------------------------- load old
def load_graph(dec):
    """pose graph chunk (decompressed) -> nodes {idx: (ts, offsets)}, subs {idx: offsets}, n_constraints"""
    top = sub(dec, 0, len(dec)); assert list(top) == [1]
    _, s0, e0, _ = top[1][0]
    pg = sub(dec, s0, e0)
    ncons = len(pg.get(2, []))
    assert len(pg[4]) == 1, 'one trajectory expected'
    _, s1, e1, _ = pg[4][0]
    tr = sub(dec, s1, e1)
    nodes, subs = {}, {}
    for _, s, e, _ in tr.get(1, []):
        d = sub(dec, s, e)
        idx = d[7][0][3] if 7 in d else 0; ts = d[1][0][3] if 1 in d else 0
        nodes[idx] = (ts, rigid_offsets(dec, d[5][0][1], d[5][0][2]))
    for _, s, e, _ in tr.get(2, []):
        d = sub(dec, s, e)
        idx = d[2][0][3] if 2 in d else 0
        subs[idx] = rigid_offsets(dec, d[1][0][1], d[1][0][2])
    return pg, nodes, subs, ncons

def main():
    L = []
    pr = lambda *a: L.append(' '.join(str(x) for x in a))
    raw, ch = read_stream(OLD)
    sha_old = hashlib.sha256(raw).hexdigest()
    same2 = hashlib.sha256(open(OLD2, 'rb').read()).hexdigest() == sha_old
    dec = [gunzip(c) for c in ch]
    hdrs = {c[:10] for c in ch}; assert len(hdrs) == 1; HDR = ch[0][:10]
    repro = sum(gzip_like_carto(d, HDR) == c for d, c in zip(dec, ch))
    kinds = []
    for k, d in enumerate(dec):
        if k == 0: kinds.append('header'); continue
        f = next(walk(d, 0, len(d)))[0]; kinds.append({1: 'pose_graph', 2: 'options', 3: 'submap', 4: 'node', 5: 'trajectory_data'}.get(f, str(f)))
    PG = kinds.index('pose_graph'); assert kinds.count('pose_graph') == 1
    pg, nodes, subs, ncons = load_graph(dec[PG])
    # submap local poses, node local poses (values only; these chunks are never changed)
    S, Lp = {}, {}
    for k, d in enumerate(dec):
        if kinds[k] == 'submap':
            t = sub(d, 0, len(d)); sm = sub(d, t[3][0][1], t[3][0][2])
            sid = sub(d, sm[1][0][1], sm[1][0][2]); idx = sid[2][0][3] if 2 in sid else 0
            s2 = sub(d, sm[2][0][1], sm[2][0][2])
            S[idx] = p2(d, rigid_offsets(d, s2[1][0][1], s2[1][0][2]))
        elif kinds[k] == 'node':
            t = sub(d, 0, len(d)); nd = sub(d, t[4][0][1], t[4][0][2])
            nid = sub(d, nd[1][0][1], nd[1][0][2]); idx = nid[2][0][3] if 2 in nid else 0
            dd = sub(d, nd[5][0][1], nd[5][0][2])
            Lp[idx] = (dd[1][0][3], p2(d, rigid_offsets(d, dd[7][0][1], dd[7][0][2])))
    G = {i: p2(dec[PG], o) for i, (ts, o) in nodes.items()}
    GS = {i: p2(dec[PG], o) for i, o in subs.items()}
    tsec = {i: ts / 1e7 - 62135596800.0 for i, (ts, o) in nodes.items()}
    assert all(Lp[i][0] == nodes[i][0] for i in nodes), 'node chunk / pose graph timestamps differ'
    # membership from raw INTRA_SUBMAP constraints
    rraw, rch = read_stream(RAW)
    rd0 = None
    for c in rch[1:4]:
        d = gunzip(c)
        if next(walk(d, 0, len(d)))[0] == 1: rd0 = d; break
    rpg, rnodes, rsubs, rncons = load_graph(rd0)
    mem = {}
    ntag = {0: 0, 1: 0}
    for _, s, e, _ in rpg[2]:
        cm = sub(rd0, s, e); tag = cm[5][0][3] if 5 in cm else 0; ntag[tag] += 1
        if tag != 0: continue
        si = sub(rd0, cm[1][0][1], cm[1][0][2]); ni = sub(rd0, cm[2][0][1], cm[2][0][2])
        mem.setdefault(si[2][0][3] if 2 in si else 0, []).append(ni[2][0][3] if 2 in ni else 0)
    mem = {k: sorted(v) for k, v in mem.items()}
    rule = all(mem[k] == list(range(NRD * k, NRD * k + 2 * NRD)) for k in mem) and sorted(mem) == sorted(subs)
    assert all(rnodes[i][0] == nodes[i][0] for i in nodes), 'raw/frozen node timestamps differ'
    # truth
    rows = [json.loads(l) for l in open(PAIRS) if l.strip()]
    tp = np.array([r['t'] for r in rows]); TR = np.array([r['truth'] for r in rows])
    def interp(t):
        i = np.searchsorted(tp, t)
        if i <= 0 or i >= len(tp) or tp[i] - tp[i - 1] > 0.3: return None
        f = (t - tp[i - 1]) / (tp[i] - tp[i - 1]); a, b = TR[i - 1], TR[i]
        return np.array([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), wrap(a[2] + f * wrap(b[2] - a[2]))])
    TRU = {i: interp(tsec[i]) for i in nodes}
    TRU = {i: v for i, v in TRU.items() if v is not None}
    first_sub = {}
    for s in sorted(mem):
        for n in mem[s]: first_sub.setdefault(n, s)

    pr('# pbs_fix.py (mapfix 11-24). Inputs read only. All poses in map = Isaac world frame. cm / deg. correction = truth - map (C applied to the map).')
    pr(f'# old  {OLD}  sha256 {sha_old}  ({len(raw)} B; same bytes as isaac/maps copy: {same2})')
    pr(f'# raw  {RAW}  (membership only)  pairs {PAIRS} ({len(rows)} rows, {tp[0]:.2f}..{tp[-1]:.2f} s)')
    pr(f'# chunks {len(ch)}: ' + ', '.join(f'{k} {kinds.count(k)}' for k in dict.fromkeys(kinds)) + f'; pose_graph = chunk {PG}')
    pr(f'# gzip header {HDR.hex()} on all chunks; recompress (zlib level 1, wbits -15, memLevel 8, same header) reproduces {repro}/{len(ch)} original chunks byte for byte')
    pr(f'# frozen pose graph: {len(nodes)} nodes, {len(subs)} submaps, constraints {ncons}. raw pose graph constraints INTRA {ntag[0]} INTER {ntag[1]}')
    pr(f'# membership (raw INTRA_SUBMAP): submap k = nodes {NRD}k..{NRD}k+{2*NRD-1} for all k: {rule}; nodes in no finished submap: '
       f'{sorted(set(nodes) - set(first_sub))[:1]}..{sorted(set(nodes) - set(first_sub))[-1:]} ({len(set(nodes) - set(first_sub))})')
    pr(f'# truth matched nodes {len(TRU)}/{len(nodes)}; unmatched {sorted(set(nodes) - set(TRU))}')
    pr('# frames: tracking_frame imu_link (configs/cartographer_sim_mapping.lua:41); imu_link = base_link xy (urdf/mobile_robot_gz.urdf.xacro:181-185, '
       'base_footprint->base_link 0 at :148-150); truth /model/r1/pose = base_link root transform (isaac/run_fleet.py:905-907, 749-750, 688)')

    # ---- R
    idx = sorted(TRU)
    P = np.array([G[i] for i in idx]); Q = np.array([TRU[i] for i in idx])
    CR, sR = fit2d(P, Q)
    CR0, sR0 = fit2d(P, Q, r=0.0)
    pr('\n## R: global rigid fit, node global vs truth (all matched nodes)')
    pr(f'C_R tx {CR[0]:+.6f} ty {CR[1]:+.6f} m yaw {math.degrees(CR[2]):+.5f} deg ; at centroid ({sR["c"][0]:+.2f},{sR["c"][1]:+.2f}) dx {100*sR["dx"]:+.2f} dy {100*sR["dy"]:+.2f} cm '
       f'(positions-only fit: dx {100*sR0["dx"]:+.2f} dy {100*sR0["dy"]:+.2f} yaw {math.degrees(CR0[2]):+.4f})')
    pr(f'residual before {100*sR["pre_rms"]:.2f} cm rms -> after {100*sR["rms"]:.2f} rms / {100*sR["max"]:.2f} max ; yaw rms after {sR["yaw_rms_deg"]:.3f} deg')

    # ---- A
    pr('\n## A: per-submap fit  C_s * (G_s S_s^-1 L_n) ~ truth_n   (n = member nodes with truth)')
    pr('# dx dy = shift of the submap content at its node centroid (cm), dyaw (deg); pre = |content pose - truth| rms before C_s;'
       ' rms/max = residual after C_s (content distortion a rigid per-submap fix cannot remove); dyaw0 = positions-only fit')
    pr('sid  nodes   n  centroid(x,y)     spread_m  sig_yaw_pos  dx_cm  dy_cm  dyaw_deg  dyaw0_deg | pre_rms | rms   max   yaw_rms | flag')
    CS = {}; table = []
    for s in sorted(subs):
        Ts = comp(GS[s], inv(S[s]))
        mm = [n for n in mem[s] if n in TRU]
        X = np.array([comp(Ts, Lp[n][1]) for n in mm]); Qs = np.array([TRU[n] for n in mm])
        C, st = fit2d(X, Qs); C0, st0 = fit2d(X, Qs, r=0.0)
        bad = []
        if st['n'] < GUARD_N: bad.append(f'n<{GUARD_N}')
        if st['spread'] < GUARD_SPREAD: bad.append(f'spread<{GUARD_SPREAD}')
        if st['rms'] > GUARD_RMS: bad.append(f'rms>{GUARD_RMS}')
        flag = 'fallback R (' + ','.join(bad) + ')' if bad else 'ok'
        CS[s] = (CR, True) if bad else (C, False)
        table.append((s, C, st))
        pr(f'{s:3d} {mem[s][0]:3d}-{mem[s][-1]:3d} {st["n"]:3d} ({st["c"][0]:+7.2f},{st["c"][1]:+6.2f}) {st["spread"]:7.2f}  {st["sig_phi_pos_deg"]:9.4f}  '
           f'{100*st["dx"]:+6.2f} {100*st["dy"]:+6.2f} {math.degrees(C[2]):+8.4f}  {math.degrees(C0[2]):+8.4f} | {100*st["pre_rms"]:6.2f}  | '
           f'{100*st["rms"]:5.2f} {100*st["max"]:5.2f}  {st["yaw_rms_deg"]:6.3f}  | {flag}')
    dxs = np.array([100 * t[2]['dx'] for t in table]); dys = np.array([100 * t[2]['dy'] for t in table]); dyw = np.array([math.degrees(t[1][2]) for t in table])
    rms = np.array([100 * t[2]['rms'] for t in table])
    pr(f'# over submaps: dx median {np.median(dxs):+.2f} range [{dxs.min():+.2f},{dxs.max():+.2f}] ; dy median {np.median(dys):+.2f} range [{dys.min():+.2f},{dys.max():+.2f}] ;'
       f' dyaw median {np.median(dyw):+.4f} range [{dyw.min():+.4f},{dyw.max():+.4f}] deg ; residual rms median {np.median(rms):.2f} max {rms.max():.2f} cm')
    pr(f'# fallbacks: {[s for s in CS if CS[s][1]] or "none"}')
    # raw pose graph constraint residuals per submap (why a submap global pose disagrees with its own nodes)
    pr('\n## raw mapping pose graph: constraint residual |G_s * relative_pose - G_node| (positions, cm) per submap; INTER = loop-closure matches')
    pr('sid | INTRA n  median(dx,dy)    | INTER n  <5cm  >50cm  median(dx,dy)')
    RG = {i: p2(rd0, o) for i, (ts, o) in rnodes.items()}; RGS = {i: p2(rd0, o) for i, o in rsubs.items()}
    cres = {}
    for _, s_, e_, _ in rpg[2]:
        cm = sub(rd0, s_, e_); tag = cm[5][0][3] if 5 in cm else 0
        si = sub(rd0, cm[1][0][1], cm[1][0][2]); ni = sub(rd0, cm[2][0][1], cm[2][0][2])
        si = si[2][0][3] if 2 in si else 0; ni = ni[2][0][3] if 2 in ni else 0
        r = p2(rd0, rigid_offsets(rd0, cm[3][0][1], cm[3][0][2]))
        pz = comp(RGS[si], r); cres.setdefault((si, tag), []).append((100 * (pz[0] - RG[ni][0]), 100 * (pz[1] - RG[ni][1])))
    for s in sorted(subs):
        a = np.array(cres[(s, 0)]); b = np.array(cres.get((s, 1), np.zeros((0, 2))))
        hb = np.hypot(b[:, 0], b[:, 1]) if len(b) else np.zeros(0)
        pr(f'{s:3d} | {len(a):3d}  ({np.median(a[:,0]):+7.2f},{np.median(a[:,1]):+6.2f}) | {len(b):3d}  {int((hb<5).sum()):4d} {int((hb>50).sum()):5d}  '
           + (f'({np.median(b[:,0]):+7.2f},{np.median(b[:,1]):+6.2f})' if len(b) else '-'))
    pr('# (raw frame = carto_map; the frozen file is this graph times T. A submap with a large INTRA median is placed away from its own scans.)')
    # residual by place (A content residual after C_s, pooled over submaps; one node appears in up to 2 submaps)
    pr('\n## A residual (content pose after C_s - truth) by place, pooled over (submap, node) pairs: median ex ey cm, rms cm')
    RES = []
    for s, C, st in table:
        mm = [n for n in mem[s] if n in TRU]
        for n, r in zip(mm, st['res']): RES.append((s, n, TRU[n][0], TRU[n][1], r[0], r[1], r[2]))
    RES = np.array(RES)
    def place(lab, m):
        if m.sum() == 0: pr(f'{lab:22s} n0'); return
        r = RES[m]; pr(f'{lab:22s} n{int(m.sum()):4d} ex {100*np.median(r[:,4]):+.2f} ey {100*np.median(r[:,5]):+.2f}  rms {100*math.sqrt(float((r[:,4]**2+r[:,5]**2).mean())):.2f}  yaw {math.degrees(np.median(r[:,6])):+.3f}')
    X_, Y_ = RES[:, 2], RES[:, 3]
    for lab, yc in (('H1 y~4', 4.0), ('H2 y~0', 0.0), ('H3 y~-4', -4.0)):
        place(lab, np.abs(Y_ - yc) < 0.3)
    for lab, xc in (('V1 x~-18', -18), ('V2 x~-13', -13), ('V3 x~-8', -8), ('V4 x~-3', -3)):
        place(lab, (np.abs(X_ - xc) < 0.3) & (np.abs(Y_) < 3.7))

    # ---- timing check (does node time match truth time?)
    E = []
    for i in idx:
        a, b = interp(tsec[i] - 0.1), interp(tsec[i] + 0.1)
        if a is None or b is None: continue
        v = (b[:2] - a[:2]) / 0.2; E.append((*v, *(G[i][:2] - TRU[i][:2])))
    E = np.array(E); sp = np.hypot(E[:, 0], E[:, 1]); mv = sp > 0.2
    al = (E[:, 0] * E[:, 2] + E[:, 1] * E[:, 3]) / np.maximum(sp, 1e-9)
    pr('\n## timing check (old node global - truth, moving nodes, along-track cm). A time offset dt gives the same sign for opposite directions.')
    ln = []
    for lab, m in (('+x', mv & (E[:, 0] > 0.2)), ('-x', mv & (E[:, 0] < -0.2)), ('+y', mv & (E[:, 1] > 0.2)), ('-y', mv & (E[:, 1] < -0.2))):
        ln.append(np.median(100 * al[m])); pr(f'{lab} n{int(m.sum()):4d} along median {ln[-1]:+.2f}')
    pr(f'# half-sum (time part) x {(ln[0]+ln[1])/2:+.2f} y {(ln[2]+ln[3])/2:+.2f} cm -> |dt| ~ {max(abs(ln[0]+ln[1]), abs(ln[2]+ln[3]))/2/100/0.4*1e3:.1f} ms at 0.4 m/s (signs differ: no clear offset)')

    # ---- write candidates
    corr = {}
    for name in ('R', 'A'):
        buf = bytearray(dec[PG])
        Dn, Ds = {}, {}
        for s in subs: Ds[s] = CR if name == 'R' else CS[s][0]
        for i in nodes:
            if name == 'R': Dn[i] = CR
            elif i in TRU: Dn[i] = comp(TRU[i], inv(G[i]))
            else: Dn[i] = CS[first_sub[i]][0]
        for s, o in subs.items(): apply_left(buf, o, Ds[s])
        for i, (ts, o) in nodes.items(): apply_left(buf, o, Dn[i])
        buf = bytes(buf); assert len(buf) == len(dec[PG])
        newc = gzip_like_carto(buf, HDR)
        assert gunzip(newc) == buf
        out = bytearray(raw[:8])
        for k, c in enumerate(ch):
            cc = newc if k == PG else c
            out += struct.pack('<Q', len(cc)) + cc
        fn = os.path.join(OUT, f'net_grid34_carto_fix{name}.bag.pbstream')
        open(fn, 'wb').write(bytes(out))
        corr[name] = {'submaps': {str(s): list(map(float, Ds[s])) for s in subs},
                      'nodes_truth': name == 'A', 'C_R': list(map(float, CR)),
                      'fallback': [s for s in CS if CS[s][1]] if name == 'A' else [],
                      'pose_graph_chunk': PG, 'size': len(out), 'sha256': hashlib.sha256(bytes(out)).hexdigest()}
        pr(f'\n# wrote {fn}: {len(out)} B (old {len(raw)}), pose_graph gzip {len(ch[PG])} -> {len(newc)} B, sha256 {corr[name]["sha256"]}')
    json.dump({'old_sha256': sha_old, 'RYAW_m': RYAW, 'members': {str(k): [v[0], v[-1]] for k, v in mem.items()}, **corr},
              open(os.path.join(OUT, 'pbs_fix_corr.json'), 'w'), indent=1)
    open(os.path.join(OUT, 'pbs_fix.txt'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))

if __name__ == '__main__':
    main()
