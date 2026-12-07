#!/usr/bin/env python3
"""롱런 감시: 충돌 의심(중심거리 < contact_m)과 잼(전원 정지 또는 완주 없음)을 poses.log/relay.log 에서 계속 본다.
  python3 longrun_watch.py <폴더> [--contact-m 0.73] [--still-sec 180] [--no-ok-sec 300] [--period 5]
경고는 <폴더>/watch.log 에 쓴다. 종료 시(SIGTERM) 요약을 남긴다.
"""
import argparse, collections, glob, math, os, re, signal, time

ANSI = re.compile(r'\x1b\[[0-9;]*m')
DIED_RE = re.compile(r'\[ERROR\] \[([A-Za-z0-9_]+)-(\d+)\]: process has died \[pid \d+, exit code (-?\d+)')   # [11-05] pf_gate 와 같은 형식


def sod(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)

def _body_w(d):
    """[O45 12-07] ab_compare.body_w 와 같은 규칙 (이 도구는 판 중에 혼자 돈다 — import 없이): RUN_INFO body_half 의 두 배, 없으면 0.63."""
    try:
        for line in open(os.path.join(d, 'RUN_INFO'), errors='replace'):
            m = re.match(r'body_half=([0-9.]+)\s*$', line.strip())
            if m:
                return 2 * float(m.group(1))
    except OSError:
        pass
    return 0.63


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('folder')
    ap.add_argument('--contact-m', type=float, default=None, help='빈값 = 판 몸체 폭 + 0.10 (RUN_INFO body_half, 없으면 0.73) [O45]'); ap.add_argument('--still-sec', type=float, default=180)
    ap.add_argument('--no-ok-sec', type=float, default=420); ap.add_argument('--period', type=float, default=5)
    ap.add_argument('--robot-still-sec', type=float, default=420,
                    help='로봇 하나가 이 시간 이상 0.3 m 안에 머물면 개별 잼 (fleet_decision 최대 대기 150 s + 무진전 보고 300 s 보다 크게, 사용자 09-20)')
    a = ap.parse_args()
    auto_contact = a.contact_m is None   # [O45 12-07] 빈값 = 판 몸체 폭 + 0.10. 감시는 launch_multi 가 RUN_INFO body_half 줄을 쓰기 전에
    if auto_contact:                     #   뜨므로 (12-07 gz 판: 0.73 으로 떴다) 점검마다 다시 읽는다 (판 첫 몇 초만 0.73)
        a.contact_m = round(_body_w(a.folder) + 0.10, 4)
    out = open(os.path.join(a.folder, 'watch.log'), 'a', buffering=1)
    def log(msg):
        out.write(time.strftime('[%H:%M:%S] ') + msg + '\n')
    stats = {'contact': 0, 'contact_min': 9e9, 'jam_still': 0, 'jam_no_ok': 0, 'jam_robot': 0, 'node_dead': 0, 'node_events': 0, 'checks': 0}
    anchor = {}; robot_jam = set()
    node_dead = set(); node_off = {}; tb_pending = set()
    last_pose = {}; last_seen = {}; still_since = {}; contact_active = set(); jam_still_active = False; jam_ok_active = False
    last_ok_t = time.time(); relay_pos = 0
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('v', True))
    poses_path = os.path.join(a.folder, 'poses.log'); relay_path = os.path.join(a.folder, 'relay.log')
    pos_off = 0
    log('감시 시작 contact<%.2f m, 전원정지>%.0f s, 완주없음>%.0f s' % (a.contact_m, a.still_sec, a.no_ok_sec))
    while not stop['v']:
        now = time.time(); stats['checks'] += 1
        try:
            with open(poses_path) as f:
                f.seek(pos_off); chunk = f.read(); pos_off = f.tell()
            for line in chunk.splitlines():
                p = line.split()
                if len(p) < 4: continue
                r, x, y = p[1], float(p[2]), float(p[3])
                if r in last_pose and math.hypot(x - last_pose[r][0], y - last_pose[r][1]) > 0.05:
                    still_since[r] = now
                still_since.setdefault(r, now)
                last_pose[r] = (x, y); last_seen[r] = now
        except FileNotFoundError:
            pass
        # 충돌 의심
        if auto_contact:   # [O45]
            _c = round(_body_w(a.folder) + 0.10, 4)
            if _c != a.contact_m:
                log('contact 기준 %.2f → %.2f m (RUN_INFO body_half)' % (a.contact_m, _c)); a.contact_m = _c
        names = sorted(last_pose)
        # gz 폴링이 부하로 5 s 씩 막히면 한 로봇만 오래된 표본이 남는다 (S15 17:24 오경보: r2 30 s 묵은 위치 vs r3 새 위치 = 0.31 m).
        fresh = [r for r in names if now - last_seen.get(r, 0) < 3.0]
        for i in range(len(fresh)):
            for j in range(i + 1, len(fresh)):
                pa, pb = last_pose[fresh[i]], last_pose[fresh[j]]
                d = math.hypot(pa[0] - pb[0], pa[1] - pb[1]); key = (fresh[i], fresh[j])
                if d < a.contact_m:
                    stats['contact_min'] = min(stats['contact_min'], d)
                    if key not in contact_active:
                        contact_active.add(key); stats['contact'] += 1
                        log(f'!! 충돌 의심 {key[0]}-{key[1]} 중심거리 {d:.2f} m @({pa[0]:.1f},{pa[1]:.1f})')
                elif key in contact_active:
                    contact_active.discard(key); log(f'   해제 {key[0]}-{key[1]} ({d:.2f} m)')
        # 잼: 전원 정지
        if names and all(now - still_since.get(r, now) > a.still_sec for r in names):
            if not jam_still_active:
                jam_still_active = True; stats['jam_still'] += 1
                log('!! 잼 의심: 전원 %.0f s 이상 정지 ' % a.still_sec + ' '.join(f'{r}({last_pose[r][0]:.1f},{last_pose[r][1]:.1f})' for r in names))
        elif jam_still_active:
            jam_still_active = False; log('   전원 정지 해제')
        # 잼: 로봇 하나가 한 자리(0.3 m) 에 오래 머묾 — 다른 로봇이 완주해도 잡는다
        for r in names:
            x, y = last_pose[r]
            ax, ay, at0 = anchor.get(r, (x, y, now))
            if math.hypot(x - ax, y - ay) > 0.3:
                anchor[r] = (x, y, now)
                if r in robot_jam: robot_jam.discard(r); log(f'   {r} 무진전 해제')
            else:
                anchor.setdefault(r, (x, y, now))
                if now - at0 > a.robot_still_sec and r not in robot_jam:
                    robot_jam.add(r); stats['jam_robot'] += 1
                    log(f'!! 개별 잼 의심: {r} 가 ({x:.1f},{y:.1f}) 에서 {a.robot_still_sec:.0f} s 이상 무진전')
        # 잼: 완주 없음
        try:
            with open(relay_path, errors='replace') as f:
                f.seek(relay_pos); chunk = f.read(); relay_pos = f.tell()
            if '[OK]' in chunk:
                last_ok_t = now
        except FileNotFoundError:
            pass
        if now - last_ok_t > a.no_ok_sec:
            if not jam_ok_active:
                jam_ok_active = True; stats['jam_no_ok'] += 1
                log('!! 잼 의심: %.0f s 동안 어떤 로봇도 완주 없음' % a.no_ok_sec)
        elif jam_ok_active:
            jam_ok_active = False; log('   완주 재개')
        # [09-20 23:20] **노드 사망 감시**. 정책 노드가 도중에 죽으면 그 로봇은 조정 없이 달린다 —
        # 그걸 모르고 판을 비교하면 "정책이 빠진 로봇"이 섞인 결과를 정책 차이로 읽게 된다 (실제로 8판 전부 그랬다).
        # [11-05 롱런] C++ 노드 사망 (launch '[ERROR] [<node>-<k>]: process has died [pid …, exit code C') 도 센다 — 예전에는
        #   Python Traceback 만 봐서 path_validator SIGSEGV 같은 것이 경보 없이 지나갔다. 한 로봇에서 첫 사망 뒤에도 계속 읽는다
        #   (예전: 첫 사망에서 그 파일을 그만 읽음). 'node_dead' 요약 수는 예전처럼 **사망이 난 로봇 대수**, 사건 수는 따로.
        #   같은 프로세스의 Traceback 다음 'process has died' 는 한 사건으로 친다 (이중 계산 방지). 감시는 판 정리 전에 끝나므로
        #   (stop_ab.sh 가 watch 를 먼저 끈다) 정리 때의 신호 종료는 보통 여기 안 잡힌다.
        for f in sorted(glob.glob(os.path.join(a.folder, 'r[0-9].log')) + glob.glob(os.path.join(a.folder, 'r[0-9][0-9].log'))):
            off = node_off.get(f, 0)
            try:
                with open(f, 'rb') as fh:
                    fh.seek(off); raw = fh.read()
            except FileNotFoundError:
                continue
            # [11-05 fix] 마지막 줄바꿈까지만 읽은 것으로 친다 — 쓰다 만 줄 (두 번에 나눠 쓰인 'process has died') 은 다음 점검에서 온전히 읽는다
            cut = raw.rfind(b'\n') + 1
            node_off[f] = off + cut
            chunk = raw[:cut].decode('utf-8', errors='replace')
            rob = os.path.basename(f)[:-4]
            for line in chunk.splitlines():
                if 'Traceback' not in line and 'process has died' not in line:
                    continue
                line = ANSI.sub('', line)
                m = re.match(r'\[([a-z_]+)-(\d+)\] Traceback \(most recent call last\)', line)
                if m:
                    key = (f, f'{m.group(1)}-{m.group(2)}')
                    tb_pending.add(key); stats['node_events'] += 1
                    if f not in node_dead:
                        node_dead.add(f); stats['node_dead'] += 1
                    log(f'!! 노드 사망: {rob} 의 {m.group(1)} 가 예외로 종료 — 이 판은 정책 비교에 쓰면 안 된다')
                    continue
                m = DIED_RE.search(line)
                if m:
                    key = (f, f'{m.group(1)}-{m.group(2)}')
                    if key in tb_pending:          # 방금 Traceback 으로 센 그 프로세스의 종료 줄
                        tb_pending.discard(key)
                        log(f'   ({rob} {m.group(1)} exit code {m.group(3)} — 위 Traceback 과 같은 사건)')
                        continue
                    stats['node_events'] += 1
                    if f not in node_dead:
                        node_dead.add(f); stats['node_dead'] += 1
                    log(f'!! 노드 사망: {rob} 의 {m.group(1)} 가 종료 (process has died, exit code {m.group(3)}) '
                        f'— respawn 되더라도 그 사이 그 로봇은 그 노드 없이 돌았다')
        time.sleep(a.period)
    log('요약: 충돌 의심 %d회 (최소 %.2f m), 전원정지 잼 %d회, 개별 잼 %d회, 완주없음 잼 %d회, **노드 사망 %d대** (사건 %d), 점검 %d회' % (
        stats['contact'], stats['contact_min'] if stats['contact'] else 0.0, stats['jam_still'], stats['jam_robot'], stats['jam_no_ok'], stats['node_dead'],
        stats['node_events'], stats['checks']))

if __name__ == '__main__':
    main()
