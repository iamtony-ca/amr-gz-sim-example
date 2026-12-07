"""[11-02 SAFE0] 현장 SICK Flexi Soft + nanoScan3 ×2 + roboteq 게이팅의 sim 흉내 — 순수 로직 (ROS 없음, pytest 대상).

근거: Safety Designer 보고서 (2026-11-02, Flexi 0x66D36110 / front 0x3CD17C92 / rear 0x6FC21FE8)
      → scripts/verify/safety_fields/SAFETY_FIELDS_1102.md
  - 2.3.1.6.3 Safety scanner Field  : 게이트웨이 Narrow/Trans/Docking + MOC1 속도 ID·방향 → 스캐너 입력 B,C,D,E
  - 3.5.8 / 4.5.8 Monitoring cases  : case = 1 + 8B + 4C + 2D + E, case → (protective, warning) 필드
  - 2.3.1.6.2 STO & Status check    : Driving STO = Off-delay 3000 ms (Reset enable ∧ front OSSD ∧ rear OSSD)
  - 2.3.4.1.7 MOC1 Speed Monitor    : 평균 바퀴 속도, ID 1 ≤ 0.1, 2 ≤ 0.55, 3 > 0.55 m/s, 정지 0.1 m/s
  - 2.3.3 GENT 데이터셋              : 출력 바이트 0 bit0 Narrow, bit1 Nanoscan Restart, bit2 Trans,
                                       bit3 Teaching, bit4 Trans Left (로직 미사용), bit5 Docking
  - roboteq driver_dev.cpp cmdvel_callback : protective (어느 스캐너든) → 두 바퀴 0,
                                             warning → 빠른 바퀴 0.20 m/s, 다른 바퀴 같은 비율
흉내 내지 않는 것 (SAFETY_FIELDS_1102.md / 이 노드 README 참고):
  물체 분해능 70 mm, 입력 지연 20 ms, case 전환 직후 30 ms, 스캐너 응답 60+10 ms (sim 은 스캔 주기 단위),
  Reset 블록의 재시작 버튼 (EMS·bumper 해제 즉시 enable), Speed Cross Check 오류의 영향.
"""
import json
import math

import numpy as np

# ---- 게이트웨이 출력 바이트 0 (ROS → PLC) ----
BIT_NARROW = 0
BIT_LIDAR_RESTART = 1
BIT_TRANS = 2
BIT_TEACHING = 3
BIT_TRANS_LEFT = 4
BIT_DOCKING = 5

# ---- safety_plc_node set_area 입력 → 비트 동작 (현장 코드 그대로, 이상한 대응까지) ----
#   0 SetNarrowArea, 1 ClearNarrowArea, 2 SetTransLeftArea(bit4: PLC 로직 미연결),
#   3 SetTransRightArea(bit2 = Trans!), 4 ClearTransArea(bit2,bit4 끔), 5 RestartLidar, 6 ClearRestartLidar
SET_AREA_ACTIONS = {
    0: [(BIT_NARROW, True)],
    1: [(BIT_NARROW, False)],
    2: [(BIT_TRANS_LEFT, True)],
    3: [(BIT_TRANS, True)],
    4: [(BIT_TRANS, False), (BIT_TRANS_LEFT, False)],
    5: [(BIT_LIDAR_RESTART, True)],
    6: [(BIT_LIDAR_RESTART, False)],
}
# safety_plc_node 의 verify 마스크 (B2, C2, D2, E2) — set_area 0/1 만 확인한다
VERIFY_MASK = {0: (1, 1, 1, 0), 1: (0, 0, 0, 1)}


def speed_status_id(v, standstill=0.1, mid=0.55):
    """MOC1 Speed Monitor V2: 평균 바퀴 속도 |v| → ID 1/2/3."""
    a = abs(v)
    if a <= standstill:
        return 1
    if a <= mid:
        return 2
    return 3


def scanner_inputs(narrow, docking, trans, direction, speed_id):
    """보고서 2.3.1.6.3 의 FB 들을 그대로 옮긴 것. 반환 (B, C, D, E) — 각 입력의 '쌍 2' (B2 등) 값."""
    o1 = bool(speed_id & 1)          # UInt8 to Bool Output 1
    o2 = bool(speed_id & 2)          # Output 2
    o3 = bool(speed_id & 4)          # Output 3
    x0 = narrow != docking           # XOR 0
    not4 = not (narrow and docking)  # AND 4 → NOT 4
    b = trans or (x0 or direction)                       # OR 7 → OR 0
    c = trans or (x0 or o3)                              # OR 8 → OR 1
    and5 = docking and not4
    xor1 = x0 != and5
    and7 = (not docking) and o2                          # AND 7 (입력 1 반전)
    d = trans or (xor1 or and7)                          # OR 9 → OR 2
    and6 = not4 and narrow
    xor2 = x0 != and6
    and0 = (not narrow) and o1                           # AND 0 (입력 1 반전)
    e = trans or (xor2 or and0)                          # OR 11 → OR 4
    return b, c, d, e


def case_number(b, c, d, e):
    return 1 + 8 * int(b) + 4 * int(c) + 2 * int(d) + int(e)


class OffDelay:
    """Flexi Soft Off-delay timer: 입력 상승은 즉시, 하강은 delay 뒤 출력."""

    def __init__(self, delay_s, initial=False):
        self.delay = delay_s
        self.out = initial
        self._fall_t = None

    def update(self, inp, t):
        if inp:
            self.out = True
            self._fall_t = None
        elif self.out:
            if self._fall_t is None:
                self._fall_t = t
            if t - self._fall_t >= self.delay:
                self.out = False
        return self.out


class ScannerFields:
    """한 스캐너의 16 필드 (스캐너 좌표계 빔 각도별 거리) 와 case → 필드 표."""

    def __init__(self, entry):
        self.name = entry['device_name']
        self.a0 = float(entry['start_angle'])
        self.da = float(entry['angular_resolution'])
        self.n = int(entry['beams'])
        self.fields = {}
        for f in entry['fields']:
            self.fields[int(f['index'])] = (bool(f['protective']), np.asarray(f['ranges_mm'], float) / 1000.0)
        self.cases = {int(k): [int(i) for i in v] for k, v in entry['cases'].items()}

    def fields_for_case(self, case):
        prot = warn = None
        for i in self.cases.get(case, []):
            is_prot, rng = self.fields[i]
            if is_prot:
                prot = i
            else:
                warn = i
        return prot, warn

    def intrusions(self, field_idx, angles, ranges, range_min=0.0):
        """스캔 점 (각도 rad, 거리 m) 중 필드 안에 든 점 개수. 0 거리 빔 (감시 안 함) 은 제외."""
        if field_idx is None:
            return 0
        rng = self.fields[field_idx][1]
        idx = np.rint((angles - self.a0) / self.da).astype(int)
        ok = (idx >= 0) & (idx < self.n) & np.isfinite(ranges) & (ranges >= range_min)
        idx = np.where(ok, idx, 0)
        lim = rng[idx]
        hit = ok & (lim > 0.0) & (ranges <= lim)
        return int(np.count_nonzero(hit))


class ScannerState:
    """multiple sampling: 연속 n 스캔 침범이면 끊김, 침범 없는 스캔 1 번이면 복귀."""

    def __init__(self, samples=2):
        self.samples = samples
        self.prot_cnt = 0
        self.warn_cnt = 0
        self.prot_free = True
        self.warn_free = True

    def update(self, prot_hits, warn_hits, min_points=1):
        self.prot_cnt = self.prot_cnt + 1 if prot_hits >= min_points else 0
        self.warn_cnt = self.warn_cnt + 1 if warn_hits >= min_points else 0
        self.prot_free = self.prot_cnt < self.samples
        self.warn_free = self.warn_cnt < self.samples


def gate_wheels(v, w, track, prot_active, warn_active, warn_speed=0.20):
    """roboteq driver_dev.cpp cmdvel_callback 과 같은 계산. 반환 (v, w)."""
    right = v + track * w / 2.0
    left = v - track * w / 2.0
    if prot_active:
        left = right = 0.0
    elif warn_active:
        if abs(left) >= abs(right):
            tmp = abs(left)
            if tmp > warn_speed:
                left = math.copysign(warn_speed, left)
                right = right * warn_speed / tmp
        else:
            tmp = abs(right)
            if tmp > warn_speed:
                right = math.copysign(warn_speed, right)
                left = left * warn_speed / tmp
    return (right + left) / 2.0, (right - left) / track


class PlcLogic:
    """Flexi Soft CPU 로직 + MOC1 + 게이트웨이 상태. step() 을 주기적으로 부른다."""

    def __init__(self, sto_delay=3.0, es_delay=3.0, standstill=0.1, mid=0.55, dir_eps=0.005):
        self.bits = {b: False for b in range(8)}
        self.standstill = standstill
        self.mid = mid
        self.dir_eps = dir_eps
        self.ems_front = True
        self.ems_rear = True
        self.bumper = True
        self.sto_timer = OffDelay(sto_delay, initial=False)
        self.es_timer = OffDelay(es_delay, initial=False)
        # 상태
        self.v = 0.0
        self.speed_id = 1
        self.direction = False
        self.inputs = (False, False, False, True)
        self.case = 2
        self.sto = False
        self.es = False
        self.reset_enable = True

    def set_area(self, code):
        for bit, val in SET_AREA_ACTIONS.get(int(code), []):
            self.bits[bit] = val
        return code in SET_AREA_ACTIONS

    def update_motion(self, v):
        self.v = v
        self.speed_id = speed_status_id(v, self.standstill, self.mid)
        self.direction = v > self.dir_eps

    def select_case(self):
        self.inputs = scanner_inputs(self.bits[BIT_NARROW], self.bits[BIT_DOCKING],
                                     self.bits[BIT_TRANS], self.direction, self.speed_id)
        self.case = case_number(*self.inputs)
        return self.case

    def step(self, t, front_prot_free, rear_prot_free):
        self.reset_enable = self.ems_front and self.ems_rear and self.bumper
        self.es = self.es_timer.update(self.reset_enable, t)
        self.sto = self.sto_timer.update(self.reset_enable and front_prot_free and rear_prot_free, t)
        return self.sto

    def range_bits(self):
        """ROS range1..8 = B1,B2,C1,C2,D1,D2,E1,E2 (쌍 1 = NOT)."""
        out = []
        for x in self.inputs:
            out += [not x, bool(x)]
        return out

    def verify(self, code):
        m = VERIFY_MASK.get(int(code))
        if m is None:
            return True
        return tuple(int(x) for x in self.inputs) == m


def load_fields(path):
    with open(path) as f:
        d = json.load(f)
    return {k: ScannerFields(v) for k, v in d['scanners'].items()}, d.get('source', {})
