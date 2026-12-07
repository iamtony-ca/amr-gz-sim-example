"""[11-02 SAFE0] safety_plc_emu_core 단위 시험.  실행: python3 -m pytest -q test_safety_plc_emu.py"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import safety_plc_emu_core as C  # noqa: E402

CFG = os.path.join(PKG, 'config', 'safety_plc', 'nanoscan3_fields_1102.json')
# 현장 TF (tf2_echo, 11-02)
TF = {'front': ((0.218, -0.218), -math.pi / 4), 'rear': ((-0.218, 0.218), 3 * math.pi / 4)}


def to_scanner(name, x, y):
    """base_link 점 → 스캐너 좌표 (roll 180°: 스캐너 각 θ 는 base 방향 φ = yaw − θ)."""
    (tx, ty), yaw = TF[name]
    dx, dy = x - tx, y - ty
    r = math.hypot(dx, dy)
    phi = math.atan2(dy, dx)
    th = math.atan2(math.sin(yaw - phi), math.cos(yaw - phi))
    return th, r


@pytest.fixture(scope='module')
def fields():
    sc, _ = C.load_fields(CFG)
    return sc


# ---- case 선택 (보고서 3.5.8 표 + 2.3.1.6.3 로직) ----
@pytest.mark.parametrize('narrow,dock,trans,dirn,sid,case', [
    (0, 0, 0, 0, 1, 2),    # 정지 (도킹 정차 실측 case 2)
    (0, 0, 0, 1, 1, 10),   # 전진 방향 정지
    (0, 0, 0, 1, 2, 11),
    (0, 0, 0, 1, 3, 12),
    (0, 0, 0, 0, 2, 3),    # 후진
    (0, 0, 0, 0, 3, 4),
    (0, 0, 0, 0, 0, 1),    # 속도 ID 0 → Default1
    (0, 0, 0, 1, 0, 9),
    (1, 0, 0, 0, 1, 15),   # Narrow — 속도·방향 무관
    (1, 0, 0, 1, 3, 15),
    (0, 1, 0, 0, 1, 14),   # Docking
    (0, 1, 0, 1, 3, 14),
    (0, 0, 1, 0, 1, 16),   # Trans 우선
    (1, 1, 1, 1, 2, 16),
    (1, 1, 0, 0, 1, 1),    # Narrow+Docking 동시 → 방향만 남음
    (1, 1, 0, 1, 2, 9),
])
def test_case_table(narrow, dock, trans, dirn, sid, case):
    assert C.case_number(*C.scanner_inputs(bool(narrow), bool(dock), bool(trans), bool(dirn), sid)) == case


def test_idle_range_bits_match_field_capture():
    """plc_status_idle.txt (도킹 정차): range1..8 = T F T F T F F T."""
    p = C.PlcLogic()
    p.update_motion(0.0)
    p.select_case()
    assert p.case == 2
    assert p.range_bits() == [True, False, True, False, True, False, False, True]


def test_speed_ids():
    assert [C.speed_status_id(v) for v in (0.0, 0.1, 0.11, 0.55, 0.56, -0.3)] == [1, 1, 2, 2, 3, 2]


def test_set_area_mapping_and_verify():
    p = C.PlcLogic()
    p.update_motion(0.0)
    p.set_area(0)
    p.select_case()
    assert p.case == 15 and p.verify(0)
    p.set_area(1)
    p.update_motion(0.3)            # 전진 중 복원 → 현장처럼 verify 거짓 실패
    p.select_case()
    assert p.case == 11 and not p.verify(1)
    p.update_motion(0.0)
    p.select_case()
    assert p.case == 2 and p.verify(1)
    p.set_area(2)                   # Trans Left: 로직 미연결
    p.select_case()
    assert p.case == 2
    p.set_area(3)                   # CLEAR_TRANS(3) → SetTransRight = Trans 켜짐
    p.select_case()
    assert p.case == 16
    p.set_area(4)
    p.select_case()
    assert p.case == 2


def test_off_delay_sto():
    p = C.PlcLogic()
    assert p.step(0.0, True, True) is True
    assert p.step(1.0, False, True) is True     # 끊긴 직후는 3 s 유지
    assert p.step(3.9, False, True) is True
    assert p.step(4.0, False, True) is False
    assert p.step(4.1, True, True) is True      # 복귀는 즉시


def test_multiple_sampling():
    s = C.ScannerState(samples=2)
    s.update(1, 0)
    assert s.prot_free
    s.update(1, 0)
    assert not s.prot_free
    s.update(0, 0)
    assert s.prot_free


def test_gate_wheels():
    assert C.gate_wheels(0.5, 0.0, 0.526, True, False) == (0.0, 0.0)
    v, w = C.gate_wheels(0.5, 0.0, 0.526, False, True)
    assert v == pytest.approx(0.2) and w == pytest.approx(0.0)
    v, w = C.gate_wheels(0.4, 0.4, 0.526, False, True)   # 빠른 바퀴 0.2, 다른 바퀴 같은 비율
    r0, l0 = 0.4 + 0.526 * 0.2, 0.4 - 0.526 * 0.2
    assert (v + 0.526 * w / 2) == pytest.approx(0.2)
    assert (v - 0.526 * w / 2) == pytest.approx(l0 * 0.2 / r0)
    assert C.gate_wheels(0.1, 0.1, 0.526, False, True) == pytest.approx((0.1, 0.1))


def test_field_lookup(fields):
    f = fields['front']
    p2, w2 = f.fields_for_case(2)
    p15, w15 = f.fields_for_case(15)
    assert (p2, w2, p15, w15) == (1, 2, 7, 8)
    th, r = to_scanner('front', 0.50, 0.0)          # 몸체 앞 18.5 cm
    a, rr = np.array([th]), np.array([r])
    assert f.intrusions(p2, a, rr) == 1             # 정상 앞 30.7–35 cm 안
    assert f.intrusions(p15, a, rr) == 0            # Narrow 앞 3 cm 밖
    th, r = to_scanner('front', 0.0, -0.335)        # 몸체 오른쪽 2.0 cm
    a, rr = np.array([th]), np.array([r])
    assert f.intrusions(p2, a, rr) == 1             # 정상 옆 2.3–3.4 cm 안
    assert f.intrusions(p15, a, rr) == 0            # Narrow 옆 0.9–1.9 cm 밖
    th, r = to_scanner('front', 0.0, -0.320)        # 0.5 cm
    assert f.intrusions(p15, np.array([th]), np.array([r])) == 1
    th, r = to_scanner('rear', -0.34, 0.0)          # 몸체 뒤 2.5 cm: rear 정상(case 2) 2.9–5.1 안
    rp, _ = fields['rear'].fields_for_case(2)
    assert fields['rear'].intrusions(rp, np.array([th]), np.array([r])) == 1
    th, r = to_scanner('rear', -0.40, 0.0)          # 8.5 cm: 밖
    assert fields['rear'].intrusions(rp, np.array([th]), np.array([r])) == 0
