"""[N12 12-07] cmd_watchdog 판정 (ROS 없이)."""
import pytest
from amr_sim_bridge.cmd_watchdog import WatchdogLogic


def test_no_input_no_zero():
    w = WatchdogLogic(1.0)
    assert w.on_tick(100.0) == (False, False)


def test_trip_after_timeout_and_recover():
    w = WatchdogLogic(1.0)
    w.on_input(10.0)
    assert w.on_tick(10.5) == (False, False)
    assert w.on_tick(11.0) == (False, False)        # 정확히 1.0 s 는 아직 아님 (> timeout)
    assert w.on_tick(11.05) == (True, True)         # 막 걸림
    assert w.on_tick(11.5) == (True, False)         # 계속 걸려 있음
    assert w.on_input(11.6) is True                 # 다시 옴 → 풂
    assert w.on_tick(12.0) == (False, False)
    assert w.on_tick(12.7) == (True, True)          # 다시 걸림


def test_bad_timeout():
    with pytest.raises(ValueError):
        WatchdogLogic(0)
