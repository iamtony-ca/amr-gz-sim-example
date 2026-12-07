# amr_sim_bridge (sim 전용, S4 11-18 에 SR 로)

- 출처: `isaac_fleet_ws/src/prev_sim_adopted/amr_sim_bridge/` (11-05 채택본) 를 **바이트 그대로** 옮겼다 (`diff -r` 0). 그 뒤 SR 에서 바꾼 것 (12-07): `sim_monitor.py` collision_stop STOP 길이 (O29), 새 노드 `cmd_watchdog` (N12) 와 시험 둘 — PROVENANCE 표는 옮길 때 기준.
  그 위의 원본은 `v2_ws/src/prev_sim/ws/src/sim/amr_sim_bridge` (읽기 전용). 파일별 원본·sha256: `PROVENANCE.md` (비공개) (IFW 사본 그대로, 표의 경로는 `amr_sim_bridge/` 기준).
- 하는 일: `sim_monitor` (검사 CLI), `fake_windows_client` (winros UDP 디버그), `imu_filter`·`odom_relay` (선택 노드, 기본 꺼짐),
  `cmd_watchdog` ([N12 12-07] 바퀴 명령 시한 — 현장 Roboteq RWD 1000 ms 흉내; 하네스 `SIM_CMD_TIMEOUT` 이 켠다, 기본 꺼짐),
  winros_bridge 노드 전용 shim (`sim_bin/gnome-terminal`, `sim_bin/sudo`, `amr_batch/kill_cartographer.sh`), 시험 (`test/`).
- 빌드: sim_ws 는 `isaac/ws/build_targets.txt` 에 들어 있다. 사용자 v2_ws 빌드도 이 패키지를 집는다 (의존은 ROS 기본뿐).
- 시험 (colcon 없이): `cd amr_sim_bridge && python3 -B -m pytest -q test` (rclpy 시험은 ROS 를 source 하고 `ROS_DOMAIN_ID=181` 일 때만).
- 옛 사본 `sim_ws/src/amr_sim_bridge` 는 `isaac/ws/sync_src.sh` 가 `sim_ws/attic/` 으로 옮긴다 (같은 이름 패키지 둘 방지).
- CAD 파일 없음 (D3 와 상관없음).
