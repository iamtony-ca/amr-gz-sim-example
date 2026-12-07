# sim 시험 규칙

이 PC 에서 2026-09 ~ 10 에 시험하며 정한 규칙이다. 다른 PC 에서도 같은 조건으로 재려면 지킨다. 각 규칙 뒤의 이유는 실제로 측정을 망친 사례다.

## 판을 돌리기 전
1. **남은 프로세스를 먼저 확인하고 정리한다.** `ps -eo pid,args | grep -E '[g]z sim|[r]os2 launch'`, 정리는 `bash mobile_robot_gz_sim/scripts/verify/harness/multi/stop_multi.sh`.
   - `ros2 run`/`ros2 launch` 를 죽여도 래퍼만 죽고 노드가 고아로 남는다 (73 분 된 노드 160 개가 CPU 60 % 를 먹은 적이 있다).
   - `stop_multi.sh` 는 이 호스트의 하네스 프로세스를 경로·이름으로 **전부** 죽인다. 공유 PC 면 주의.
2. **`pkill -f`·`pgrep -f` 를 쓰지 않는다.** 자기 셸 명령줄도 패턴에 걸려 셸이 죽는다. `ps | grep '[x]'` 로 PID 를 보고 `kill PID`.
3. **호스트 CPU 1 분 평균 60 % 미만.** `/proc/stat` 60 s 기준 (`harness/multi/res_monitor.py` 를 상시로 띄워 둔다). 넘으면 sim 시간이 늘어나 판정이 오염된다. 5 대 판은 이 PC 에서 42–54 %. CPU 클럭이 400 MHz 로 묶인 적이 있다 (재부팅으로 풀림) — res_monitor 의 클럭 칸을 볼 것.
4. **판이 도는 동안 하네스·계획·시나리오·amhs 를 고치지 않는다.** amhs C++ 를 sim 이 도는 동안 다시 빌드하지 않는다.
5. amhs 를 고쳤으면 `colcon build --symlink-install` 뒤에 돌린다 (python 노드는 build/ 의 복사본이 돈다 — `chains/pf/chain_pf.sh` 가 src 와 설치본 md5 를 비교해 다르면 멈춘다).

## 무엇을 어떻게 재나
6. **검증은 winros_bridge 부터** (관제 패킷 → 브리지 → navigation_manager). `/move_command` 를 직접 쏘면 패킷·seq·monitoring 복귀 경로를 건너뛴다. 하네스의 relay (`fleet_relay_server.py`) 가 관제를 흉내 낸다.
7. **하네스 (상위 모사) 를 현장에 먼저 맞춘다.** 현장 동작과 다른 하네스로 잰 결과는 무효다. 최적화는 amhs 레이어에서만.
8. **launch stdout 로그 (`r<N>.log`) 로 시간 간격을 재지 않는다.** 여러 프로세스 출력이 섞여 줄이 쪼개지고 순서가 바뀐다 — 시각은 `/rosout` 이나 전용 기록기 (pose_logger, sim_metrics_recorder) 로.
9. **단위 시험 먼저, 통합 판은 그다음.** 바꾼 것은 pytest·BT 구조 점검·1 대 짧은 판으로 의도와 헛점을 확인한 뒤에만 긴 판 (40 분, 5 대).
10. **BT 를 바꾸면 sim 에서 goal 완주까지 확인한 뒤 끝났다고 한다.** (`server_timeout` 이 RunNTimes 시작 블록과 얽혀 모든 goal 이 abort 된 사례, 10-11)
11. 현장마다 `v2_enable` true/false 가 다르다 — 검증은 두 설정 모두 (v2off 설정: `scripts/verify/amhs_tests/fleet_decision_v2off_1010.yaml`, 계획의 POLICY 칸 `v1@<경로>`).
12. 엉킴 (교착) 지표는 전원 정지만 센다 — 부분 교착은 `longest_still` 과 함께 본다. 잼 예방과 자력 탈출은 따로 재고 나란히 보고한다.
13. 갑자기 나타난 장애물은 **부딪혔는지만** 판정한다 (0.1 m 간격 기준은 계획된 교행에만).

## 기록
14. **기록에는 재현 조건을 함께 남긴다:** 계획·시나리오 원문, 코드 md5 (판 폴더의 `RUN_INFO`·`PV_INFO`·`FLEET_MD5`), 파라미터, 실행·원복·분석 명령.
15. **통과여도 기대와 다르면 원인까지 분석해 남긴다** (`scripts/verify/CHANGE_STATUS.md` (비공개) + 별도 문서).
16. 결정을 기다리는 것·보류한 것은 `scripts/verify/PENDING_DECISIONS.md` (비공개) 한곳에.
17. 판 결과·원자료는 저장소 밖 `$SIM_RUNS` 에 둔다 (git 에 넣지 않는다). 계획 파일에 절대경로를 쓰지 않는다 (자리표시 `@RUNS@ @REPO@ @WS@ @AMHS@ @MAPS_BIG@`).
18. 큰 지도 (600×300 m @0.03) 로 볼 문제를 작은 sim 지도 측정만으로 "문제 없음" 이라 하지 않는다 — 현장 지도는 2 억 셀 이상.

## 현장 코드 (amhs) 를 고칠 때
19. 고치기 전에 `<이름>_bkYYMMDD.<ext>` 사본을 남기고 원본을 고친다. 커밋은 담당자가 직접 한다.
20. nav2 에서 온 패키지는 제자리에서 고치지 않고 복사·이름 변경한 새 패키지에서 고친다 (params 의 plugin 이름만 바꿔 원복).
21. 관제 pause/resume/stop 은 모든 하위 레이어 (fleet·BT·nav_stuck) 가 그대로 따른다 (절대 우선).
22. BT recovery 로직은 고치지 않는다 (마지막 goal 은 안 지움, 지나간 goal 거리 제거는 의도된 동작).
