# 실험 계획 모음 (09-24~)

`/tmp` 스크래치패드에 흩어져 있던 계획·체인 스크립트 가운데 **재현이나 비교에 필요한 것만** 옮겼다.
경로는 계획 파일 안에 적지 않고, 돌리기 직전에 `run_plan.sh` 가 치환한다.

```bash
bash run_plan.sh ring_spread_escape                          # 하나
setsid nohup bash run_plan.sh ring_spread_escape ring_crowded_hz3_v229 > run.out 2>&1 &   # 여러 개를 이어서, 백그라운드로
python3 ../tangle_rate.py <결과 폴더들>                       # 엉킴·회복·완주
python3 ../near_403.py    <결과 폴더들>                       # 403 원인 분류
python3 ../mindist.py     <결과 폴더들>                       # 최소 중심거리, 0.73 m 미만 진입
```

결과는 `${SIM_RUNS:-<워크스페이스 옆>/sim_runs}/<계획이름>/` 아래에 쌓인다.
09-24 까지의 원자료는 `sim_runs/2026-09-24_scratchpad/` 에 통째로 복사해 두었다. 판 폴더 이름은 표의 "기준" 칸과 같다.

| 계획 | 조건 | 기준 결과 (40분, 5대) |
| --- | --- | --- |
| `grid_base` / `grid_hz3` | 보통 노선 grid34 | R_junc 0/3·533 / T 0/3·441 |
| `dense_base` / `dense_hz3` | 밀집 노선 grid34s | D 0/3·605 / U 0/3·751 |
| `ring_crowded_base` / `ring_crowded_hz3` | 작은 링, 교차로 안 몰린 출발 | E 2/3 / W 2/3 (주행 중 잼) |
| `ring_spread_base` / `ring_spread_hz3` | 작은 링, 흩어진 출발 | K1 엉킴 / R 0/3·304 |
| `ring_spread_escape` | 흩어진 링 + V2.31 READY 탈출 | ESC 0/3·292 |
| `ring_crowded_hz3_v229` | W + v229 (**V2.26b 는 연결 버그로 안 불림** → 사실상 V2.25) | X 2/3, 회복 2/2, 최장 9분 |
| `ring_crowded_hz3_v229c` | W + V2.25 + V2.26b (V2.26c 수정) | Y 0/3, 완주 200 |
| `grid_hz3_v229c` / `dense_hz3_v229c` | 위 조합의 부작용 확인 | GC 0/3·433 / DC 0/3·**578 (−23 %)** |
| `ring_crowded_yield_need` | Y + 후퇴 전용 MPPI(임계 0.6, 자르기 1.0) + V2.33 | YN1 만 실행(사실상 0.3 m 고정), 0/1·202 |
| `ring_crowded_yield_need2` | 위 + V2.33b (필요 거리 0.3~1.0 m) | YM 0/3·299 |

`hz3` = V2.30 (`PV_READY_GOAL_HORIZON_M=3.0`). `YIELD_MPPI_THRESH`·`YIELD_TRUNC` = V2.32 (sim 전용 후퇴 컨트롤러 `YieldFollowPath`). 계획 파일의 `#env` 줄이 이 환경변수를 켠다.
상세 경과와 해석은 `verify/CHANGE_STATUS.md` (비공개).

**규칙:**
- 판이 도는 중에는 `ab_queue.sh`·`run_plan.sh`·계획 파일을 편집하지 않는다.
  - `run_plan.sh` 는 계획마다 시작할 때 `<결과>/<계획>/plan.txt` (비공개) 로 치환 사본을 만든다. 그래서 아직 시작하지 않은 계획은 고쳐도 반영되지만, 도는 계획은 바뀌지 않는다.
- 한 판에 최대 5대.
- **CPU:** 호스트 전체 CPU 사용률 **1분 평균 < 60 %** (사용자 기준 09-28). `/proc/stat` 로 60 s 를 잰다(load average·프로세스별 `%CPU` 아님).
  - 넘으면 원인을 보고 멈춘다.
  - 5대 판이 평균 42~45 %·최대 54 % 라, 5대 판 두 개를 동시에 돌리면 안 된다.

### 09-26 추가 (최종 조합, 설정 `v229h`)
| 계획 | 조건 | 결과 |
| --- | --- | --- |
| `dense_gate` / `ring_crowded_gate` | V2.34 관문 | DG 0/3·743 / YG 1/3·300 |
| `ring_crowded_gate2` / `dense_gate2` | V2.34b + V2.35 | YH 0/3·218 / DH 0/3·718 |
| `smoke_yield_top` | 한 대 구성요소 시험(`yield_top_smoke.py`), 설정 `fleet_decision_smoke.yaml` | 5차 통과 |
| `ring_crowded_curve` / `dense_curve` / `grid_curve` | + V2.36d 곡선 후진 최상단 BT | **YC 0/3·262 / DY 0/3·765 / GY 0/3·590** |

단위 시험: `verify/verify_retreat_v2_units.py`, `verify/verify_fleet_v2_units.py`, `colcon test --packages-select yield_bt_nodes`.

### 09-28 관제 우선(OP)·nav_stuck(NS)·재시도 초기화(RR) 검증 (`op_*`)
- 모두 grid34 지도에 policy v1, `#env SIM_OPS=1` 이다(`op_l5` 만 운영 흉내 없음). 시나리오는 `scenarios/<같은 이름>.json`.
- 시험 계획은 `verify/OP_TEST_SCENARIOS_0928.md` (비공개), 판별 결과는 `verify/CHANGE_STATUS.md` (비공개) (09-28 항목들)에 있다.
- 하네스 옵션은 `../README.md` 의 "관제 운영 흉내" 절에 있다.

| 계획 | 분 | 대수 | 목적 | 결과 (09-28) |
| --- | --- | --- | --- | --- |
| `op_l1_smoke` | 10 | 1 | L1 하네스 한 대 실판 (nav_stuck 60 s, 도킹, 상자) | 통과 |
| `op_l2_A0` | 9 | 1 | 대조군: OP 끔(`amhs_tests/fleet_decision_op_off.yaml`) → 새 명령 직후 unwedge 재현 | 사고 재현, op_check 가 잡음 |
| `op_l2_A` | 32 | 1 | S1 이적재 dwell 600 s + 도킹, S2 yaw 명령 | 통과 |
| `op_l2_B` | 23 | 1 | S3/S4 operator pause 540 s (nav_stuck 480 s 보다 김) | 통과 |
| `op_l2_C` | 12 | 1 | S6 주행 중 STOP → 새 명령 (S5 는 불발 → `op_l3_D`) | 통과 |
| `op_l2_D_probe` | 8 | 1 | S7 사전: 걸친 상자 (-10.5, 3.25) 0.3 m 에서 static replan 이 나는가 | 통과 (바퀴마다 1/10 부터) |
| `op_l2_D` | 34 | 1 | S7 현장 이상 2 재현: 걸친 상자 + 13바퀴 | 통과. 관찰: 한 바퀴 안 재시도 8/10 → **보류**, `verify/OP_L2D_REPLAN_ANALYSIS_0928.md` (비공개) |
| `op_l2_D_rerun` | 34 | 1 | `op_l2_D` 재현용 사본 (결과 폴더만 다름) | 미실행 (분석 문서 8절) |
| `op_l2_E` | 16 | 1 | S9 nav_stuck 90 s + operator pause 30 s → 약 120 s 에 TIMEOUT | 통과 (두 번째 goal) |
| `op_l3_A` | 20 | 2 | S10/S13 A 도킹 dwell 중 B 접근 | A 부분만 유효 — grid 라 B 가 detour, 그리고 relay seq 버그 |
| `op_l3_A2` | 22 | 2 | 위 재설계: 상자로 detour 차단(`v2block` + `near_wp` 로 `behind`), A 는 V3 남쪽으로 빠짐 | 큐 |
| `op_l3_B` | 16 | 2 | S11 교차로 노드에서 A operator pause 300 s, B 통과 | 통과 |
| `op_l3_C` | 22 | 2 | S12 fleet 기동 중 operator pause/STOP/도킹 회수 (`fleet_decision_hooks.yaml`, `s12_driver.py`) | 무효 — 구동기 창이 PAUSED 만 봤다 |
| `op_l3_C2` | 22 | 2 | 위 재시도 (구동기가 RECOVERY_* 창도 받음) | 큐 |
| `op_l3_D` | 10 | 2 | S5 READY 중 operator pause | 무효 — B 가 반대 차선으로 돌아 READY 1.5 s |
| `op_l3_D2` | 10 | 2 | 위 재설계: B 첫 목표 = A 주차 자리 → READY 보류 → pause 보류 → goal 이 pause 인 채 나감 | 통과 |
| `op_l4` | 40×2 | 5 | T3 보통 노선 + 운영 흉내 (dwell·도킹·yaw ±90·로봇별 operator pause 360/540 s·`--pause-on-maneuver`·걸친 상자) | 큐 |
| `op_l5` | 40×2 | 5 | 회귀: T3 보통(AG1)·밀집(AD1) 줄 그대로. 기준선 `sim_runs/op_baseline_t3/SUMMARY.txt` (비공개) (수정 전 T3 6판 op_check) | 큐 |

#### 부속을 판에 붙이는 체인 스크립트 (09-28 방식, `sim_runs/op_batch2/`)
큐 하나(`run_plan.sh A B C`)가 끝난 뒤 다른 큐를 잇거나, 특정 판에만 호스트 쪽 부속을 붙일 때 쓴 작은 bash 스크립트들이다. 원본은 결과 폴더(`sim_runs/op_batch2/`)에 있다.

| 스크립트 | 하는 일 |
| --- | --- |
| `after_batch.sh` | `while pgrep -f 'experiments/run_plan.sh <첫 계획>'; do sleep 20; done` 로 앞 큐가 끝나기를 기다린 뒤 `run_plan.sh op_l3_D2 op_l3_A2` → relay 자체 확인 |
| `after_batch2.sh` | `after_batch.sh` 가 끝나면 `s12_launch_c2.sh`·`l4_box.sh` 를 띄우고 `run_plan.sh op_l3_C2 op_l4 op_l5` |
| `s12_launch.sh` / `s12_launch_c2.sh` | 그 판의 `relay.log` 가 생기고 20 s 뒤 `ROS_DOMAIN_ID=43 s12_driver.py --dir <판> --mid 1 --timeout <판 길이>` |
| `l4_box.sh` | L4 판마다 `relay.log` 가 생기고 60 s 뒤 `<판>/box_req_<id>.json` 을 써서 걸친 상자를 놓는다 (box_helper 가 처리) |
| `cpu1m.py` | 호스트 CPU 1분 평균 감시 (55 % WARN, 60 % OVER) |

체인 스크립트 함정:
- **도는 bash 스크립트를 `sed -i` 로 고쳐도 도는 프로세스에는 반영되지 않는다.** sed 는 새 파일을 만들고 돌던 bash 는 옛 inode 를 계속 읽는다. 고친 것을 쓰려면 죽이고 다시 띄운다.
- **죽일 때 `pkill -f` / `kill $(pgrep -f 패턴)` 을 쓰지 않는다.** 명령줄에 패턴이 들어 있어서 지금 명령을 돌리는 자기 셸도 걸린다(exit 144). 그러면 같은 줄 뒤쪽의 재기동이 실행되지 않는다.
  - 순서: `ps -eo pid,args | grep '[a]fter_batch2.sh'` 로 PID 확인 → `kill <PID>` → 재기동. 세 번의 명령으로 나눈다.
- 결과 폴더 경로(판 폴더)를 쓰는 부속은 판 폴더와 `relay.log` 가 생긴 뒤에 붙인다. 판이 끝나면 멈추도록 `--timeout` 을 준다. 같은 `ROS_DOMAIN_ID` 의 다음 판에 섞이지 않게 하려는 것이다.

### 09-29 ~ 10-01 관제 우선 후속·발굴·D10/D11/D14·현장 맞춤 (`op_*`)
- 결과와 재현 조건은 `verify/CHANGE_STATUS.md` (비공개) 의 같은 날짜 항목에 있다. 결정 항목은 `verify/PENDING_DECISIONS.md` (비공개) 에 있다.
- 판 표준 분석: `bash ../analyze_run.sh <판>` → `<판>/analysis.txt` (비공개).

| 계획 | 분 | 대수 | 목적 | 결과 |
| --- | --- | --- | --- | --- |
| `op_bt_V1_m32` / `op_bt_V1_m33` / `op_bt_V1_fix` | 짧음 | 1 | BT 관제 pause gate (moduler33) 판별 V1 | 판별 안 됨 → D5 (판마다 `bt_in_pause` 감시로 닫음) |
| `op_l2_E_m33` / `op_l3_D2_m33` / `op_l4_m33` / `op_l5_m33` / `op_l5d2_m33` | – | 1~5 | fleet `_own_hist` 동결 + moduler33 재검증 | 통과 (09-29) |
| `op_l2_D_c` / `op_l5c_grid` | 34 / 40 | 1 / 5 | D1 ⓒ+ⓑ 검증·회귀 | 통과 (재시도 8/10 → 2/10, 관제 보고 0) |
| `op_l5c_dense` | 40×2 | 5 | 고친 relay(새 move 뒤 재pause) 밀집 | 교착 있음 → D10·D11 |
| `op_l4_park` / `op_l4p2` | 40 | 5 | D6 (가) 주차 자리 = 차선 위 (상자 `sim_runs/op_batch2/l4p*_box.sh`) | 완주 209, flow 기아 없음 |
| `op_l4v1` / `op_l5v1` | 40 | 5 | v2 끔 (`amhs_tests/fleet_decision_v2off.yaml`) | 관제 우선 성립 |
| `op_l5f1` / `op_l5f2` | 40 | 5 | relay ACS 허가 300 × 5 s 뒤 밀집 v2 켬 | 교착 → D10·D11·Q7 |
| `op_disc_A` / `B` / `C` / `D` | 40~120 | 5 | 09-30 시나리오 발굴 (관제 경계·고장 로봇·막는 장애물·반복/장시간). `op_edge_driver.py`·`robot_fault.py`·`timed_box.py` 를 같이 띄운다 | `verify/SCENARIO_DISCOVERY_0930.md` (비공개) 결과표 |
| `op_d1011_dense` / `op_d1011_l4` | 40×4 / 40 | 5 | D10·D11 (가) 검증 (L4 상자 `op_batch2/l4g_box.sh`) | 밀집 교착 0/4·평균 743, L4 회귀 없음 |
| `op_d14_dense` / `op_d14_l4` | 40×2 / 40 | 5 | D14 (가) 검증 (L4 상자 `op_batch2/l4h_box.sh`) | 교착 0/2·평균 847, L4 회귀 없음 |
| `op_d14_scn` | 40×2 | 5 | D14 재현 첫 시도 (`--d14-on-maneuver`) | 넣는 시점 오류로 중단 → `op_d14_field` |
| `op_d14_field` | 40×4 | 5 | relay 현장 맞춤(seq 한 카운터·abort 뒤 Stop) + `--cmd-burst`/`--d14-on-maneuver` 의 move·stopmove·stop | 4판 교착 0, 기동 겹침 25/25 즉시 회수, 다음 action 정상 |
| `op_d4_s13` | 22 | 2 | D4 = S13 재설계 3: 정면 두 대 (`scenarios/op_d4_s13.json`) | 출발 즉시 우회 거부 abort → 재설계 4 |
| `op_d4_dense` | 40 | 5 | D4 = S13 재설계 4: 밀집 판 자연 fleet 대기 15 s → 관제 pause 400 s. `op_edge_driver.py --triggers T6 --t6-after 15 --t6-hold 400 --cooldown 600 --max-hold 1` 을 같이 띄운다 | 진행 중 (10-01 15:22) |

부속 스크립트 (`sim_runs/op_batch2/`):

| 스크립트 | 하는 일 |
| --- | --- |
| `l4p_box.sh` / `l4p2_box.sh` / `l4g_box.sh` / `l4h_box.sh` | L4 판마다 relay 뒤 60 s, 1.2 m 안 로봇 없을 때 걸친 상자 (-10.5, 3.25) 0.3 m. 판 이름만 다르다 |
| `cpu1m.py` | 호스트 CPU 1분 평균 감시. 판 묶음마다 `cpu1m_<날짜>*.log` |
