# smac near-goal sweep 하네스 (10-11)

사용자 질문(10-11): "goal 1개, 반경 2~3 m 안인데 planner 의 회전 반경으로도 충분히 곡선으로 갈 수 있는
위치에서 global planner 가 path 를 못 찾을 때가 있었다. 이런 케이스를 발굴해 달라."

이 디렉터리는 그 케이스를 **gz sim 없이** 대량으로 찾기 위한 하네스다. 현장 planner 설정
(amhs `nav2_params.yaml` 의 planner_server / static_planner_server / global costmap)을 그대로 띄우고,
start 주변 0.3~3.0 m 의 goal 을 격자로 보내며, 각 질의마다 "기하학적으로 갈 수 있었는가"를 따로 판정한다.

> 같은 디렉터리의 `parse_fail.py`, `fail_all.tsv`, `mine_episodes.py`, `replay/`, `harness/` 등은
> 다른 작업(로그 채굴)의 산출물이다. 이 README 는 sweep 하네스 파일만 설명한다.

## 1. 파일

| 파일 | 역할 |
| --- | --- |
| `make_params.py` | amhs `nav2_params.yaml` 에서 planner 관련 블록만 뽑아 `params/sweep_params.yaml` 생성. global costmap 은 `static_layer`, `lane_filter`(KeepoutFilter), `inflation_layer` 만 남김(센서 layer·agent·diff_publisher·fast_clear 제거). planner plugin 값은 그대로. oracle 서버 2개 params 추가. 원본 md5 는 `params/SOURCE.txt` |
| `make_maps.py` | `maps/` 생성: `open20_r005`·`open20_r003`(20×20 m 빈 공간+테두리 벽, 전부-free keepout mask 포함), `net_grid34_r003`(+keepout, sim grid34 를 0.03 으로 다시 뽑은 것) |
| `sweep_harness.launch.py` | map_server, filter_mask_server, costmap_filter_info_server, static TF(map→odom→base_link), planner_server(현장 GridBased 등), static_nav/static_planner_server(StaticGridBased), oracle_dubin·oracle_rs planner_server, lifecycle_manager 들 |
| `harness_lib.sh` | 환경(ROS_DOMAIN_ID 자동 선택 91..95, cyclonedds, nice) + 하네스 기동/종료(자기 프로세스 그룹만) |
| `run_sweep.sh` | 하네스 기동 → `sweep_planner.py` → 하네스 종료 |
| `sweep_planner.py` | ComputePathToPose 질의 sweep + 판정 + 기록 (CSV/JSONL/summary/costmap npz) |
| `curves.py` | Dubins(6 word)·Reeds-Shepp(48 word) 후보 경로 생성. OMPL 1.7 `DubinsStateSpace`/`ReedsSheppStateSpace` 거리와 3000 건 대조 오차 < 1e-8 m. `python3 curves.py` 로 self-test |
| `inspect_case.py` | 결과 한 건/범주를 PNG 로 (costmap + start/goal footprint + 충돌 없는 Dubins/RS 곡선) |
| `summarize_sweep.py` | 결과 요약 (범주별 수, FAIL_DUBINS_FEASIBLE 의 거리·방위·yaw·area 분포, 대표 사례) |
| `exp_params.sh` | GridBased 파라미터를 하나씩 바꿔 같은 질의를 다시 보내는 실험 (`EXP_MODE=repeat` = 상태 의존성 확인) |

## 2. 사용법

```bash
cd ~/volume/work/v2_ws/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/smac_near_goal_1011
python3 make_params.py      # amhs nav2_params.yaml 이 바뀌면 다시
python3 make_maps.py        # 한 번

# 현장 해상도(0.03) grid34, area 별 start 2개, start yaw 0/90, 방위·goal yaw 30° 간격, 무작위 순서 200건
./run_sweep.sh maps/net_grid34_r003.yaml maps/net_grid34_r003_keepout.yaml runs/g34r003_dyn \
    --auto-starts 2 --start-yaws 0,90 --bearings 0:345:30 --goal-yaws 0:345:30 --shuffle --max-plans 200

# 빈 공간 (0.03)
./run_sweep.sh maps/open20_r003.yaml maps/open20_r003_keepout.yaml runs/open003 \
    --auto-starts 1 --areas open --start-yaws 0

# static planner (ComputeValidatedPathSyncAction 이 먼저 부르는 쪽)
./run_sweep.sh maps/net_grid34_r003.yaml maps/net_grid34_r003_keepout.yaml runs/g34r003_static --server static ...

# 특정 질의 재현 (음수 좌표는 반드시 --starts=... 형태로)
./run_sweep.sh <map> <mask> runs/one --starts="-7.425,0.225,0" --dists 1.5 --bearings 195 --goal-yaws 75

# 결과 보기
python3 summarize_sweep.py runs/g34r003_dyn.jsonl
python3 inspect_case.py runs/g34r003_dyn --category FAIL_DUBINS_FEASIBLE --limit 20   # -> runs/g34r003_dyn_cases/*.png
```

주요 인자 (`python3 sweep_planner.py -h`):

- start: `--starts "x,y,yawdeg;..."` 또는 `--auto-starts N --areas open,corridor,junction,near_wall`
  (free cell 무작위, 8방향 ray 3 m 로 분류: open=8방향 모두 뚫림, junction=축 3방향 이상, corridor=마주보는 축 2방향,
  near_wall=lethal 까지 0.8 m 미만. 요청한 모든 start yaw 에서 footprint 가 충돌하지 않는 곳만)
- goal 격자: `--dists 0.3:3.0:0.3`, `--bearings 0:345:15`(start heading 기준), `--goal-yaws 0:345:15`(start heading 기준)
- 양 줄이기: `--subsample 0.1`, `--max-plans N`, `--shuffle`
- 서버: `--server dynamic|static`, `--planner-id` (예 RecoveryGridBased1)
- oracle: `--oracles dubin,rs`(기본) / `dubin` / `''` — 1차 실패 때만 보냄(`--oracle-always` 로 항상).
  OracleRS 는 실패 시 10 s 까지 쓰므로 큰 sweep 에서는 `--oracles dubin` 또는 `''` 권장
- `--dry-run`: planner 없이 판정만, `--keep-goal-collide`: goal footprint 충돌이어도 보냄
- launch 인자: `SWEEP_LAUNCH_ARGS="static:=false oracles:=false costmap_res:=param"` (3절)
- `SWEEP_DOMAIN=93` 처럼 domain 지정 가능(91..95). 기본은 프로세스가 없는 첫 domain 을 고른다
  (ros2 CLI daemon 은 무시). `/map` publisher 가 2개 이상이면 sweep 이 중단된다(다른 하네스와 domain 공유 방지).

CPU: 하네스+sweep 는 nice 10, planner 1개 core 정도. 실패 질의가 많으면 oracle 때문에 느려진다
(0.03 grid34 80 질의 314 s, 실패 24건). 호스트 1분 평균 60 % 미만 유지.

**에이전트 도구 (명령 한 번 끝나면 자식 프로세스를 정리하는 셸)에서 돌릴 때**: 도구 호출이 끝나면 남은 자식 프로세스가 정리된다
(10-11 확인: setsid 로 띄운 하네스도 SIGINT 받음). 하네스 기동·질의·종료는 `run_sweep.sh`/`exp_params.sh`
처럼 한 번의 호출 안에서 끝낼 것. 하네스를 남겨 두고 다음 호출에서 쓰는 방식은 안 된다.

## 3. 판정과 출력

질의마다 기록 (`<out>.jsonl` 1줄, `<out>.csv` 같은 내용, `<out>_summary.json`, `<out>_costmap.npz`):

- 질의: `sx sy syaw_deg dist bearing_deg gyaw_rel_deg gx gy gyaw_deg area`, `start_clear goal_clear`(lethal 까지 m), `goal_cost`
- planner 결과: `status error_code error_name error_msg plan_time wall_time n_poses path_len path_len_ratio`(Dubins 최단 대비)
  `n_reverse_steps end_err_pos end_err_yaw_deg path_center_max_cost path_fp_collide`(경로 pose 중 아래 검사로 충돌인 수)
- 기하 판정 (`curves.py` + smac 충돌 검사 복제, 반경 `--radius 0.3`):
  `dubins_shortest_len/word/free`, `dubins_any_free`, `dubins_free_len/word`, 같은 것을 `rs_*` 로.
  `ae_len_ok` = Dubins 최단 길이가 analytic expansion 허용 범위(√2 cell ~ 1.5 m) 안
- oracle: `or_dubin_* / or_rs_*` (ok, error_name, wall_time, path_len, n_reverse_steps, path_fp_collide, end_err_pos)

충돌 검사는 `ammr_smac_hybrid_planner` `GridCollisionChecker::inCollision`(footprint 모드)을 옮긴 것:
center cell `(unsigned)(mx+0.5)` 의 cost 가 253/254 면 충돌, 아니면 padded footprint(0.02) 외곽선이
254 cell 에 닿으면 충돌. footprint 는 smac 처럼 `origin + (mx+0.5)*res` (반 cell 오프셋) 에 둔다.
곡선은 res/2 간격으로 표본. 외곽선 표본은 res/3 간격이라 smac 의 Bresenham 보다 약간 엄격하다.

범주 (`category`):

| 범주 | 뜻 |
| --- | --- |
| `OK` | planner 성공 |
| `FAIL_DUBINS_FEASIBLE` | **찾으려는 경우.** 실패했는데 전진만으로 갈 수 있는 증거가 있음: 충돌 없는 Dubins 곡선(r=0.3) 이 있거나, OracleDubin 이 후진 없이 충돌 없는 경로를 냄. `feasible_by` = curve / oracle / curve+oracle |
| `FAIL_RS_ONLY_FEASIBLE` | 후진을 허용해야 갈 수 있음 (RS 곡선 또는 OracleRS) |
| `FAIL_NO_FEASIBLE_FOUND` | 단순 곡선도 oracle 도 못 찾음. 진짜 불가능일 수도, 여러 번 꺾어야 하는 경로일 수도 있음 |
| `SKIP_*` | 안 보냄: `start_collide`, `goal_outside_map`, `goal_center_inscribed_or_lethal`, `goal_footprint_collide` |

oracle 서버 (`make_params.py`): GridBased 복사본에 `analytic_expansion_max_length 50`, `ratio 3.5`,
`max_planning_time 10`, `max_iterations 3e6`, `lookup_table_size 6`. OracleRS 는 여기에 `REEDS_SHEPP`.
**현장 planner_server 와 다른 프로세스**(`/oracle_dubin`, `/oracle_rs`)로 띄운다 — 3절 (2) 참고.

알아 둘 smac 동작 (코드 확인):

- smac Hybrid 의 `"Start occupied"`(START_OCCUPIED) 는 start 를 검사한 결과가 아니라
  **A* 가 1 iteration 만에 끝났다**는 뜻이다(`smac_planner_hybrid.cpp:489`). DUBIN 에서는 start 에서
  전진 primitive 3개(좌/직/우)가 모두 막히면 이렇게 나온다. 하네스의 start 충돌 판정과 다를 수 있다.
- `tolerance 0.01` m 는 cell 단위로 0.2~0.33 이라 `getToleranceHeuristic() >= 0.001` →
  **goal 충돌을 미리 거르지 않는다**(`a_star.cpp:250`). goal 이 막혀 있으면 탐색을 다 소진한 뒤
  NO_VALID_PATH/TIMEOUT 으로 끝난다. 그래서 하네스는 goal 충돌을 미리 skip 한다.
- 실패 시 `planning_time` 은 0 으로 온다. 시간은 `wall_time` 을 볼 것.

## 4. 10-11 시험 결과 (짧은 동작 확인)

모두 domain 92, 현장 `nav2_params.yaml` md5 `a10462331a390a54e011d4f2dd700bad`.

### (1) sim 지도(0.05)에서의 실패는 해상도 불일치 탓이다 — `costmap_res`

grid34 재현 질의 8건(junction 2곳, goal 1.5~1.8 m, 아래 명령)에서:

| 조건 | 결과 (18 질의) |
| --- | --- |
| `costmap_res:=param` (지도 0.05, costmap 파라미터 0.03 — **gz sim field_stack 과 같은 상태**) | OK 10, **FAIL_DUBINS_FEASIBLE 5** (NO_VALID_PATH, 0.45~0.49 s), RS_ONLY 3 |
| `costmap_res:=map` (파라미터를 지도 해상도 0.05 로) | OK 15, FAIL_DUBINS_FEASIBLE 0, RS_ONLY 3 |

```bash
M=~/volume/work/v2_ws/src/amr-gz-sim-example/mobile_robot_gz_sim/maps
for mode in map param; do SWEEP_LAUNCH_ARGS="static:=false costmap_res:=$mode" ./run_sweep.sh \
  $M/net_grid34.yaml $M/net_grid34_keepout.yaml runs/test_grid34_res_$mode \
  --starts="-7.425,0.225,0;-7.425,0.225,90;-17.475,0.125,90" --dists 1.5,1.8 --bearings 195,30 --goal-yaws 75,300,255; done
```

원인 (코드·로그 확인):
`SmacPlannerHybrid::configure` 는 `minimum_turning_radius`, `analytic_expansion_max_length`, lookup table 크기를
**configure 시점의 costmap 해상도**로 cell 단위로 바꿔 둔다(`smac_planner_hybrid.cpp:154-155, 204-208`; 재계산은 dynamic parameter callback `:736-741` 뿐).
그 시점에는 static layer 가 아직 지도를 받지 않아 costmap 이 파라미터 해상도(0.03)다. 지도(0.05)가 오면
costmap 은 0.05 로 바뀌지만 smac 은 0.03 기준 cell 값을 그대로 쓴다.
→ 실제 회전 반경 0.3/0.03 = 10 cell × 0.05 = **0.5 m**, AE 최대 길이 50 cell = 2.5 m 로 탐색한다.
로그 증거: `Even sized heuristic lookup table size set 666` (= 20/0.03; 0.05 였다면 400).

`EXP_MODE=repeat ./exp_params.sh ...` (`runs/exp_grid34_repeat/`): 같은 질의 3번(20 s 간격 포함)은 매번 실패 5건,
`ros2 param set GridBased.max_planning_time 5.0`(값은 같음, A* 재생성만 유발) 뒤에는 실패 0건.
dynamic parameter callback 이 그때의 costmap 해상도(0.05)로 다시 계산하기 때문이다.
따라서 `runs/exp_grid34/` 의 파라미터 실험(ae_len3·bins72 등이 "고친" 것처럼 보이는 결과)은 이 재생성 효과와
섞여 있어 **파라미터 효과로 읽으면 안 된다** (tolerance 는 재생성을 일으키지 않아 그대로 실패 → 일관됨).

현장 영향: 현장 지도가 0.03 이고 costmap 파라미터도 0.03 이면 생기지 않는다. 지도 해상도가 0.03 이 아닌 현장이
있으면 같은 일이 생긴다(static_planner_server 도 0.03 파라미터). 현장 지도 해상도는 이 PC 에서 확인하지 못했다
(`assets/maps` 비어 있음). gz sim 의 0.05 지도 판들은 이 상태로 돌았다.

### (2) 같은 .so 의 smac plugin 둘을 한 서버에 넣으면 서로 오염된다

처음에 oracle plugin 을 현장 planner_server 에 추가했더니, OracleRS 가 한 번 돈 뒤 GridBased 실패가 사라졌다.
`NodeHybrid` 의 motion table 은 static 이고 `AStarAlgorithm::setCollisionChecker` 에서 costmap 크기가 바뀔 때만
다시 만든다(`a_star.cpp:116-121`). 같은 라이브러리의 다른 plugin 이 REEDS_SHEPP 로 초기화하면 GridBased 가 그 표로
탐색한다. 그래서 oracle 은 별도 프로세스로 띄운다. 현장 planner_server 에서 `ammr_smac_hybrid_planner` plugin 은
GridBased 하나뿐이라 현재는 해당 없음(plugin 을 추가할 때 주의).

### (3) 해상도를 맞춘 상태의 짧은 sweep

| run | 조건 | 결과 |
| --- | --- | --- |
| `runs/test_open003` | open20 0.03, open start 1, yaw 0, 30° 간격 중 300건 | OK 300 |
| `runs/test_grid34r003_dyn` | grid34 0.03, start 6(open 없음), 30° 간격 중 80건 | OK 56, FAIL_NO_FEASIBLE_FOUND 23, RS_ONLY 1, **FAIL_DUBINS_FEASIBLE 0** |

`test_grid34r003_dyn` 의 실패 대부분은 GridBased 가 0.6 s 안에 `TIMEOUT`(smac 은 max_iterations 1e6 도달 시
PlannerTimedOut) 을 내고, OracleDubin 도 4~7 s 에 NO_VALID_PATH, OracleRS 도 실패한 경우다
(폭 1.2 m 통로에서 heading 을 크게 바꿔야 하는 goal). 회전 반경으로 갈 수 있는 위치가 아니어서 사용자가 말한 경우와 다르다.

아직 큰 sweep 은 돌리지 않았다. 사용자 질문의 경우를 찾으려면 0.03 지도에서 15° 격자 전체
(start 당 10×24×24 = 5760 질의)를 area 별로 돌리고 `FAIL_DUBINS_FEASIBLE` 만 보면 된다.

## 5. 재현 조건

- 코드 md5: `curves.py ad0045ce`, `sweep_planner.py 918adee6`, `sweep_harness.launch.py 14934d21`,
  `make_params.py a966b276`, `harness_lib.sh 412cabdb`, `run_sweep.sh 86752961`, `exp_params.sh a1aa4856`
  (README 작성 시점; 이후 수정 시 `md5sum *.py *.sh`)
- planner: `ammr_smac_hybrid_planner::SmacPlannerHybrid` DUBIN, r 0.3, bins 144, tolerance 0.01, AE ratio 1.2 / max_len 1.5,
  footprint `[[0.32,0.315],[0.32,-0.315],[-0.315,-0.315],[-0.315,0.315]]` + padding 0.02, inflation 0.61 / 10 (static 0.7)
- 정리: 하네스는 `run_sweep.sh`/`exp_params.sh` 가 끝날 때 자기 프로세스 그룹만 종료한다. 남은 것 확인은
  `ps -eo pid,args | grep [s]weep_harness`.

## 6. 10-11 staged sweep 추가분 (결과는 `SWEEP_RESULTS_1011.md` (비공개))

`sweep_planner.py` 에 추가한 옵션 (기존 동작은 그대로, md5 918adee6 → d0718d0c):

- `--area-v2`: area 분류 v2.
  - near_wall(lethal 까지 0.55 m 미만)을 먼저 판정한다. 그다음 open, junction, corridor, corner(인접 2방향), dead_end(1방향) 순서다.
  - 닫힌 블록 안 start 는 제외한다.
  - start 와 다른 2D 연결 영역의 goal 은 `SKIP_goal_other_component` 로 넘긴다.
  - `start_clear_insc`·`goal_clear_insc`(inscribed 까지 거리)를 기록한다.
- `--random-n N`, `--yaw-mode mixed|uniform`, `--yaw-jitter`: 격자 대신 start 마다 N 개를 연속 무작위로 뽑는다.
  - 대상은 start cell 안 위치, start yaw, 거리, 방위, goal yaw 다.
  - mixed 는 절반을 축 정렬 ±jitter 로 뽑는다.
- `--cases <jsonl>`, `--cases-cat`, `--cases-limit`: 이전 결과의 pose 를 그대로 다시 보낸다(다른 서버, oracle, 반복성 확인용).
- `--perturb 'syaw:1.25,2.5;sxy:0.01;gyaw:2.5'`: `--cases` 각 건에 ± 섭동 변형을 추가한다. 변형 0 은 원래 pose 다.

새 파일:

- `stage_sweep.sh`: 하네스를 한 번 띄워 다음 순서로 실행한다.
  1. dyn random sweep
  2. 같은 질의를 static 에
  3. 실패를 oracle 로 재질의
  4. Dubins-feasible 실패 섭동
- `wave2.sh`: 큰 random sweep 과 flip 표본(OK 포함 무작위 질의 섭동)
- `analyze_s1011.py`: 분석(ROS 불필요). 산출물은 `<root>/analysis/` 에 둔다.
  - `summary_table`, `patterns`, `dfeas_cases`, `intuitive_fail`, `perturb`, `fail_oracle`, `examples`
  - margin(footprint +1/+2 cell 로도 Dubins 가능한지)
  - endpoint_tight
  - 점 로봇 Dubins(INTUITIVE)
  - bin class
- `sweep_examples_1011.tsv`: 대표 사례 목록, `figs_sweep/`: 대표 그림

주의: `stage_sweep.sh` 는 백그라운드로 띄운 CPU 측정만 `wait` 한다. 하네스(setsid 자식)를 `wait` 하면 끝나지 않는다(10-11 smoke 에서 겪음).

## [10-30 이식] 원자료 위치

저장소에는 보고서·그림·분석 요약·입력 표만 남겼다. 원자료 (runs/·rootcause/runs/·replay/·cases_net_grid34.tsv·fail_files.txt·harness/run_net_grid34_d91, 약 178 MB) 는 `${SIM_RUNS}/smac_near_goal_1011_data/from_repo/` 로 옮겼다 (이 PC: ~/volume/work/sim_runs/...). episodes*.tsv·raw_fail.txt·fail_all.tsv 는 그 폴더를 가리키던 symlink 였고 지웠다 — 원본은 `${SIM_RUNS}/smac_near_goal_1011_data/`. 스크립트가 다시 runs/ 아래에 쓰면 .gitignore 가 막는다.
