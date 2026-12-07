# isaac/ws — sim_ws 빌드·실행 작업 공간 도구 (SIM_LAYOUT S2)

계획: `isaac_fleet_ws/docs/SIM_LAYOUT_PLAN.md` (비공개) ([정리 11-18] 사본 `docs/history/ifw/docs/SIM_LAYOUT_PLAN.md` (비공개)) 2.2절 (SW 트리), 3.1절 (스냅샷 + 해시), 6.3 S2 행. 2026-11-17 에 만들었다. **S2 첫 실행 (2026-11-17)**: sync 1.6 s (490 MB), 전체 빌드 85 패키지 390 s (6 min 31 s, 실패 0, WORKERS=6 MAKEFLAGS=-j2), `stationary_hold` 문자열 7, `sync_src.sh --verify` OK. 결과 표는 아래 'S2 결과'.

경로 약어: `W` = `~/docker/isaac-sim-620/volume/work` (컨테이너 `/isaac-sim/volume/work`), `AM` = `W/v2_ws/src/amhs`,
`SR` = `W/v2_ws/src/amr-gz-sim-example` (이 저장소), `IFW` = `W/isaac_fleet_ws`, `SW` = `W/sim_ws` (git 아님).

| 파일 | 하는 일 |
|---|---|
| `sync_src.sh` | AM·SR 작업 트리 → `SW/src/{amhs,amr-gz-sim-example}` rsync 스냅샷 (`--delete`, `.git`·`visp-ws`·`__pycache__`·`build/install/log` 제외). 그다음 **배포 부분** 을 SW 의 판 실행 자리로 뜬다 (아래 'S4h 배포 부분'). `SW/src/SYNC_INFO` 에 출처 HEAD·branch·dirty 수·`git diff HEAD --binary` sha256·untracked sha256, gitignored 현장 파일 3 개 sha256, dirty 목록, 부분마다 `part <이름> from=sr\|ifw\|cad src= dst=`, 스냅샷·배포 폴더마다 트리 sha256 을 쓴다. `--dry`, `--verify` (스냅샷 그대로인가, part 마다 snapshot 줄이 있나), `--fresh` (출처가 그 뒤 바뀌었나) |
| `build_ws.sh` | IFW `build_ws.sh` 의 SW 판. `colcon.meta.in`·`env.sh.in` 에서 `SW/colcon.meta`, `SW/env.sh` 를 만들고 `colcon build --base-paths src --symlink-install --metas SW/colcon.meta --packages-up-to <build_targets>` . `SW/install/BUILD_INFO` (colcon 인자, 해시, SYNC_INFO 요약, 패키지별 소스 sha, carto 짝·protobuf 확인) |
| `build_targets.txt` | IFW 목록 + `cartographer cartographer_ros_msgs cartographer_ros amr_sim_bridge` 명시, `?amr_sim_robots ?amr_cad_description` (선택) |
| `colcon.meta.in` | IFW `colcon.meta` 와 같고 opt 경로만 `@OPT_DIR@` |
| `env.sh.in` | IFW `env.sh` 와 같고 경로만 `@SW@`·`@OPT_DIR@` |

`isaac/COLCON_IGNORE` 가 있으므로 colcon 은 `isaac/` 아래를 패키지로 보지 않는다.

## S4h 배포 부분 (2026-11-17)

IFW 의 Isaac 판 실행 파일을 SR `isaac/` 아래에 **바이트 그대로** 옮겼다 (IFW 와 같은 상대 구조). 판 파일은 모두 자기 위치에서 WS 를 찾으므로
(`harness/multi/paths.sh:17-29`, carto launch `_WS`, USD payload `@../../../assets/amr_cad/...`, `measure/gen_plan.py:28-29`)
SW 에는 IFW 와 같은 모양으로 배포한다. 그러면 `MY_WS_DIR` 없이 `SW/harness` 에서 돌린 판의 WS 가 SW 로 풀린다.

[정리 11-18] 아래 표가 지금 배포 부분이다 (옛 "없을 때 IFW" 칸은 없앴다 — SR 에 없으면 sync 가 멈춘다. 옛 표는 `git show 381303b:isaac/ws/README.md`).

| 부분 | 출처 (SR 부분은 SW 스냅샷 안 사본) | 대상 | 제외 |
|---|---|---|---|
| `isaac` | `isaac/` | `SW/isaac/` | `ws/ harness/ carto/ maps/ measure/ COLCON_IGNORE logs/ assets/robot_cad/ ament_prefix/ __pycache__/` |
| `cad_robot` | (SR 에 없음, D3) `$SIM_CAD_DIR/isaac/assets/robot_cad/` | `SW/isaac/assets/robot_cad/` | |
| `carto` | `isaac/carto/` | `SW/carto/` | `runs/` |
| `maps` | `isaac/maps/` | `SW/maps/` | |
| `measure` | `isaac/measure/` (`compare/ run/ static/` 포함) | `SW/measure/` | `layout/` |
| `cad_meshes` | (SR 에 없음, D3) `$SIM_CAD_DIR/assets/amr_cad/` | `SW/assets/amr_cad/` | |
| `opt` (part 줄 없음, snapshot 줄만) | `$SIM_PRIV_DIR/opt/` — `SW/opt` 가 없을 때, 또는 `SYNC_REFRESH_OPT=1` (옛 `SW/opt` 는 attic) | `SW/opt/` | `--delete` 없음 |
| (`harness`) | `isaac/harness/` 가 SR 에 있을 때만. 정리 11-18 에 git rm → 부분 없음, `SW/harness` 는 `SW/attic/261118_192612/harness` | — | |
| (`amr_sim_bridge`) | S4 부터 SR `amr_sim_bridge/` 가 스냅샷 안 패키지 (부분 줄 없음). SR 에 없으면 sync 가 멈춘다 | — | |

- `SIM_PRIV_DIR` 기본 = `W/v2_ws/src/amr_sim_private` (git 아님, `COLCON_IGNORE`, `README.md`·`SHA256SUMS`). `SIM_CAD_DIR` 기본 = `SIM_PRIV_DIR`. 안 구조는 SR 목표 경로와 같다 (`isaac/assets/robot_cad/`, `assets/amr_cad/`). SR `.gitignore` 가 두 경로를 막는다.
- `SYNC_IFW_PARTS` 는 없앴다 (주면 exit 2). SYNC_INFO 에 `priv=…`, `opt_src path=… tree_sha256=… sw_opt=same|DIFF` 줄.
- `SYNC_SKIP_AM=1` = amhs 스냅샷을 그대로 (하네스만 바꾼 판을 같은 빌드로 비교할 때).
- (S4h 때) **판은 늘 SW 배포본 (`SW/harness`) 에서 돈다.** 스냅샷 안 사본 (`SW/src/amr-gz-sim-example/isaac/...`) 과 배포본은 둘 다 사람이 고치지 않는다 (`--verify`).
- [S5 g2 11-18] 위 줄은 S4h 때 이야기다. **S5 부터 판은 공통 하네스** (`SW/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi`, `SIM_BACKEND=isaac|gz`) 에서 돈다. `SW/harness` (= `isaac/harness`) 는 은퇴 (`isaac/harness/RETIRED.md` (비공개), `multi/paths.sh` 가드 — `SIM_ALLOW_RETIRED_IH=1` 이 아니면 멈춘다). 배포 (`harness` 부분) 는 U3 답까지 남겼다 → [정리 11-18] IH git rm, `SW/harness` attic. Isaac carto restamp 는 패키지 `mobile_robot_gz_sim/scripts/isaac_scan_restamp.py` (새 파일이라 sync 뒤 `build_ws.sh --packages-select mobile_robot_gz_sim` 한 번), 판 요약은 `.../verify/harness/isaac/check_run.py`.
- 계획 파일은 SR `isaac/measure/gen_plan.py` 로 만들어 commit 한다 (SW 배포본에 직접 만들면 다음 sync 의 `--delete` 로 사라진다).
- [S4 11-18] `isaac/run_fleet.py` `--world-sdf` 기본값 = `SIM_PKG_DIR` → SW 배포본 → SR 직접 (없으면 필수), `isaac/import_robot.py` = `AMHS_DIR`·상대경로 + SW install (ament_prefix 안 씀). Isaac 도구 출력은 `$SIM_RUNS/tools/<도구>` (`isaac/tools/*.sh`, `carto/{smoke_localization,make_grid34_pbstream}.sh`).
- [S4 11-18] 은퇴: SR 에 `amr_sim_bridge/` 가 있으면 sync 가 옛 `SW/src/amr_sim_bridge` 를, isaac 부분이 sr 이면 `SW/isaac/ament_prefix` 를 `SW/attic/<시각>/` 로 mv (지우지 않음, `SW/attic/RETIRED.log`, SYNC_INFO `retired` 줄). `build_ws.sh` 는 같은 이름 패키지가 둘이면 FAIL, CMake 캐시의 소스 경로가 바뀐 패키지는 그것만 `--cmake-clean-cache` 로 먼저 빌드 (BUILD_INFO `clean_cache`). **bridge 를 옮긴 뒤 sync → `build_ws.sh --packages-select amr_sim_bridge` 를 한 단계로** (그 사이 판 금지).

```bash
# [정리 11-18] 지금 명령. 판 (공통 하네스 H, SW 스냅샷 안. 예전 SW/harness 는 attic)
docker exec -u isaac-sim isaac-sim-620 bash -c 'cd /isaac-sim/volume/work/sim_ws/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments && bash run_plan.sh <계획>'
# 측정 드라이버 (호스트 tony, SW 배포본): VALIDATE=1 bash ~/docker/isaac-sim-620/volume/work/sim_ws/measure/run/run_scale.sh <계획> isaac|gz
#   (예전: SW/harness/multi/experiments, IFW measure/layout/run_scale_sr.sh — 둘 다 없음. docs/layout.md 3.1절)
```

## S2 실행 (사용자가 돌릴 때)

> [정리 11-18] 이 절과 아래 '하네스를 SW 로 돌리기', 'IFW 하네스·Isaac 코드가 WS 를 찾는 방법' 은 S2 (11-17) 기록이다. 판·sync 는 IFW 를 쓰지 않고 (보관만, 삭제 승인 대기 — [12-03 정정] 11-18 사용자 승인으로 삭제됨, `docs/layout.md` (비공개) 경로 약어 표 IFW 행), `SW/harness` 는 attic 이다. 지금 명령은 위 블록과 `docs/layout.md` (비공개) 3.1절. 판 정리는 `H/stop_multi.sh <판 폴더>` (표식 있는 것만).

```bash
# 0. 620 에 남은 판 프로세스 0 인지 (IFW 판과 SW 판은 netns isfleet·포트 6101+·도메인 150+ 를 같이 쓴다 → 한 번에 하나)
docker exec -u isaac-sim isaac-sim-620 bash /isaac-sim/volume/work/isaac_fleet_ws/harness/multi/stop_multi.sh --all
# 1. 스냅샷 (호스트, tony — 620 이미지에 rsync 가 없다)
bash ~/docker/isaac-sim-620/volume/work/v2_ws/src/amr-gz-sim-example/isaac/ws/sync_src.sh --dry   # 볼 것만
bash ~/docker/isaac-sim-620/volume/work/v2_ws/src/amr-gz-sim-example/isaac/ws/sync_src.sh
# 2. 빌드 (컨테이너, 스냅샷 안의 build_ws.sh). 첫 전체 빌드 390 s (85 패키지, 기본 병렬 6 × -j2)
docker exec -u isaac-sim isaac-sim-620 bash /isaac-sim/volume/work/sim_ws/src/amr-gz-sim-example/isaac/ws/build_ws.sh
# 3. 확인
grep -E '^(start|check)' ~/docker/isaac-sim-620/volume/work/sim_ws/install/BUILD_INFO
#    stationary_hold_strings > 0 (11-16 cartographer 가 들어옴), libprotobuf 가 /lib/x86_64-linux-gnu/libprotobuf.so.32 (시스템 런타임. opt/protobuf_prefix 는 헤더·protoc 만 — IFW 판도 같은 so),
#    cartographer_node_mtime >= libcartographer.a mtime
bash ~/docker/isaac-sim-620/volume/work/v2_ws/src/amr-gz-sim-example/isaac/ws/sync_src.sh --verify
```

되돌리기: `MY_WS_DIR` 를 주지 않으면 IFW 하네스는 지금처럼 IFW 로 돈다 (IFW 는 아무것도 바뀌지 않음).

## S2 결과 (2026-11-17)

| 항목 | 값 |
|---|---|
| 스냅샷 | amhs `0e13a9b` + dirty 25 (diff sha256 `03f4a218…`), SR `layout` 깨끗, IFW 부분 7 묶음 + opt. 트리 sha 는 `SW/src/SYNC_INFO` |
| 빌드 | 85 패키지 성공, 실패 0, 390 s. 경고만 있는 패키지 7 (amr_bt_nodes 11, winros_bridge 3, cartographer_ros·replan_monitor·velocity_modifier 1). 선택 대상 `amr_sim_robots`·`amr_cad_description` 은 없어서 뺌 |
| install 패키지 목록 | IFW install 과 같다 (`ls` diff 는 `BUILD_INFO` 하나) |
| carto 짝 | `strings cartographer_node \| grep -c stationary_hold` = 7 (IFW 0). `libcartographer.a` 10:49:58 UTC < `cartographer_node` 10:52:54 UTC. 설치 `trajectory_builder_2d.lua:72` 에 `stationary_hold` |
| protobuf | CMakeCache: 헤더·protoc = `SW/opt/protobuf_prefix`, 라이브러리 = 시스템 `libprotobuf.so.32` (ldd 같음) |
| 경로 | `MY_WS_DIR=SW` 로 `sim_paths_print` 의 WS·AMHS·ISAAC_DIR·SIM_RUNS·CYCLONEDDS_URI 가 SW, `sim_paths_check` 통과. `AMENT_PREFIX_PATH`·`LD_LIBRARY_PATH` 에 IFW 0 개. SIM_H·SIM_V·SIM_LAUNCH 는 IFW/harness (의도) |
| 남은 IFW·v2_ws 참조 | `SW/isaac/ament_prefix/share/mobile_robot_description` → `/isaac-sim/volume/work/v2_ws/src/amhs/...` 절대 심링크 (`import_robot.py` 용, 판에서는 안 씀). **S4 (11-18) 에서 `SW/attic/261118_095223/isaac_ament_prefix` 로 은퇴** |
| 기준 판 lay2 (11-17) | IFW 하네스 + `MY_WS_DIR=SW` 로 R1·R2·R3·R8·R6·R7 (기준과 같은 길이) + R5 (5 분). 구조 실패 0 (허용 3: path_validator 바이너리 md5 = 빌드 경로 문자열, PREFLIGHT `SIM_BACKEND=isaac`), 동작은 R6 kit CPU 만 범위 밖 (187→144 %) → 원인 `SW/assets/amr_cad` 없음 (RTX 판 CAD visual payload 미해결). sync 에 assets 추가 뒤 2 분 판 IFW 186.8 / SW 186.9 %. 기록 `isaac_fleet_ws/docs/layout_1117/exec/S2_VERIFY.md` (비공개), 도구 `isaac_fleet_ws/measure/layout/run_scale_sw.sh` |

## 하네스를 SW 로 돌리기 (S2 동안: 하네스는 IFW/harness, WS 만 SW)

IFW 하네스의 WS 는 `harness/multi/paths.sh:20` `WS=${MY_WS_DIR:-<harness/..>}` 하나로 정해진다. 그래서 `MY_WS_DIR` 만 주면 된다.
`run_plan.sh`·`run_baseline.sh`·`launch_multi.sh` 는 paths.sh → `$WS/env.sh` → paths.sh 순으로 읽으므로 SW/env.sh 가 다시 `MY_WS_DIR`,
`AMHS_DIR`, `SIM_RUNS` 를 SW 로 고정한다.

```bash
# 기준 판 계획을 그대로 (계획 파일은 IFW/harness/multi/experiments/plans/ 의 것, @REPO@ 는 SW/src/amr-gz-sim-example 로 풀린다)
docker exec -u isaac-sim -e MY_WS_DIR=/isaac-sim/volume/work/sim_ws isaac-sim-620 bash -c \
  'cd /isaac-sim/volume/work/isaac_fleet_ws/harness/multi/experiments && bash run_plan.sh isf_scale_n2_v_cad_a_amcl'
#   → /isaac-sim/volume/work/sim_ws/results/runs/isf_scale_n2_v_cad_a_amcl/n2
# 경로 확인 (판 없이)
docker exec -u isaac-sim -e MY_WS_DIR=/isaac-sim/volume/work/sim_ws isaac-sim-620 bash -c \
  'source /isaac-sim/volume/work/isaac_fleet_ws/harness/multi/paths.sh; source $WS/env.sh; source /isaac-sim/volume/work/isaac_fleet_ws/harness/multi/paths.sh; sim_paths_print; sim_paths_check && echo PATHS_OK'
# 비교 (호스트)
python3 -I ~/docker/isaac-sim-620/volume/work/isaac_fleet_ws/measure/layout/compare_runs.py \
  ~/docker/isaac-sim-620/volume/work/isaac_fleet_ws/results/runs/isf_scale_n2_v_cad_a_amcl \
  ~/docker/isaac-sim-620/volume/work/sim_ws/results/runs/isf_scale_n2_v_cad_a_amcl \
  --path-prefix /isaac-sim/volume/work/isaac_fleet_ws --path-prefix /isaac-sim/volume/work/sim_ws \
  --allow-file ~/docker/isaac-sim-620/volume/work/isaac_fleet_ws/measure/layout/allow_s2.txt
```

### IFW 하네스·Isaac 코드가 WS 를 찾는 방법 (2026-11-17 조사)

| 곳 | 방법 | MY_WS_DIR=SW 일 때 |
|---|---|---|
| `IFW/env.sh:5` | `WS=/isaac-sim/volume/work/isaac_fleet_ws` 하드코딩 → `MY_WS_DIR`, `AMHS_DIR=$MY_WS_DIR/src/amhs`, `SIM_RUNS=$WS/results/runs`, opt `$WS/opt/cyclone_prefix` | 쓰지 않는다. paths.sh 가 `$WS/env.sh` = `SW/env.sh` 를 읽는다 |
| `IFW/build_ws.sh:12` | `WS=` 하드코딩, `cd $WS`, `--base-paths src`, `colcon.meta` 는 cwd 의 것 (기본 `--metas ./`) | SW 는 `isaac/ws/build_ws.sh` 를 쓴다 |
| `IFW/colcon.meta` | opt 절대경로 3 곳 (`/isaac-sim/volume/work/isaac_fleet_ws/opt/...`) | `colcon.meta.in` 의 `@OPT_DIR@` |
| `harness/multi/paths.sh:20-31` | `WS=${MY_WS_DIR:-harness/..}`, `SIM_REPO=$WS/src/amr-gz-sim-example`, `AMHS=${AMHS_DIR:-$WS/src/amhs}`, `ISAAC_DIR=$WS/isaac`, `SIM_RUNS=${SIM_RUNS:-$WS/results/runs}` | 모두 SW. `ISAAC_DIR` 는 env 로 못 바꾼다 → `SW/isaac` 가 있어야 한다 (sync_src.sh 가 IFW/isaac 를 뜸) |
| `paths.sh:64-70` sim_paths_check | `$WS/install/setup.bash`, `$WS/env.sh`, `$ISAAC_DIR/run_fleet.sh`, `SIM_RUNS` 가 `$WS` 안 | SW 빌드 뒤 통과해야 한다 |
| `harness/simpaths.py:24-29` | `WS = $MY_WS_DIR or harness/..`, `REPO = WS/src/amr-gz-sim-example`, `AMHS = $AMHS_DIR or WS/src/amhs`, `SIM_RUNS = $SIM_RUNS or WS/results/runs` | SW (env 로) |
| `launch_multi.sh:45` | code_md5 에 `$WS/harness/launch/isaac_field_stack.launch.py` | `SW/harness` 스냅샷의 md5 (IFW 와 같은 내용). code_md5 는 허용 차이 목록에 있다 |
| `launch_multi.sh:271` | carto 판 `ISF_CARTO_PBSTREAM=${…:-$WS/maps/net_grid34_carto.bag.pbstream}` | `SW/maps` 스냅샷 |
| `launch_multi.sh:288`, `isaac_field_stack.launch.py:448`, `isaac_simulation.launch.py:247` | launch 는 `SIM_LAUNCH` = 하네스 폴더 / `__file__` 기준 | IFW/harness/launch 를 쓴다 |
| `isaac_cartographer_localization.launch.py:38,106,112,128` | `_WS = __file__/../..` → `carto/config/sim_window1.lua`, `results/carto_lua` (SIM_EFFECTIVE_DIR 이 없을 때만), `harness/isaac_scan_restamp.py` | **IFW** 를 읽는다 (읽기만). SIM_EFFECTIVE_DIR 는 launch_multi 가 판 폴더로 준다 |
| `isaac_simulation.launch.py:316` | pbstream 기본값 `__file__/../../maps` | IFW/maps (인자가 오면 무시) |
| `isaac/run_fleet.sh:10` | `CYCLONEDDS_URI=${CYCLONEDDS_URI_FIELD:-/isaac-sim/volume/work/v2_ws/src/amhs/...}` | launch_multi 가 `CYCLONEDDS_URI_FIELD=$CYCLONEDDS_URI` (SW 스냅샷) 를 준다 |
| `isaac/run_fleet.py:54` | (S4 11-18 전) `V2 = /isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example/...` (`--world-sdf` 기본값만). S4 뒤 `_sim_pkg_dir()` (env·상대경로) | launch_multi 가 `--world-sdf` 를 늘 준다 |
| `isaac/run_fleet.py:204,269-272` | 자산은 `HERE` (= `ISAAC_DIR`) 기준 | `SW/isaac` 스냅샷의 자산 |
| `harness/multi/smoke_modes.sh:11`, `carto/run_harness_check.sh:8`, `measure/run_scale.sh:17` | `WS=` / `CWS=` IFW 하드코딩 | **SW 로 못 돌린다** (S4·S5 에서 env 로). 기준 판은 `run_plan.sh` 로 직접 |

## S5 에서 할 일 (지금은 메모만)

- **D6 merger**: sim 도 amhs `three_scan_merger_ros2/launch/scan_merger.launch.py` 를 그대로 include 한다 (노드 이름 `scan_merger_node`, yaml 미적용 → `min_height 0.0`). 지금 sim (`mobile_robot_gz_sim/launch/simulation.launch.py:234-235`, IFW `isaac_simulation.launch.py` 같은 자리) 은 `three_scan_merger_node` 로 띄워 yaml 이 먹는다. 바꾸면 `ros2 param get /scan_merger_node min_height` = 0.0 이어야 하고, compare_runs 의 `r*.log 노드` 에서 이름이 바뀌는 것이 예상 차이다. `use_sim_time` 은 그 launch 에 인자가 없으므로 `SetParameter` 로 덮는다 (S9 GroupAction 과 같은 확인 필요). 현장 이름 불일치는 `docs/TODO_FIELD.md` (비공개) 2절.
- **D1 respawn**: field_stack 의 `node()` 헬퍼 (`field_stack.launch.py:535-543`, IFW `isaac_field_stack.launch.py` 같은 헬퍼) 에서 velocity_modifier, winros_bridge 의 `respawn=True` 를 뺀다 (amhs launch 에 없음). 다른 노드는 각자의 현장 launch 를 따르는지 노드 단위 감사 (계획서 3.2절) 로 본다. 바뀌면 compare_runs 의 `respawn_total` 은 0 그대로, 대신 노드 사망이 곧 정지가 된다. 현장 TODO 는 `docs/TODO_FIELD.md` (비공개) 1절.

## 위험 (S2 를 돌리기 전에 알 것)

- IFW 판과 SW 판의 잠금이 다르다 (`$WS/.locks`). netns·포트·도메인은 같으므로 **둘을 동시에 띄우면 섞인다**. 한 번에 하나, 판 사이 `stop_multi.sh --all`.
- `sync_src.sh` 의 "판 도는 중" 검사는 `/proc/*/environ` 을 읽는다. 호스트 tony 는 uid 1234 프로세스의 environ 을 못 읽으므로 **호스트에서 돌리면 이 검사가 사실상 꺼진다**. 판이 없을 때 sync 한다.
- `rsync -rlt --no-perms` 로 모드를 옮기지 않는다 (ACL 마스크 보존). 실행 비트는 원본을 따른다.
- 스냅샷은 출처의 **gitignored 파일도** 그대로 뜬다 (`map.cfg`, `common_ammr.yaml`, `run_all_auto.sh` 는 sim 이 읽음, 해시 기록). `assets/maps/*.pbstream` 같은 큰 ignored 파일도 들어온다.
- S2 판은 11-16 amhs 와 SR `3282b2a` (IFW 사본보다 96 파일 다름) 를 같이 들여온다. 구조 차이가 나면 둘 중 어느 쪽인지 따로 봐야 한다.
- carto 판 (R5) 은 cartographer launch 가 IFW 의 `carto/config`, `isaac_scan_restamp.py` 를 읽는다 (읽기만). 11-16 cartographer 와 sim lua 짝은 0장대로 "기동 OK, hold 꺼짐" 이어야 한다.
