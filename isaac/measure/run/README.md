# isaac/measure/run·static — 판 드라이버·dry·정적 검사

- 11-18 정리 단계에서 IFW `measure/layout` 의 드라이버를 옮겼다. 원본은 history (`docs/history/README.md` (비공개)).
- 경로는 env·자기 위치로 찾는다. 옛 작업 공간 경로를 부르지 않는다. 출력은 저장소 밖 `SW/results/...`.
- sync 의 `measure` 부분이 `SW/measure/{run,static}/` 로 배포한다. 판은 **배포본**으로 돌린다 (스냅샷과 같은 판본).

## run/

| 파일 | 어디서 | 하는 일 | 옛 위치 (IFW `measure/layout/`) |
|---|---|---|---|
| `run_scale.sh <계획> <isaac\|gz> [N]` | 호스트 tony | 판 하나: 사전 점검 (표식·gz 0, 620 프로세스)·유휴 배경·표본기·판 전후 `--verify`·판 중 검사·check_run/analyze (Isaac) 또는 analyze_run/pf_gate (gz). `VALIDATE=1` 기록기, `MERGER_PROBE=1`, `REAR_PROBE=1` ([S5b]). 출력 `SW/results/scale/<계획>/` | `s5g/run_scale_s5g.sh` |
| `validate_helper.sh <계획> <N> <백엔드>` | 컨테이너 (run_scale 이 붙임) | carto 판 `loc_logger`·`node_cpu` 기록기 | `s5g/validate_helper_s5g.sh` |
| `merger_probe.sh <판> <출력>` | 컨테이너 (run_scale 이 부름) | 판 중 merger 이름·min_height·라이다 TF (`--no-daemon`). 출력 `SW/results/scale/<계획>/probe.txt` (비공개) | `s5h/merger_probe.sh` |
| `rear_probe.sh <계획> <N> <백엔드>` | 컨테이너 (run_scale 이 `REAR_PROBE=1` 이면 붙임) | [S5b] r1 도메인에 `validate/rear_rec.py` (tf·odom·model·scan·local costmap) → 판 뒤 `validate/rear_stats.py`. 출력 `SW/results/scale/<계획>/{rear_r1/,rear_stats.json,rear_probe.log}` (판 폴더에 쓰지 않음). 지표용 — CPU 판정 판에는 붙이지 않는다 | (새) |
| `dry_run.sh <이름표> <H> <계획>...` | 컨테이너 | dry 판 (띄우지 않음). 출력 `SIM_DRY_ROOT` (기본 `SW/results/dry`)/<이름표>. **이미 있으면 거부** (옛 판은 `rm -rf`) | `s5/dry_run.sh` |
| `dry_check.py <dry 폴더> <계획> [rc]` | 컨테이너 (dry_run 이 부름) | [S9 T2] 계획 하나 판정: `DRY_CMDS` 있음, `world` 줄 1, `robot` 줄 = `robots.json`, `launch.log` `dry 끝`·`중단` 없음, queue.log `launch_multi rc` 0. `rc.txt` 줄 = `<계획> rc=<run_plan> lm_rc=<…> dry=OK\|FAIL(이유)`, FAIL 이 있으면 dry_run rc 1 (옛 `rc=` 는 run_plan rc 라 launch_multi 가 멈춰도 0) | (새) |
| `step_check.sh <이름표> <기준>` | 호스트 tony | commit 뒤: sync (`SYNC_SKIP_AM=1`)·`--verify`·dry 셋 (Isaac R1·R5, gz R4)·기준과 `dry_diff`·launch `--show-args`. 기록 `STEP_LOG` (기본 `SW/results/measure/step`) | `s5g/step_g.sh` |
| `tf_probe.sh <판> <출력> <isaac\|gz> <amcl\|cartographer> [gz_partition]` (+ `rd_dump.py`) | 컨테이너 (판 도중 한 번) | [S9 T3] 로봇마다 `/tf_static`·`/robot_description`·`sim_monitor --check`·`view_frames` (gz `gz model`). 판 폴더에 쓰지 않음 (출력이 판 폴더 안이면 rc 2), env.sh 는 자기 위치에서 | PRIV `history/measure_layout/s8/tools/` (사본 그대로 둠) |
| `maps_probe.sh <판> <출력 파일>` / `--field [출력 파일]` | 컨테이너 (판 도중 한 번) / 현장 PC (사용자 손, 이 파일 하나만 복사) | [S9 항목 4] `/proc/<pid>/maps` 의 `.so` 전부 (경로·realpath·sha 앞 16)·`LD_PRELOAD`·`LD_LIBRARY_PATH` sha·cmdline. 대상 comm `controller_serv` (비조합)·`component_conta` (조합, 현장 기본; `MAPS_COMM` 으로 바꿈). sim 은 environ `ISF_RUN=<판>` 인 PID 만, field 는 comm 만. 읽기만, `pgrep -f` 안 씀, 출력이 판 폴더 안이면 rc 2, PID 0 이면 rc 1. 대조는 `compare/maps_diff.py` | (새) |
| `ifw_scan.sh [이름표]` | 호스트 tony | 호스트·컨테이너 `/proc` 의 cmdline·environ·cwd·root·exe·fd·maps 에서 옛 작업 공간 이름 (`SCAN_PAT`) 을 센다. 읽기만. rc 0 = 0 개 | (새) |

env: `SIM_WORK`, `SW` (호스트 sim_ws), `CSW` (컨테이너 sim_ws), `SIM_SR`, `SIM_CONTAINER` (기본 `isaac-sim-620`), `SIM_MEASURE_OUT`, `SIM_DRY_ROOT`.

예

```bash
# 판 (호스트). 계획은 SR 에서 gen_plan.py → commit → sync_src.sh 뒤
VALIDATE=1 bash ~/docker/isaac-sim-620/volume/work/sim_ws/measure/run/run_scale.sh isf_scale_n1_s5gon_cad_a_carto isaac
# 비교 (컨테이너)
docker exec -u isaac-sim isaac-sim-620 bash /isaac-sim/volume/work/sim_ws/measure/compare/cmp_runs.sh <단계> <이름> <A> <B> <허용|->
# commit 뒤 dry 확인 (호스트)
bash ~/docker/isaac-sim-620/volume/work/sim_ws/measure/run/step_check.sh d_<새 이름표> d_<기준 이름표>
```

## static/

| 파일 | 하는 일 | 옛 위치 |
|---|---|---|
| `run_static.sh <이름표> [lua 폴더]` | 컨테이너. carto 인자 정적 검사 다섯 (+ gz 하네스) 과 launch respawn·merger 검사 (isaac·gz). 출력 `SW/results/measure/static/static_<이름표>.txt` (비공개). 임시 폴더는 `/tmp` 에 만들고 지운다 (옛: 0700 tmp 폴더가 남았다) | `s5g/run_static.sh` |
| `carto_static_check.py` | `field_stack` → `simulation` → gz carto launch 인자·노드 파라미터 | `s5g/` |
| `launch_static_check.py` | `_field_nodes` respawn·delay, merger Node 이름 | `s5h/` |
| `launch_inventory.py <launch> [K:=V…] --out <json>` / `--diff A B [--expect-diff 노드:필드,…]` | [S9 항목 3, 설계 T5] 컨테이너 (ROS env, `SIM_EFFECTIVE_DIR`·`TMPDIR` 은 임시 폴더). 프로세스 없이 launch 를 따라가 Node 마다 속성 (emulate_tty·respawn·ros_arguments·remap·env_delta) 과 effective params (전역 `-p` → 파일 → dict 를 노드 이름으로 풀어 합침) 를 JSON 으로. `--diff` 는 전달 방식 (`param_sources`) 을 빼고 대조 (rc 1 = 다름) | (새) |

옮긴 뒤 확인 (11-18, 판 0): `run_static.sh` 출력이 옛 `s5g/log/static_d32.txt` (비공개)·`s5h/log/static_sw_{isaac,gz}.txt` (비공개) 와 같다 (임시 폴더 경로만 다름).
