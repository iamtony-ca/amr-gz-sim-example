# isaac/measure/compare — 판 비교·분석 도구

- 11-18 정리 단계에서 IFW `measure/layout` 의 일반 도구를 옮겼다. 원본·옛 출력은 history 에 있다 (`docs/history/README.md` (비공개)).
- 경로는 env·자기 위치로 찾는다 (`measure_paths.py`). 옛 작업 공간 경로를 굳혀 두지 않는다.
- sync 의 `measure` 부분이 `SW/measure/compare/` 로 배포한다. 판 비교는 그 배포본을 컨테이너 isaac-sim 으로 돌린다 (판 파일 일부가 0600).
- 출력은 저장소 밖: `${SIM_MEASURE_OUT:-SW/results/measure}/<단계>/cmp/`.

| 파일 | 하는 일 | 옛 위치 (IFW `measure/layout/`) |
|---|---|---|
| `cmp_runs.sh` | 묶음: code_md5 허용 (git) + `compare_runs.py` + `extra_metrics.py`. 인자 `<단계> <이름> <A> <B> <허용|->` | `dev30b/cmp_dev30b.sh` (= `s5/cmp_s5.sh`·`s5h`·`s5g` 사본) |
| `compare_runs.py` | 두 판의 구조 (정규화한 RUN_INFO·launch.log 등) 와 동작 (완주·사망·RTF 등) 비교 | `compare_runs.py` |
| `code_md5_allow.py`, `code_md5_allow_s5.py` | 두 판 commit 의 git diff 로 code_md5 허용 줄을 만든다 | `s5/` |
| `extra_metrics.py` | 620 cgroup CPU·sim RTF (판정), cpu1m (기록) | `s5/` |
| `beh_only.py` | 동작만 비교 (구조 파일을 잃은 기준 판용) | `s5/` |
| `per_min.py`, `mem_trend.py` | 30 분 판: 분당 값·같은 구간, RSS 추세 | `dev30/` |
| `scatter.py` | 같은 판 2 회째 흩어짐 표. 짝은 `--pairs <json>`, B 쪽 입력은 `--cmp-dir` | `dev30b/` (짝이 고정 목록이었다) |
| `loc_bins.py`, `hold_stats.py` | carto 위치 오차 구간·점프, hold 수·오차·drift | `dev30b/`, `s3/` |
| `dry_diff.py`, `dry_pair.py` | dry 판 두 묶음 비교 (뿌리 `SIM_DRY_ROOT`, 기본 `SW/results/dry`) | `s5/`, `dev30b/` |
| `allow/gz_partition.txt` | gz 판끼리: `gz_partition` 값 (판마다 pid) | `dev30b/allow_dev30b_gz.txt` (비공개) |
| `allow/s5b_odom2d_on.txt` | [S5b] `SIM_ODOM_2D` 켬 (B) 대 끔 (A): modes `odom_2d`·`mode_args`, isaac_args, gz `odom_2d(_src)`, PREFLIGHT env, launch.log modes·월드 기동 줄. mode_args·isaac_args 는 B = A + ` --odom-2d` 인지 손으로 본다 | (새) |
| `allow/s6_simple.txt`, `allow/s6_simple_gz.txt` | [S6] `SIM_ROBOT=simple` (B) 대 cad (A) / gz legacy: modes `robot`·`mode_args`, isaac_args, gz `robot=simple`, PREFLIGHT `SIM_ROBOT`, launch.log modes·월드 기동 줄. `_gz` 는 + gz_partition. mode_args·isaac_args 는 B = A 의 `--robot-model cad` → `simple` 인지 손으로 본다 | (새) |
| `allow/s7_cad_gz.txt` | [S7] gz 판끼리 `SIM_ROBOT=cad` (A) / simple (B) / legacy: RUN_INFO `robot=cad …`·`robot=simple`, PREFLIGHT `SIM_ROBOT`·`SIM_CAD_GZ_DIR`·`SIM_GZ_CAD_COLLISION`·`SIM_GZ_CAD_SCANBAND`, gz_partition | (새) |
| `allow/s8_rsp_v5.txt` | [S8] `SIM_RSP=v5` 대 같은 계획 rsp=sim: RUN_INFO `rsp=v5 …` 토큰 다섯, PREFLIGHT `SIM_RSP`, launch.log `[S8] … 센서 자세 대조 N PASS` 줄. gz 는 `gz_partition.txt` 도 같이 | (새) |
| `allow/s9_common_ammr.txt` | [S9 항목 1] common_ammr = 현장 default + delta (c1) 뒤 판 대 c1 전 판: RUN_INFO `common_ammr …` 토큰 아홉, AMHS_DEVIATION 로봇마다 `DELTA r<mid>/common_ammr.yaml robots_sim …` 한 줄. `r*/common_ammr.yaml`·effective 는 같아야 한다 (허용 없음) | (새) |
| `allow/s9_carto_p2l.txt` | [S9 항목 2] `SIM_CARTO_P2L=1` (carto 판) 대 같은 계획 끔: RUN_INFO `carto_p2l=1 …` 토큰 넷, PREFLIGHT `SIM_CARTO_P2L`, launch.log `[S9] SIM_CARTO_P2L=1 …` 줄·감사 요약 줄 (선언된 차이 로봇마다 +1), AMHS_DEVIATION scan SIM 2 줄 빠짐·DECL 한 줄, effective `carto_p2l.json`·scan 토픽 두 키, 노드 `pointcloud_to_laserscan_node`. 다른 effective 키·노드는 같아야 한다 | (새) |
| `allow/s9_field_include.txt` | [S9 항목 3] `SIM_FIELD_INCLUDE=1\|ac` (7f16537..b0e325d 판은 빈값 = ac, [dflt2] 빈값 = 0) 판 대 재선언 판: RUN_INFO `field_include=… include=… redeclare=… shas=… set_parameter=use_sim_time changed_keys=0` 토큰, PREFLIGHT `SIM_FIELD_INCLUDE`, launch.log `[S9] SIM_FIELD_INCLUDE=…` 줄·감사 요약 줄 (로봇마다 +1), AMHS_DEVIATION DECL 한 줄, `effective_r*/field_include.json`. 다른 effective·노드 이름은 같아야 한다 | (새) |
| `maps_diff.py <A> <B> [--expect-only-a 이름,…] [--expect-env]` / `--verdict <기록>` | [S9 항목 4] `run/maps_probe.sh` 기록 두 개 대조 (PID 를 comm·node 로 짝, `.so` realpath·sha, `LD_PRELOAD`). `RESULT SAME\|EXPECT\|DIFF`, rc 1 = DIFF. `--verdict` 는 한 기록 (현장 F38 파일) 의 controller 묶음 `.so` 출처를 `fork`·`deb`·`amr`·`mixed`·`absent` 로 | (새) |
| `allow/s9_nav2_launch.txt` | [S9 항목 4] `SIM_NAV2_LAUNCH=amhs` 판 대 같은 계획 copy (기본): RUN_INFO `nav2_launch=amhs …` 토큰 아홉 (`ldd_pgc` 는 c2-4 뒤), PREFLIGHT `SIM_NAV2_LAUNCH`, launch.log `[S9] SIM_NAV2_LAUNCH=amhs …` 줄·감사 요약 줄 (로봇마다 +1), AMHS_DEVIATION DECL 한 줄, `effective_r*/nav2_launch.json`. effective·노드 목록은 같아야 한다. controller_server 환경 차이는 `maps_diff.py` 로 | (새) |
| `allow/o2d_off_repro.txt` | [odom2d 기본 켬 11-19] 옛 판 재현 (`SIM_ODOM_2D=0`) 대 옛 기본 끔 판: PREFLIGHT `INFO env SIM_ODOM_2D=0` 한 줄만 (인자·modes 줄은 같아야 한다) | (새) |
| `allow/d2_old_repro.txt` | [dflt2 11-20] 옛 판 재현 (`SIM_RSP=sim SIM_NAV2_LAUNCH=copy SIM_CARTO_P2L=0`, s9 판이면 + `SIM_FIELD_INCLUDE=ac`) 대 옛 판: PREFLIGHT env 줄만. 새 기본 판 (빈값 = v5·amhs·carto p2l 1) 대 옛 기본 판은 `s8_rsp_v5.txt` + `-- --allow-file allow/s9_nav2_launch.txt` (+ carto `allow/s9_carto_p2l.txt`, 7f16537..b0e325d 판이면 `allow/s9_field_include.txt`, gz `allow/gz_partition.txt`) |
| `allow/d2_p2l_nav2.txt` | [dflt2 11-20] carto 판에 `SIM_CARTO_P2L=1` 과 `SIM_NAV2_LAUNCH=amhs` 가 같이 켜지면 RUN_INFO 의 둘째 `field_keys=` 가 `field_keys#2` 로 세진다 (`compare_runs.py` `run_info_items`). 그 한 줄 (`field_keys#2=0`, nav2_launch 줄). `s9_carto_p2l.txt` + `s9_nav2_launch.txt` 와 같이 준다 | (새) |
| `allow/d2h_carto_tf_field.txt` | [F29 11-23] `SIM_CARTO_TF=field` (carto 판) 대 같은 계획 끔: RUN_INFO `carto_tf=field …` 토큰 (따옴표 없는 값)·localization 줄 `lua_sha`·`delta_sha`·isaac_args, PREFLIGHT `SIM_CARTO_TF`, launch.log `[F29]` 줄·월드 기동·cartographer lua 결과·감사 요약 줄 (선언된 차이 로봇마다 +1), AMHS_DEVIATION DELTA 2 줄 빠짐·DECL `delta=none` 한 줄, effective lua 삽입 블록 줄·meta.json delta 줄만 (base·extras 줄은 같아야 한다). isaac_args·월드 기동 줄은 B = A + ` --no-odom-tf --odom-child-frame base_link` 인지 dflt2h `summ.py` 가 Isaac 짝에서 검사 (gz 짝에서 걸리면 FAIL) | (새) |
| `allow/d2h_carto_tf_field_gz.txt` | [F29 11-23] 위 파일과 같이 **gz 짝에만**: RUN_INFO `spawn_robot_md5` (sim_code_md5 밖)·`phys_urdf_sha256` (child_frame_id 한 줄 — phys.urdf diff 로 따로 판정). Isaac 짝에는 주지 않는다 (Isaac 물리 urdf 가 바뀌면 FAIL 로 남게) | (새) |
| `allow/s5_isaac_vs_pre_s5.txt` | 기준이 S5 전 Isaac 판일 때 (예 R6b `s4rb`) 의 구조 허용 | `s5/allow_s5_isaac.txt` (비공개) |

env (`measure_paths.py`): `SIM_WORK` (W), `SIM_SW`, `SIM_SR`, `SIM_MEASURE_OUT`, `SIM_DRY_ROOT`.

옮긴 뒤 확인 (11-18, 판 0): `cmp_runs.sh` 로 dev30 대 dev30b n2·gz 를 다시 냈다. txt·json·code·extra 가 옛 출력과 같다 (`<WS>` 접두 목록 한 줄만 다름: 옛 IFW 접두가 빠짐). `scatter.py` (옛 짝 목록을 pairs JSON 으로) 출력이 바이트 그대로 같다. `dry_diff.py` 는 옛 결과와 같다 (SAME).
