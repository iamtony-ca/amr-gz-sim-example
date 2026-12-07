# 복수대 검증 하네스 — 실제 로봇 여러 대 + 릴레이 관제

`CHANGE_STATUS.md` (비공개) 8장의 구성안을 구현한 것. **1대 검증은 지금까지처럼 현장과 동일한
전체 노드로, 복수대는 fleet_decision 이 목적이므로 cartographer→AMCL, monitoring·RViz 만
끄고 나머지는 전부 켠다** (사용자 결정, 2026-09-18).

## 구성

```
gz 월드 1개 (gz_world.launch.py)          ← gz transport 는 도메인과 무관, 모델별 토픽 접두사 /r<mid>
 ├ r2 : field_stack.launch.py  ROS_DOMAIN_ID=43  winros 포트 5001~5004  my_machine_id=2
 └ r1 : field_stack.launch.py  ROS_DOMAIN_ID=44  winros 포트 5011~5014  my_machine_id=1
netns fleet : fleet_relay_server.py  ← 각 로봇의 ONLINE(자세)/STATUS/PATH 를 받아 다른 로봇에 NEIGHBORDATA 로 되쏨
```

- **도메인 분리**: 현장 코드가 `/cmd_vel`, `/plan` 같은 절대 토픽을 쓰므로 네임스페이스 대신
  로봇마다 `ROS_DOMAIN_ID` 를 다르게 준다 (현장도 로봇마다 다르다).
- **gz 토픽 접두사**: xacro `gz_prefix` 인자 → `/r1/cmd_vel`, `/r1/f_scan` …. `spawn_robot.launch.py`
  가 접두사에 맞춘 브리지 yaml 을 생성해 ROS 쪽은 `/cmd_vel`, `/f_scan` 그대로.
- **winros 포트**: winros_bridge 가 `INADDR_ANY:포트` 에 bind 하므로 같은 호스트에서는 로봇마다
  포트가 달라야 한다. IP 는 같아도 된다 → netns 는 관제 하나만.
- **로봇 정체성**: 로봇별 `common_ammr.yaml` 사본(`my_machine_id` 만 다름). CFG-1 수정 덕에
  이 파일 하나로 costmap 두 곳·path_validator 에 다 반영된다.
- **monitoring 세트는 전부 안 띄운다** (사용자 확정). `with_monitoring` 기본 False.
- **위치추정**: `launch_multi.sh` 는 일단 `localization:=amcl` 로 띄운다. **AMCL 과 cartographer 를
  같은 조건에서 재서 가벼운 쪽을 기본으로** 정한다 (사용자 결정). 아직 실측 없음.
  - [S5 d3 11-18] 지금: `SIM_LOCALIZATION=amcl|truth|cartographer` (계획 `#env`, 비우면 amcl). cartographer 는 Isaac·gz 둘 다 —
    pbstream (기본 `$WS/maps/net_grid34_carto.bag.pbstream`) + 현장 포크 init pose = 스폰, lua 는 `carto_lua.py` 가 판마다 만들고 짝 검사
    (`<판>/CARTO_LUA`, `RUN_INFO` localization 줄). gz 는 scan restamp 없음 (0 고정). 계획 예: `s5g_gz_n1_carto`.
- **AMCL 초기 자세**: 스폰 위치(`x_pose/y_pose/yaw`)로 `initial_pose` 를 덮는다.

## 순서

```bash
source paths.sh; M=$SIM_RUNS/manual/multi   # 아무 빈 폴더 (gen_robot_cfg 출력). [11-05 이식] 예전 표기 <scratchpad>/multi
python3 gen_robot_cfg.py --out $M --robot 2:-4.0:2.0:3.14159 --robot 1:-11.0:2.0:0.0
bash launch_multi.sh $M --route 2:P3,P2 --route 1:P2,P3        # 정면 대향 (y=2 통로)
#   ... 관찰 ...
bash stop_multi.sh $M
```

`--route MID:P1,P2,...` 의 waypoint 이름은 `fake_fleet_server.WAYPOINTS`.

## 릴레이 관제가 하는 일 (`fleet_relay_server.py`)

| 방향 | 메시지 | 주기 | 내용 |
| --- | --- | --- | --- |
| 관제→로봇 | ONLINE 7777 (base) | 10 Hz | 자세 요청 → 응답 x,y,theta f64 |
| 관제→로봇 | STATUS 8000 (base+1) | 10 Hz | nav 상태 60 B (stcon 으로 응답) |
| 관제→로봇 | PATH 8035 (base+1) | 5 Hz | `plan_truncated_short` 요청 → 8036 응답 (u32 개수 + Pose2D×N) |
| 관제→로봇 | NEIGHBORDATA 8034 (base+1) | 5 Hz | **다른 로봇들**의 자세·phase·경로(최대 10점) |

- phase 매핑: driving→3 MOVING, pause→15 PAUSE, path_search→1, reached→4, 그 외 0.
- 자세가 1 초 넘게 안 오면 그 로봇은 이웃으로 알리지 않는다 (받는 쪽 TTL 로 사라짐).
- **abort → 우회**: STATUS 의 abort 비트를 보면 reset 뒤, 목표와 직전 목표를 뺀 waypoint 중
  현재 위치에서 가장 가까운 것을 경유해 다시 보낸다 (`[DETOUR]` 로그).

## 오프라인으로 검증한 것 (2026-09-18, 롱런 3차가 스택을 점유하는 동안)

| 대상 | 방법 | 결과 |
| --- | --- | --- |
| xacro `gz_prefix` | `xacro ... gz_prefix:=/r1` | 7개 토픽이 `/r1/...`, 인자 없으면 원래대로 |
| `spawn_robot` 브리지 yaml | `_bridge()` 를 컨텍스트로 호출 | `/cmd_vel <- /r1/cmd_vel` 등 8개 + `/clock`, `/model/r1/pose` |
| `simulation.launch` `start_gz` | 조건식 평가 | False 면 xacro·gz 서버 핸들러·GUI 전부 꺼짐, True 면 켜짐 |
| `field_stack` 로봇별 인자 | `_nav2_params/_field_nodes/_path_validator` 를 컨텍스트로 호출 | r1 파일 → costmap `self_machine_id` 1, amcl initial_pose 스폰 위치, path_validator 1, fleet_decision `my_machine_id` 1, winros 파일 r1 것. 노드 목록 9개 + path_validator |
| `make_sim_params` | `build(common_file=..., extra_overrides=...)` | 위와 동일, 인자 없으면 기존(2) |
| `gen_robot_cfg.py` | 2대 생성 | 포트 5001/5011, 도메인 43/44, 중복 없음 |
| **릴레이 관제** | winros_bridge 흉내 응답기 2개(호스트, 포트 5021/5031) + 릴레이(netns fleet) 실제 UDP | 두 로봇 자세·STATUS·경로 수신, 이웃 릴레이 양방향 93/93 패킷(5 Hz), **abort → reset → 우회 2점 경로 → 도착**, 전 구간 완료 |

## 2대 실기동 결과 (2026-09-18 08:05~08:35, 롱런 3차 종료 후)

**하네스는 끝까지 동작한다.** 한 gz 월드에 r2(도메인 43)·r1(도메인 44) 스폰, 로봇별 브리지
(`/cmd_vel <- /r1/cmd_vel` …), 두 도메인 모두 `/scan` 12.5 Hz·`/odom` 28 Hz, AMCL `map->odom`,
map_server 지도 로드, winros 포트 5001/5011 분리 bind, 릴레이가 두 로봇의 ONLINE 자세·STATUS·
경로를 받아 서로에게 5 Hz 로 NEIGHBORDATA 전달(각 도메인 `/multi_agent_infos` 5.0 Hz, r2 코스트맵에
agent 1 칠해짐 확인), 주행 명령·abort→우회 재전송까지 확인. 프로세스 사망 0, footprint WARN 0.

**AMCL 로 확정**: 2대 동시에 amcl 각 3.5 % (정지 상태 표본) vs 1대 cartographer 14~18 %.

**첫 시나리오(정면 대향, 서로의 목표 지점에서 출발)에서 본 것 — 복수대 캠페인의 첫 항목**:
두 로봇 모두 `ComputeValidatedPathSyncAction` 의 **403(Detour, 기준선 이탈 > 1.6 m)** 으로
경로가 거부되어 recovery → abort 를 반복했다 (r2 23회, r1 17회). id 1 인 r1 의 경로가 r2 의
코스트맵에 예약으로 칠해지고(`ignore_higher_machine_id_path`), r1 은 r2 몸체를 돌아가야 해서
양쪽 다 우회비를 넘긴다. **agent 대기 로직(HIT/TYPE_9/10)에는 닿지도 못하고 경로 검증 단계에서
서로 막힌다.** 1대 롱런 3차에서는 403 이 2시간에 8회뿐이었다. 시나리오가 극단적이긴 하지만
현장에서 좁은 통로 정면 대향이면 같은 일이 난다. 시나리오를 "교차로 진입 / 뒤따르기 /
넓은 곳에서의 대향" 부터 다시 짜고, 403 과 양보 로직의 우선순위를 정하는 것이 복수대 검증의
첫 질문이다.

## 첫 기동에서 당한 함정 (전부 고쳐 둠)

| 함정 | 증상 | 수정 |
| --- | --- | --- |
| ros_gz_bridge yaml 규약 | `topic_name` 과 `gz_topic_name` 을 같이 쓰면 "mutually exclusive" 로 항목 전체 거부 → gz 토픽은 있는데 ROS 에 아무것도 안 옴 | `ros_topic_name` + `gz_topic_name` 으로 생성 |
| gz 월드를 따로 띄우면 로봇 메시 경로 없음 | 서버·GUI 가 `model://mobile_robot_description/...` 을 못 찾음 (충돌은 프리미티브라 물리엔 영향 없음) | `gz_world.launch.py` 가 description 경로를 GZ_SIM_RESOURCE_PATH 에 추가 |
| rcl 파라미터 우선순위 | 현장 nav2_params 의 `map_server: yaml_filename: ""`(노드 이름 명시)가 nav2_bringup 이 뒤에 넘긴 `/**` 와일드카드 경로를 **파일 순서와 무관하게** 이김 → AMCL "Waiting for map" | `field_stack` 이 병합 params 의 map_server 블록에 경로를 직접 주입 |
| AMCL 지도 원점 | `depot.yaml` 원점(-7.14,-7.83)이 `depot_carto.yaml`(-13.31,-8.24)과 달라 waypoint 가 지도 밖 → 플래너 303/304 | 두 트랙 모두 `depot_carto.yaml` |
| 로봇이 올려보내는 경로의 쓰레기 값 | 유효 경로가 없을 때 Pose2D 에 inf 나 1e308 → 격자 변환 OverflowError 로 릴레이 스레드 사망 (본체는 살아 포트만 잡음) | `sane()` 로 ±1e4 m 밖 값 버림 + 릴레이 루프 예외 격리 |
| 릴레이 죽은 줄 알고 재기동 | 스레드만 죽고 본체가 포트를 잡고 있어 `Address already in use` | netns 안 프로세스를 pid 로 죽이고 재기동 |
| `pgrep -f <스크립트명>` 자기 셸 | 명령줄에 같은 문자열이 있어 셸이 exit 143/144 | `pgrep -f '^python3 .*이름'` 처럼 앵커를 둘 것 |

## 교행 통로 시나리오 (S6~, 2026-09-18 11:28~)

현장의 1.9 m 통로는 **두 대가 교행하는 통로**다 (사용자 정정). 통로 한가운데에 waypoint 한 줄을 두면
대향 로봇이 만나 한쪽이 abort 되는 S3 가 재현될 뿐이다. 입구마다 차선별 waypoint 를 2개씩 두어
로봇이 벽 쪽 차선을 타게 한다 (우측통행: 서행(180°)은 +y 차선, 동행(0°)은 -y 차선).

```
python3 build_corridor.py --x0 -9.5 --x1 -5.5 --y 2.0 --width 1.9      # 벽 (gz 월드 뜬 뒤, 첫 주행 전에!)
bash launch_multi.sh $M --wp EN:-4.6:2.475:180 --wp WN:-10.4:2.475:180 \
     --wp WS:-10.4:1.525:0 --wp ES:-4.6:1.525:0 \
     --route 1:WN,P3,WS,ES,P2,EN --route 2:ES,P2,EN,WN,P3,WS --loops 0
python3 pose_logger.py --out $M/poses.log --robot r1 --robot r2      # gz 폴링 2 Hz, map 좌표
python3 crossing_report.py $M [--since HH:MM:SS]                     # 교행 횟수·몸체 간격·차선 이탈
```

- 스폰: r1 EN(-4.6,2.475,180) / r2 WS(-10.4,1.525,0) → 첫 구간부터 통로 안에서 만난다.
- 기하: 로봇 0.63 m → 차선 중심에서 벽까지 0.16 m, 로봇 사이 0.32 m. inflation 0.61/scale 10 이라
  차선 중심 비용 ≈ 51 (비치명) — 플래너는 통과시키지만 비용이 낮은 중앙으로 휘려 한다.
- `pose_logger.py` 는 gz 의 참값이라 AMCL 오차와 무관. 교행 최소 간격·차선 이탈을 여기서 잰다.
- 교행이 안 되면 폭 2.0 m (`--width 2.0`, 차선 ±0.5) 로 조정 (사용자 지시).

## S5(3대 같은 순환) 에서 당한 것

P7(-1,1.5)-P1(0,0) 이 1.8 m 라 세 로봇이 한 곳에 모여 서로의 목표를 점유했고(회복 불가), 릴레이의 우회지
선택이 상대가 서 있는 P1 을 골라 start_timeout 을 반복했다. `pick_detour` 는 이제 다른 로봇이 1.2 m 안에
선 waypoint 를 뺀다. 3대 시나리오는 목표점 사이를 3 m 이상 띄우고 짜야 한다.

## fleet_decision 을 보는 도구 (S8 부터)

```
python3 pause_stats.py $M --since HH:MM:SS [--list]   # 로봇별 TYPE_9/10/11 정지 횟수·실측 시간·상대
python3 multi_timeline.py $M --since HH:MM:SS [--events]  # 근접(<1.2 m) 구간 + 판정 이벤트에 세 로봇 위치를 붙임
python3 crossing_report.py $M --lane 0.5 --since ...   # 통로 교행 (2.0 m 는 --lane 0.5)
```

- 개활지 3방향 교차 (S8): `--wp A1:-6.5:-1:0 --wp A2:0:-1:0 --wp B1:-3:1:-90 --wp B2:-2.5:-4.5:-90 --wp C1:-6:1:-40 --wp C2:-1:-3:-40
  --route 1:A2,A1 --route 2:B2,B1 --route 3:C2,C1`. 허브 H(-3,-1), 클리어런스 2~3.5 m. 사선 yaw waypoint(C1) 에서 NAV-1 이 났다.
- 통로 3대 (S9): S7 차선 waypoint + WT/ET 회차, r2·r3 가 같은 방향 호송, r1 이 대향.
- **부하**: 3대 + gz 는 20코어 PC 에서 load 17~27, Nav2 컨트롤러 20 Hz 루프가 5~6 Hz 로 떨어졌다(경고 `missed its desired rate`).
  `worlds/depot.sdf` 의 `max_step_size` 를 0.003→0.01 로 낮춰 `/clock` 을 333→100 Hz 로 줄였다 (Python 노드 wakeup 3배 절감).
  집계 전에 `grep -c 'missed its desired rate' r*.log` 로 굶은 로봇이 없는지 볼 것 — 굶으면 정지 통계가 왜곡된다.

## 함정: 이웃 목록에 자기 자신을 넣어야 한다 (15:27 발견)

현장 관제는 NEIGHBORDATA 에 자기 로봇도 포함해 보낸다 (agent_layer `isSelf()`, path_validator `self_machine_id_` 건너뛰기,
fleet_decision `on_collision` 의 "Target ID is myself" 가 전부 그 전제). 릴레이가 자기 자신을 빼면
`fleet_decision._check_vehicle_path` 가 `self._cached_agents[self.my_id]` 를 못 찾아 **항상 DIFFERENT_PATH** → 같은 방향
호송(TYPE_2/TYPE_12) 분기가 죽는다. S1~S11 첫 실행은 이 상태였다 (대향·교차 결과는 유효, 호송 결과만 무효).
릴레이는 이제 기본 포함(`--no-self` 로 끔). `fake_fleet_server.py`(1대 시험) 는 여전히 이웃만 보낸다 — 호송 검증엔 쓰지 말 것.

## 롱런 감시 (S15 부터)

```
python3 longrun_watch.py $M [--contact-m 0.7] [--still-sec 180] [--no-ok-sec 300]   # <폴더>/watch.log 에 !! 경고
```
충돌 의심 = gz 참값 중심거리 < 0.7 m (몸체 0.63 m 정사각형이라 0.63~0.89 가 접촉 범위). 잼 의심 = 전원 3분 이상 정지, 또는 5분 동안
완주 없음. 릴레이가 뜨기 전 첫 5분은 '완주 없음' 이 한 번 뜰 수 있다(무시). SIGTERM 으로 끝내면 마지막 줄에 요약.
S15 혼합 롱런: S13 통로 구성 + r2 만 개활지 남쪽(P6, B2) 으로 돌아오는 순환.

## 통로를 정적 지도에 굽기 (S16 부터, 사용자 제안)

박스 벽만 gz 에 놓으면 AMCL 은 지도에 없는 벽을 보며 표류하고(S15: 두 차선 모두 남쪽으로 0.1~0.3 m), Nav2 정적 레이어도 벽을 모른다.
`bake_corridor_map.py` 가 같은 사각형을 `maps/depot_carto_corridor.pgm/.yaml` 에 칠한다. 박스는 여전히 gz 에 놓아야 한다(물리·라이다).

```
python3 bake_corridor_map.py --width 2.0                     # maps/depot_carto_corridor.{pgm,yaml}
MAP=$PKG/maps/depot_carto_corridor.yaml bash launch_multi.sh $M ...   # 스택에 map:= 로 전달
python3 build_corridor.py --width 2.0                        # gz 박스는 그대로
```

## 아직 안 한 것 / 확인할 것

- 시나리오 재설계 (위 403 상호 교착 참고). `--route` 만 바꾸면 되고, 스폰 위치는 `gen_robot_cfg.py`.
- `is_status_ready`(static/agent)가 두 도메인 모두 False 로 남았다 — 1대 롱런에서도 그랬으니
  주행에는 지장 없지만 뜻을 확인할 것.
- gz 서버는 두 모델의 라이다를 함께 렌더링한다 — 실시간 배율(RTF)이 떨어지면 `gz stats` 로 확인.
- 3대 이상은 `--robot` 을 더 주면 된다 (포트 +10, 도메인 +1 씩).

## 정책 A/B (2026-09-19, fleet_policy_v2)

```
POLICY=v2 [MAP=… CORRIDOR=2.0] bash run_ab.sh <폴더> --robot MID:X:Y:YAW … -- <릴레이 인자>   # 스택+릴레이+자세기록+감시+기록기
bash stop_ab.sh <폴더>
python3 ab_compare.py <v1 폴더> <v2 폴더> --minutes 15
```

**S17 통로 4대 (사용자 요청 09-19)**: 2.0 m 통로(교행 가능, 구운 지도)에 로봇 4대, 방향별 2대. 잼·교착 없이 전원 주행이 목표.
```
python3 bake_corridor_map.py --width 2.0
MAP=$PKG/maps/depot_carto_corridor.yaml CORRIDOR=2.0 POLICY=v2 bash run_ab.sh $M \
  --robot 1:-4.6:2.5:180 --robot 2:-10.4:1.5:0 --robot 3:-11.5:0.8:90 --robot 4:-3.5:0.8:90 -- \
  --wp EN:-4.6:2.5:180 --wp WN:-10.4:2.5:180 --wp WS:-10.4:1.5:0 --wp ES:-4.6:1.5:0 --wp WT:-11.5:0.8:90 --wp ET:-3.5:0.8:90 \
  --route 1:WN,WT,WS,ES,ET,EN --route 2:ES,ET,EN,WN,WT,WS --route 3:WS,ES,ET,EN,WN,WT --route 4:EN,WN,WT,WS,ES,ET --loops 0 --stuck-at-goal-sec 90
```
1.9 m 판은 `bake_corridor_map.py --width 1.9` + `CORRIDOR=1.9` + 차선 y 2.475/1.525.

## 함정: 릴레이의 경로 응답 파싱 (09-19 고침)
`ROS_TO_AMR_PATH_DATA` 는 id 뒤에 nDataLen(4) 이 먼저 온다. 이걸 count 로 읽으면 모든 경로점이 (0,0) 근처가 된다 — S1~S16 이 그렇게 돌았다.
확인: `relay.log` 의 `path reply: count N head [...]` 가 로봇 위치 근처인지, `/multi_agent_infos` 의 `truncated_path` 가 4 m 를 덮는지.

## S18 통로망 (현장형, 사용자 설명 09-19: 현장은 1.7~2.0 m 통로뿐)
`build_network.py --spec ring8` — 8자 통로망(가로 2개 × 세로 3개, 폭 1.8 m, 교차로 6개) 을 gz 박스(84개)와 정적 지도 `maps/depot_carto_net` 에 같이 만든다.
우측통행 차선 waypoint 14개, 기본 노선 4대(큰 링 양방향 + 작은 링 2개). 폭은 SPECS 에서 바꾼다(1.7 m 판은 통로 사각형을 0.1 m 줄이면 된다).
```
python3 build_network.py --spec ring8 --bake depot_carto_net
MAP=$PKG/maps/depot_carto_net.yaml NETWORK=ring8 POLICY=v2 LAYER=v2 bash run_ab.sh $M \
  $(python3 build_network.py --spec ring8 --robot-args) -- $(python3 build_network.py --spec ring8 --relay-args) --loops 0 --stuck-at-goal-sec 90
```
큐 파일의 CORRIDOR 칸에 `net:ring8` 을 쓰면 같은 일을 한다.

## 현장 방식 차선 유지: filtered map 중앙 띠 (사용자 설명 09-19; editor 는 "keepout" 이라 부르지만 cost 160 가중 띠)
현장은 map editor 로 통로 **중앙선에 로봇 폭만큼** keepout 비용을 칠한 filtered map 을 map.cfg `map_nav2_filter` 로 지정한다 → global path 가 벽(차선) 쪽으로 생기고
통로 중간에 waypoint 를 촘촘히 둘 필요가 없다. sim 재현: `bake_keepout_mask.py --spec ring8d --src depot_carto_net` (띠 0.63 m, 픽셀 95 = cost 160, 교차로는 비움),
`field_stack.launch.py filter_mask:=<yaml>` 이 현장 `costmap_filter.launch.py` 를 그대로 포함. 하네스는 `MASK=`, 큐 MAP 칸은 `map.yaml+mask.yaml`.

## 통로망 전용 월드 + 지도 (사용자 지시 09-19 17:05: 교행 구간·벽을 지도 자체에 정확히 반영)
박스+덧칠 대신 `build_network.py --spec ring8d --world worlds/net_ring8d.sdf --fresh-map net_ring8d` 로 **벽이 실제 지오메트리인 월드**(두께 0.15 m 판, 교차로 열림)와
**같은 정의로 새로 그린 지도**(통로 free / 벽 occupied / 밖 unknown, map 좌표 = gz 좌표) 를 만든다. 필터 마스크는 `bake_keepout_mask.py --src net_ring8d`.
큐의 CORRIDOR 칸 `world:ring8d` → `WORLD=worlds/net_ring8d.sdf MAP_OFFSET="0 0"`. 검증: 통로 안 벽 셀 0, 통로-미지 인접 0.
1.7 m 판(현장 최소 폭): `--spec ring8d17` (통로 −0.1 m, 차선 ±0.425) → `worlds/net_ring8d17.sdf`, `maps/net_ring8d17`, 마스크 `net_ring8d17_keepout`; 큐 CORRIDOR 칸 `world:ring8d17`.
띠 폭 변형: `bake_keepout_mask.py --strip 0.8 --out net_ring8d_keepout80` (경로가 벽에 덜 붙으면 띠를 키운다).
[09-20] 1.8 m 통로에서 띠 0.8 은 완주 11/전원 잼(띠 밖 여유 0.5 m < 몸체 0.63 → 경로검증 403 반복) — 띠 폭 ≤ 통로 폭 − 2×0.63 − 여유, 1.8 m 는 0.63 이 최대.

## 차선(waypoint) 위치가 가장 큰 지렛대 (09-20)
같은 월드·지도·띠에서 **차선 중심만 ±0.45 → ±0.40**(벽 여유 0.135 → 0.185 m) 으로 옮기면 1.8 m 4대 완주 66 → 86, recovery 178 → 38, "Start occupied" 63 → 7.
벽 여유가 0.15 m 아래로 내려가면 obstacle layer 의 벽 마킹(한 셀 0.05) + footprint_padding + 로컬라이제이션 오차로 Smac 이 시작점 점유로 실패하고 behavior 기동도 "Collision Ahead" 로 막힌다.
스펙: `ring8d`(±0.45) / `ring8d_l40`(±0.40) / `ring8d17`(1.7 m, ±0.38) / `ring8d20`(2.0 m, ±0.50) / `ring8d5`·`ring8d5_l40`(5대).

## 큐 POLICY 칸 확장 (09-20)
`v2l@<fleet.yaml>%<dilation>:bt` — `@` 설정 파일, `%` agent_layer dilation_m, `:bt` sim BT 복제본(양보 후퇴 분기, `behavior_trees/moduler32_v2_yield.xml`).
환경변수로는 `FLEET_CFG` / `DILATION` / `BT_XML`. BT 복제본을 쓰면 launch 가 `plugin_lib_names` 에 `get_yield_goal_action` 을 더한다.

## 관제 운영 흉내 + OP·NS·RR 검증 하네스 (09-28)

amhs 의 관제 우선(OP)·nav_stuck 시계 정지(NS)·정적 replan 재시도 초기화(RR) 수정을 현장 일과(이적재 dwell·도킹·제자리 회전·긴 operator pause·주행 중 STOP)와
같은 조건에서 시험하려고 넣은 것이다. **옵션을 주지 않으면 예전 판과 같게 돈다.**
시험 계획은 `verify/OP_TEST_SCENARIOS_0928.md` (비공개), 판별 결과는 `verify/CHANGE_STATUS.md` (비공개) 에 있다.

### 켜는 법: `SIM_OPS=1`
`SIM_OPS=1 bash run_ab.sh <폴더> …` (계획 파일에서는 `#env SIM_OPS=1`) 이면 다음이 켜진다.

| 무엇 | 하는 일 |
| --- | --- |
| `SIM_DOCK_FLAG_DIR=<판 폴더>` | field_stack 이 `dock_monitoring_sim.py` 를 띄운다. 이 노드는 `<판>/dock_<mid>` 파일이 있으면 `ros2_dock_monitoring_data`(`ros_dock_docking` true)를 10 Hz 로 낸다 |
| `box_helper.py --dir <판> --world ${BOX_WORLD:-corridor_net} --offset ${BOX_OFFSET:-0 0}` | relay(netns fleet)는 gz 에 닿지 못한다. 그래서 relay 가 `<판>/box_req_<id>.json` 을 만들면 root netns 의 이 도우미가 `place_box.py` 로 처리하고 `<요청>.done` 에 `ok`/`fail` 을 적는다 |
| 기록기 `--signal-file <판>/man_<mid>` | fleet 기동 시작 공지(`RETREAT`, `] escape`, `BACKOFF `, 단 `failed`/`skip` 은 제외)를 보면 그 시각을 적는다. relay 의 `--pause-on-maneuver`/`--stop-on-maneuver` 가 이것을 본다 |

field_stack 쪽 스위치 (`SIM_OPS` 와 무관하게 항상 본다):
- nav_stuck_manager 는 **기본으로 켜진다** (현장 배치와 같다. amhs `nav_stuck_manager.yaml` 480 s).
  - `SIM_NAV_STUCK=0` 이면 끈다. `SIM_NAV_STUCK_TIMEOUT=<초>` 는 시험 전용 덮어쓰기다.
  - `localization:=amcl` 이면 `/tracked_pose` 가 없으므로 `tracked_pose_sim.py` 가 TF 로 채운다.

`stop_multi.sh` 는 `box_helper.py` 도 정리한다.

### relay(`fleet_relay_server.py`) 운영 흉내 옵션
`MID` 자리에는 `all` 도 쓸 수 있다. dwell·yaw 는 `--route-mode full`(기본)에서만 동작한다.

| 옵션 | 동작 |
| --- | --- |
| `--dwell MID:SEC[:DOCK_SEC]` | 노선을 완주한 뒤 SEC 초 멈춘다(이적재 흉내). 앞의 DOCK_SEC 동안은 도킹 플래그 파일을 켠다 |
| `--yaw-goal MID:DEG` | 완주(와 dwell) 뒤 제자리에서 yaw 만 바꾼 목표를 보낸다(현장의 제자리 회전 명령). **바퀴마다 +DEG / −DEG 를 번갈아** 보낸다 |
| `--op-pause MID:AFTER:DUR[:EVERY]` | 관제 시작 AFTER 초 뒤, 조건이 맞는 첫 순간에 DUR 초 operator pause. EVERY>0 이면 반복한다. 조건: 노선 주행 중, pause 아님, 노선 끝 2 m 밖, 흐름제어 대기·점유 아님 |
| `--pause-on-maneuver MID:DUR` | `<판>/man_<mid>` 가 갱신되면(fleet 기동 시작) 곧바로 DUR 초 operator pause |
| `--stop-on-maneuver MID` | 같은 신호에 곧바로 operator STOP(8019) |
| `--d14-on-maneuver MID:MODE:DELAY:COOLDOWN` | [10-01] 기동 신호 중 **실제 실행 표시**(`yield] RETREAT to`·`BackUp action`·`unwedge] escape`)를 보면 DELAY 초 뒤 관제 새 명령. MODE `move` = Stop 없는 Move 중 Move, `stopmove` = Stop 직후 같은 쓰레드에서 Move(0~1 ms), `stop` = Stop → relay 재전송(약 3 s). 같은 로봇은 COOLDOWN 초에 한 번. 공지만 있고 gate·rear blocked 로 실행되지 않은 기동에는 넣지 않는다. 로그 `[OPS] rN d14_<mode> t=<epoch>` |
| `--cmd-burst MID:MODE:EVERY[:FIRST]` | [10-01] fleet 기동과 무관하게, 노선 주행 중이면 EVERY 초마다 관제 새 명령 (MODE 는 위와 같음). 관제 pause 중이거나 주행 단계가 아니면 기다린다. 로그 `[OPS] rN burst_<mode> t=<epoch>` |
| `--scenario JSON` | 로봇별 단계 목록을 차례로 실행한다. 주면 `--route` 대신 이것을 쓴다 (아래) |

relay 내부 규칙:
- **operator pause 는 한 번만 보낸다.** STATUS 의 pause 비트(`ros_nav_pause`)는 fleet 조정 pause·agent 충돌만 나타내고 operator pause 는 안 켜진다(navigation_manager 설계). 그래서 비트로 확인·재전송하지 않는다.
- **`OP_HOLD`:** operator pause 동안에는 흐름제어·교차로 관제의 resume 을 보내지 않는다(`resume_suppressed` 로그). 같은 PAUSE/RESUME 경로라서, 막지 않으면 교차로 개방이 긴 operator pause 를 풀어 버린다. pause 가 끝날 때 흐름제어가 로봇을 세워 두고 있으면 resume 을 흐름제어에 넘긴다(`resume=flow_holds`).
- **시한 동결:** operator pause 동안에는 하네스의 goal_timeout·목표 근처 시한을 멈춘다. 관제가 세운 시간을 무진전으로 세지 않기 위해서다.
- **seq (10-01 현장 맞춤):** move·pause·resume·stop 이 로봇별 **한 카운터를 보낼 때마다 +1** 해서 싣는다 (`Robot.next_seq()`, 255 다음 0). 현장 AMR(Windows) `DrivingControl` 의 `RosNavCmdSeq` 와 같다.
  - 현장 AMR 은 ROS 가 되돌려 준 `ros_nav_cmd_seq_num` 이 마지막으로 보낸 seq 와 같아질 때 수락으로 본다 (`현장 관제 PC 코드`).
  - navigation_manager 는 pause·resume·stop 의 seq 로 보고 seq 를 바꾼다. 그래서 relay 는 상태를 `Robot.owns(st.seq, move_seq)` 로 이동 명령에 묶는다. 이동 명령 seq 이거나 그 뒤 보낸 제어 명령 seq 면 같은 주행이다. 더 새 move 를 보내면 옛 move 의 것이 아니다.
  - (09-28~09-30 판은 pause·resume·stop 에 마지막 move 의 seq 를 그대로 실었다. `Robot.cur_seq()` 는 지금도 마지막 move 의 seq 를 돌려준다 — 로그용.)
- **abort·stuck_at_goal 뒤 (10-01 현장 맞춤):** reset(8039) 대신 **Stop(8019)** 을 보내고 약 3 s 뒤 남은 노선을 다시 보낸다. 현장 AMR `AutoRecovery` 가 reroute 전 `Stop()` 을 부르는 것과 같다 (move → stop → move). navigation_manager 는 stop 에서도 abort 표시를 지운다. reset 은 yaw 목표 실패·시나리오 모드·`--reset-first` 에만 남아 있다.
- **흐름제어 흉내 (09-29~09-30 현장 맞춤, `FLOW_*` 상수와 CLI):**
  - 허가 요청 응답 대기 `FLOW_REQ_RESP_SEC=5.0`(= 현장 TimeoutLevel, `--acs-timeout-level-sec`), 재요청 `FLOW_RETRY_LIMIT=300`(`--acs-retry-limit`).
  - 300 회 시간초과 뒤에는 **허가 없이 진입** (`FLOW_TIMEOUT_MODE='enter'`, 사용자 답 Q2·Q11; `--flow-timeout-mode v2v` 는 테스트 현장 코드의 V2V 전환).
  - 허가는 **요청하는 순간 자리가 비어 있으면** 준다 (`FLOW_GRANT_MODE='on_request'`, Q3; `--flow-grant-mode fifo` 는 예전 먼저 온 순서). 강제 해제 없음 — 호기가 개방할 때까지 쥔다 (Q8 확인 전 가정).
  - 흐름제어·관제 pause 대기 중 새 move 가 오면 pause 를 다시 건다 (현장 `DrivingControl` 이 새 명령마다 상태를 되돌리고 다시 세움).
  - sim 기준 (사용자 10-01): 교차로 timeout 은 5000 ms × 300 회. 현장 교차로가 dat 의 어느 구역인지는 확인 중 (Q12).
- **`<판>/opcmd_<mid>` 파일 명령:** 호스트 쪽 구동기(`s12_driver.py` 등)가 relay 경로(winros_bridge)로 관제 명령을 보낼 때 쓴다. 내용은 `pause <초>` | `stop` | `resume` 이다.

### 시나리오 모드 (`--scenario`)
```json
{"robots": {"1": [ {"step": "box_add", "name": "graze", "x": -10.5, "y": 3.25, "size": 0.3},
                   {"step": "loop", "count": 13, "steps": [{"step": "route", "names": ["r1_V1N", "..."], "expect": "any"}]},
                   {"step": "box_remove", "name": "graze"}, {"step": "mark", "name": "done"} ]}}
```

| 단계 | 인자 | 뜻 |
| --- | --- | --- |
| `route` | `names`, `expect`(기본 `success`, `any`), `start_timeout`, `goal_timeout` + 부가 동작 | 노선 한 번. 결과가 expect 와 다르면 `UNEXPECTED` 로 남는다 |
| `dwell` | `sec`, `dock` | 제자리 대기(앞 `dock` 초는 도킹 플래그) |
| `yaw` | `deg` | 제자리 회전 명령 |
| `sleep` | `sec` | 대기 |
| `box_add` / `box_remove` | `name`, `x`, `y`, `size`(기본 0.7) / `name` | box_helper 경유 상자 놓기·치우기 |
| `mark` | `name` | 판 전체 표시(다른 로봇의 `wait_ready` 가 기다린다) |
| `wait_ready` | `name`, `timeout`(기본 900) | 표시가 생길 때까지 대기 (두 대 순서 맞추기) |
| `loop` | `count`, `steps` | 반복 |

`route` 부가 동작 (주행 중 관제 흉내):

| 키 | 동작 |
| --- | --- |
| `pause_after` + `pause_dur` (+`pause_min_goal_dist`, 기본 2.0) | 주행 시작 N 초 뒤, 목표 2 m 밖이고 pause 가 아닐 때 operator pause |
| `pause_after_send` | 명령을 보내고 N 초 뒤 operator pause (대기 단계 READY 용, `pause_dur` 과 함께) |
| `stop_after` | 주행 시작 N 초 뒤 operator STOP → 노선 결과 `op_stop` |
| `box_after_send` | `[{"op": "add"|"remove", "name", "x", "y", "size", "sec"}]` — 보낸 뒤 sec 초에 실행. `sec` 대신 **`"near_wp": 이름, "delay": s`** 를 주면 그 waypoint 0.6 m 안에 처음 든 뒤 delay 초에 실행한다(지나간 자리 뒤를 막기) |
| `box_remove_after_send` | `[이름, 초]` |
| `pause_on_fleet_pause` | `{"after": s, "dur": s}` — STATUS pause 비트(fleet 조정 pause)가 after 초 이어지면 operator pause |
| `pause_at_node` | `{"node": k, "dur": s, "mark": 이름}` — 통과한 노드 수가 k 가 되는 순간 operator pause (+표시) |

relay 로그의 `[OPS]` 줄(단계 시작·끝, pause·STOP, 상자, dwell·dock, yaw)이 판정 도구의 입력이다.

### 판정·분석 도구
| 도구 | 무엇 |
| --- | --- |
| `op_check.py <판> [--mids 1,2] [--json out.json]` / `--selftest` | OP·NS·RR 판정. [10-01] 새 명령 직후 자기 구출은 그 직전 마지막 새 명령과만 대조하고, D11 조건(직전 CANCELED/FAILED·180 s·0.3 m·도킹 없음)이면 "D11 이어 세기" 로 분류한다. CANCELED 회수 뒤 이동은 다음 RECEIVED_GOAL 까지만 잰다. 구간: operator pause(`/nav_pause_flag`), 종료 상태(IDLE/SUCCEEDED/CANCELED/FAILED), dwell·도킹, 새 명령 직후 60 s. 기준: 금지 구간 변위 < 2 cm(참값), fleet 기동 시작 0, operator pause 중 fleet 개입 0, 새 명령 직후 옛 시계 자기 구출 0, 기동 회수 ≤ 0.3 s, yaw 목표 제자리 < 5 cm, 정적 replan(관제 보고 수·명령별 첫 시도 번호·retry reset). 공지 뒤 1 s 안에 `[OP]` 불허가 오면 기동으로 세지 않는다 |
| `s12_driver.py --dir <판> --mid 1 [--timeout 2400]` | S12: fleet 기동 중 operator pause/STOP/도킹 → 즉시 회수 시험 구동기. fleet 이 잡고 있는 창(status `PAUSED`·`RECOVERY_RUNNING`·`RECOVERY_SUCCESS` + `/controller_pause_flag` true + `/nav_pause_flag` false 가 3 s 이상)마다 `/fleet_decision/test_retreat`(설정 `test_hooks_enable` 필요)로 기동을 걸고, 2 s 뒤 `opcmd_<mid>`·`dock_<mid>` 로 관제 명령을 넣는다. 기록은 `<판>/s12_driver.jsonl`. **판 길이에 맞춰 `--timeout` 을 줄 것** — 판이 끝난 뒤에도 같은 도메인의 다음 판에 시험 요청을 보낸다 |
| `graze_lap_report.py <판> [--robot r1] [--box X Y SIZE]` | 걸친 상자 반복판의 바퀴별 표(최대 replan 재시도, HIT 수, 상자 옆 통과 y, 머문 시간, Path clear, maneuver 완료, 관제 보고, 불허 기동). 배경은 `verify/OP_L2D_REPLAN_ANALYSIS_0928.md` (비공개) |
| `mindist.py <판>` | 최소 중심거리, 0.73 m(몸체 간격 0.1 m) 미만 진입 |
| `longrun_report.py <판> [--bin-min 60]` | [11-05] 롱런 요약: 시간대별 완주, 노드 사망 (`process has died`, 판 정리 제외, respawn 여부), missed rate, watch 경보, RSS 요약 |
| `rss_trend.py <판 \| proc_watch.csv> [--skip-min 10]` | [11-05] 프로세스별 RSS 기울기 MB/h (누수 의심 `!!`), label 합계, 시간대별 MemAvailable |
| `analyze_run.sh <판> [이름]` | [10-01] 판 표준 분석 묶음 → `<판>/analysis.txt` (비공개): op_check·ab_summary·tangle_rate·longest_still·mindist·bt_in_pause·d1011_report·relay(허가 없이 진입·대기 중 새 move·FAIL 수) |
| `bt_in_pause.py <판>...` | 관제 pause 중 BT 경로계산·403·405·recovery·goal 제거·관제 우선 무시 수. **D5: 판마다 0 인지 감시한다** (10-01 사용자) |
| `tangle_rate.py --label L <판>...` / `longest_still.py <판>...` / `active_still.py <판>` / `ab_summary.py --label L <판>...` | 엉킴(5대 동시 정지)·로봇별 최장 정지·완주·충돌 의심(중심거리 0.73 m 미만, 접촉 아님) |
| `d1011_report.py <판>...` | [10-01] D10·D11 사용 횟수: junction-escape RETREAT(그중 PAUSED/RECOVERY), 완료·실패·후방 막힘, `[OP] 같은 자리 재명령`, `[OP]` 불허 내역 |
| `d14_report.py <판>...` | [10-01] `d14_*`·`burst_*` 로 넣은 명령마다: 그때 실제로 움직이던 fleet 기동(양보 후진 `[V2 yield] RETREAT to`~끝, Nav2 backup·drive_on_heading), 상태 흐름, 종료 상태 → 기동 끝(≤0.3 s 면 회수 OK), 회수 원인, 회수 뒤 참값 이동, **다음 action**(10 s 안 RECEIVED_GOAL → 20 s 안 DRIVING/PAUSED, 60 s 안 start_timeout 없음). `D14_ALL=1` 이면 전부 표시 |
| `op_edge_driver.py` / `op_edge_report.py <판>` | [09-30 발굴 A] 로봇 상태를 보고 관제 명령을 relay 경로로 넣는 구동기(트리거 T1~T6)와 판정. [10-01] `--triggers T6 --t6-after S --t6-hold S` 로 트리거·길이를 고른다. 기록에 그 순간 5 m 안 다른 로봇(`others`)을 남긴다 |
| `d4_report.py <판>` | [10-01 D4 = S13] `op_edge_driver --triggers T6 --t6-hold 400` 로 건 관제 pause 마다: 서로 대기였나(5 m 안 fleet 대기·PAUSED), pause 전 대기, pause 동안 변위, 해제 로그(대기 시계 이어서 세기), 해제 뒤 10 s 동작과 실효 대기(pause 전 대기 + 해제 뒤 시각), 해제 순간(+0.5 s 안) 여러 동작 몰림이면 이상 |
| `robot_fault.py --dir <판> --mid M --where junction\|corridor [--stop-after 1.0]` | [09-30 발굴 B] 조건이 맞을 때 로봇 스택을 죽인다. `--stop-after` 는 Roboteq watchdog 흉내(속도 0) — 현장 값은 Q9 |
| `timed_box.py --dir <판> --event T:X:Y:SIZE:HOLD[:NAME]` | [09-30 발굴 C] 정해진 시각에 상자를 놓았다 치운다 |

기록기(`sim_metrics_recorder.py`)가 09-28 부터 더 받는 것:
- `/nav_pause_flag`(latched), 도킹(`ros2_dock_monitoring_data`), `/remove_first_goals`·`/remove_passed_goals`·`/request_reroute`(VOLATILE — reroute 발행자가 VOLATILE 이라 TRANSIENT_LOCAL 로는 안 맞는다), `backup`·`drive_on_heading`·`spin` action status.
- `/rosout` 표지(`LOG_MARKERS` 맨 앞): `op_회수`·`op_불허`·`op_pause해제`·`op_도킹`·`retry_reset`·`정적_자리벗어남`·`ns_timeout`·`ns_추적시작/중지`·`ns_pause`·`ns_pause해제`.
- **09-28 15:45 이후 amhs(미결 4번)에서 5 s 미만 pause 의 로그가 DEBUG 로 내려갔다.** 그래서 `op_pause해제`·`ns_pause해제` 는 5 s 이상 pause 만 잡고, `ns_pause`(시계 정지 시작)는 잡히지 않는다. 짧은 pause 수는 `/nav_pause_flag` 기록으로 센다.

### 10 시간 롱런 (11-05)
절차·판정은 저장소 맨 위 `LONGRUN_10H.md` (비공개) 였다 (정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`). 계획 `experiments/plans/long10h_r{1,2,5}` (600 분) 과 `long10h_r{1,2,5}_smoke` (10 분).
11-05 에 바뀐 것 (40 분 판의 결과는 그대로):
- 자정 넘김: 분석 도구가 날짜 없는 `HH:MM:SS` 를 `ab_compare.unwrap` (판 기준 1 h 전 ~ 23 h 뒤로 편다) 으로 비교한다. `ab_queue.sh` 의 판 끝 시각도 자정 직전 기동에서 24 h 밀리지 않는다.
- `analyze_run.sh`: `ab_summary` (첫 40 분) 에 더해 `ab_summary_all` (전 구간), 60 분 넘는 판은 `longrun` 절 (`longrun_report.py`), op_check timeout 을 판 길이에 맞춤 (`ANALYZE_TIMEOUT`).
- `longrun_watch.py`: C++ `process has died` 도 `!! 노드 사망` 으로 (예전: Python Traceback 만). `res_monitor.py`: cpufreq 없음·AMD 온도.
- `run_ab.sh`: `PROC_WATCH=1` 이면 `proc_watch.csv` (프로세스별 CPU·RSS) → `rss_trend.py <판>`. `stop_ab.sh` 가 같이 끈다.
- `run_plan.sh`: cmd_vel·경로 이탈 기록기를 **판마다** 붙인다 (예전: 계획의 첫 판만). `plan_precheck.py`: <분> 정수 확인 (실패), 120 분 넘는 판의 유한 주행 경고·자정 안내 (`PRECHECK WARN/INFO`).
- `SIM_LONGRUN_QUIET=1` (field_stack): winros_bridge 로그 WARN 이상만.

### 긴 큐를 돌릴 때
- **CPU 기준 (사용자, 09-28):** 호스트 전체 CPU 사용률 **1분 평균 < 60 %**. `/proc/stat` 첫 줄(호스트 커널 전체)을 60 s 동안 잰다. load average 나 프로세스별 `%CPU`(1 코어 = 100 % 눈금)로 재지 않는다.
  - 감시: `res_monitor.py` (10 s 표본, 1 분 평균 60 % 이상 `OVER`, 메모리·온도·클럭도 본다. 출력 `$SIM_RUNS/res_monitor.log`). [11-05 이식] 예전 예시 `sim_runs/op_batch2/cpu1m.py` 는 이 PC 의 판 폴더에만 있다.
  - 실측: 2대 판 약 11 %, 5대 판 평균 42~45 %·최대 54 %.
- 판 폴더 기준 파일 경로(`opcmd_<mid>`, `dock_<mid>`, `box_req_*`, `man_<mid>`)를 쓰는 부속은 **판 폴더가 생기고 relay.log 가 나타난 뒤** 붙인다. 예: `until [ -f $D/relay.log ]; do sleep 5; done; sleep 20; …`. 사례는 `experiments/README.md` 의 체인 스크립트.
- relay 자체 확인(가짜 winros_bridge, ROS·gz 없음)은 `ops_test/README.md`.

## [10-30 이식] 다른 PC 로 옮기며 바뀐 것
- 경로: 모든 하네스 스크립트가 `paths.sh` 를 source 한다 (WS·AMHS·SIM_RUNS·SIM_MAPS_BIG·CYCLONEDDS_URI, 환경변수로 바꿀 수 있음). `~/...` 고정값 없음. 설정은 저장소 맨 위 `SETUP.md`.
- `run_plan.sh`: 자리표시 `@WS@ @AMHS@ @MAPS_BIG@ @OVERLAYS@` 추가, `#env` 줄도 치환, 판 전에 `experiments/plan_precheck.py` 로 참조 파일·패키지 확인 (없으면 그 계획을 건너뛰고 `precheck.txt`).
- `ab_queue.sh`: relay 기동을 무한히 기다리지 않는다 — launcher 가 먼저 죽거나 `LAUNCH_WAIT_MAX` (1800 s) 가 지나면 `<판>/LAUNCH_FAILED` 를 남기고 다음 판으로.
- relay 는 `python3 -B` 로 띄운다 (root 소유 `.pyc` 를 저장소에 남기지 않는다).
- `stop_multi.sh` 는 워크스페이스 이름 (`v2_ws`) 이 아니라 실제 경로로 노드를 찾는다.
- `POLICY=v2`·`LAYER=v2`·`:bt/:btt/:btd/:btm` 은 쓸 수 없다 (sim 사본 패키지·BT 를 10-30 삭제). 그 계획들은 `experiments/plans/archive/`.
- 묶음 실행 스크립트는 `experiments/chains/` (README 참고).
