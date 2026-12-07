# amr-gz-sim-example

실내 AMR 현장 스택 (ROS 2 Jazzy, Nav2) 을 **수정 없이** 시뮬레이터 (gz sim Harmonic, Isaac Sim 6.2) 에서 돌리기 위한 sim 환경.
로봇 여러 대·관제 흉내 (relay) 하네스, Isaac 월드·로봇·센서, 판 측정·비교 도구가 들어 있다.

- 현장 코드 (`amhs` 작업 공간) 는 이 저장소에 없다 — 옆에 두고 그대로 include 한다 ([`SETUP.md`](SETUP.md) 2 장).
- 현장 파생 설정·CAD·내부 문서는 이 저장소에 없다 — 저장소 밖 비공개 폴더 (`SIM_PRIV_DIR`, 기본 `../amr_sim_private`) 에 두고
  `isaac/ws/sync_src.sh` 가 sim 작업 공간 (`sim_ws`) 스냅샷에 덧씌운다 (`sr_overlay/`, CAD, opt).

## 시작
- 설치·빌드·환경변수·첫 시험: [`SETUP.md`](SETUP.md)
- 시험 규칙 (프로세스 정리, CPU, 기록): [`TESTING_RULES.md`](TESTING_RULES.md)

## 실행 (한 대, gz)
```bash
source /opt/ros/jazzy/setup.bash && source $MY_WS_DIR/install/setup.bash
ros2 launch mobile_robot_gz_sim field_stack.launch.py                          # cartographer (현장과 같은 위치추정)
ros2 launch mobile_robot_gz_sim field_stack.launch.py localization:=amcl use_rviz:=True
```
- `headless` 는 False 로 둘 것 — True 면 gz Sensors 시스템이 빠져 라이다가 없다.
- 여러 대·Isaac 판은 하네스 계획으로: `mobile_robot_gz_sim/scripts/verify/harness/multi/README.md`, `isaac/measure/run/README.md`.

## 구성
| 경로 | 내용 |
| --- | --- |
| `mobile_robot_gz_sim/` | launch (field_stack·simulation·spawn), 월드·지도 (합성 통로망 grid34·ring8d, depot), 브리지 설정, sim 스텁 노드, 하네스 (`scripts/verify/harness/multi/`) |
| `isaac/` | Isaac Sim 월드·로봇 (`run_fleet.py`), RTX 라이다 프로필, 측정 도구 (`measure/`), sim_ws 빌드·스냅샷 (`ws/`) |
| `amr_sim_robots/` | sim 로봇 사양 (spec 한 파일 → gz xacro·Isaac USD), 측정·점검 도구 |
| `amr_sim_bridge/` | sim 전용 보조 노드 (sim_monitor, cmd_watchdog, odom_relay, imu_filter, winros shim) |
| `fleet_policy_v2/` | 옛 조정 정책 실험 기록 |

## 문서
| 문서 | 내용 |
| --- | --- |
| `mobile_robot_gz_sim/readme.md` | 패키지 전체: 아키텍처, 실행, params (현장 원본 + sim 오버레이), cartographer, field_stack 인자·환경 변수 |
| `mobile_robot_gz_sim/scripts/README.md` | scripts 목록 |
| `mobile_robot_gz_sim/scripts/verify/README.md` | 한 대 검증 도구 (관제 흉내, 상자, 기록기) |
| `mobile_robot_gz_sim/scripts/verify/harness/multi/README.md` | 복수대 하네스 (판, 실험 계획 `experiments/`) |
| `isaac/README.md` | Isaac 월드·로봇·모드 |
| `amr_sim_robots/README.md`, `amr_sim_bridge/README.md` | 패키지별 설명 |
