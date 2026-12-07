# 코너 stuck — 장애물 4 cm 옆, STO 없음, SW 상으로만 겹침 (11-03)

- **사용자 현장 상황:**
  - global planning 때는 장애물이 1–2 칸 빠져 있었다.
  - 지나갈 때는 costmap 에 정상 반영됐지만 path_validator 는 충돌로 판정하지 않았다.
  - RViz 에서 nav2_params footprint 와 장애물 costmap 이 1–2 칸 겹쳐 보였다. 실측 간격은 약 4 cm, STO 없음 → stuck.
- **분석 workflow 2 개:**
  - wf_85b42f04-cae: missing · stuck · fixes · simtest · plan · check
  - wf_83affcae-acd: collision_models + verify — 부품별 충돌 판정 비교, 4 cm 수치 재구성
- **원문:** 이 폴더의 *.md, 계산 스크립트는 scratch*/.
- **"현장 0.05" 기준.** 현장 global costmap 이 0.05 로 도는 것은 11-03 현장 로그로 확인됨 (AMHS-RES1).

## 1. 원인 (세 겹)
1. **계획할 때 장애물이 빠진 이유 — global 라이다 장애물 층 설정 (가장 유력):**
   - `obstacle_max_range 3.0` / `raytrace_max_range 5.0` / `inf_is_valid True` (NP:1944-1947). 예전 값은 4.5 (NP:1932 주석).
   - 그래서 3–5 m 구간은 빈 빔 (inf) 이 매 주기 **지운다**.
   - 계획 시점에 장애물 (또는 그 끝) 이 3 m 밖이면 costmap 에 없다. 3 m 안으로 들어오면 나타난다.
   - DenoiseLayer (5 칸) 는 라이다 층에는 적용되지 않고 ZED 층에만 영향을 준다 → 2 순위.
2. **path_validator 가 조용했던 이유 — planner 보다 판정이 약하다 (4 cm 에서 0 %):**
   - footprint 가 padding 없는 0.315 + 0.01 이다 (planner 는 padding 0.02 → 0.335).
   - 칸 **중심이 footprint 안**에 들어와야만 센다 (planner 는 외곽선이 닿기만 해도 셈).
   - 1 단계에서 경로 중심 칸 ≥ 253 이어야 2 단계로 넘어간다.
   - 현재 몸체 + 약 3.5 cm 는 검사에서 뺀다.
   - 결과: 4 cm 에서 path_validator 0 %, planner 규칙 51–89 % 가 충돌. → 미리 replan 을 걸 부품이 없다. BT IsPathValidCustom 은 경로가 비었는지만 본다.
3. **RViz 1–2 칸 겹침과 stuck:**
   - **global 0.05 격자 양자화:** 칸 전체가 장애물로 칠해지므로 최대 5 cm 앞으로 나온다. 여기에 padding 0.02 와 칸 중심 맞춤 (±½ 칸) 이 더해진다.
   - 그래서 4 cm 에서 global 겹침 ≥ 1 칸이 51–66 %, 평균 0.8–1 칸이다. local 0.02 라면 겹치려면 약 3 cm 의 점·위치 오차가 있어야 한다 → **어느 costmap 에서 겹쳐 보였는지 확인 필요**.
   - **코너 회전은 물리적으로도 막힌다.** 반경 R 로 앞으로 돌면 뒤 모서리가 바깥으로 튄다: R 0.3 m 7.6 cm, R 0.5 m 5.9 cm, R 1.0 m 3.7 cm, 제자리 13.0 cm.
   - stuck 순서: Graceful "Collision detected" → 7 s → recovery → GridBased · RG1 305/308 (global 겹침) → escape 의 회전 가능 판정에 약 16 cm 필요 → 0.45 m 직선 또는 NavFn → MPPI 가 회전을 못 함 → nav_stuck 480 s 까지 반복.

## 2. 해결 순서 (check.md 수정 계획 + collision_models 3 절)
| 순서 | 해결안 | 효과 | 바꾸는 곳 · 결정 |
|---|---|---|---|
| 0 | **현장 진단:** 겹침을 global 과 local 중 어디서 봤는지, 멈췄을 때 쓰던 경로를 만든 시점과 그때 장애물까지 거리 (rosout ReplanLog), 남은 로그 흔적 (`Start occupied`/308, `Collision detected in trajectory`, `escape] start cannot rotate`, `Optimizer fail`, PV `blocked` 없음) | 원인 확정 | — |
| 1 | **path_validator 를 planner 와 같은 규칙으로**, 단 **경로를 만든 뒤 새로 생긴 치명 칸**에만 적용 (padding 포함 global footprint 외곽선 ≥ 254 + 중심 ≥ 253, 실제 자세, 1 단계 문턱 제거, 0.3 m – 7.5 m 구간). 15 s 정지 대신 즉시 replan | 늦게 보인 4–6 cm 장애물을 아직 0.5 m 이상 떨어져 있을 때 잡아 replan → 겹치는 자리로 가지 않음. 지도 벽·차선은 "새 칸" 이 아니라 영향 없음 | amhs replan_monitor + fleet_decision (bk) · **결정 필요** (fleet pause/replan 의미) |
| 2 | **라이다 장애물 층 `obstacle_max_range` 3.0 → 4.5** (raytrace 5.0 유지, global·local) | 계획 시점에 4.5 m 까지 보인다 | params (bk) — **3.0 으로 바꾼 이유 확인 필요** (주석: "5.5 m fake data") |
| 3 | 코너를 깎지 않게: 주행 중 controller 여유 (DRIVING padding 0.02–0.03 파라미터로 먼저 시험, 그다음 Graceful 여유 선호 새 패키지) | 경로보다 안쪽으로 붙는 것 방지 | params / 새 패키지 · 결정 |
| 4 | escape 보강 (새 패키지): 들어온 경로 되짚어 나가기 (뒤·fleet 확인), 장애물이 몸체 중심 뒤로 갈 때까지 직진, heading 고정 직진 (SAFE5·7 과 같은 장치) | 이미 붙었을 때 빠져나옴 | 새 패키지 · 결정 |
| 5 | Smac 출발 근처 (약 0.5 m) 는 local 0.02 costmap 을 controller 규칙으로 검사 (새 패키지) | 4 cm 출발 거부 51–89 % → 0 % | **결정** (09-27 "겹침" 을 local 격자 기준으로 다시 정의하는 것) |
| 6 | global costmap 0.03 (GC003) | 4 cm 거부 22–71 % 로 줄어듦 | RAM 관문 |
| 7 | Denoise 5 → 2 | ZED 만 본 장애물일 때만 | 현장 진단 뒤 |
| — | local 이동 판정 완화는 **하지 않음** | local 규칙은 이미 물리와 가깝다 (오차 없으면 ≥ 3 cm 에서 0 %) | — |

## 3. sim 재현 (simtest.md)
- **조건:** 0.05 지도, amhs fleet, roboteq, emu PLC.
- **장애물 입력:** 가능하면 현장처럼 cartographer + amhs pointcloud_to_laserscan. 참값 위치 판은 따로 둔다.
- **판:** 코너 안쪽 작은 기둥 (5×5 / 10×10 cm), 3 m 밖에서 계획하게 해서 늦게 나타나게 한다.
- **A/B 순서:** Base → 주행 padding / Graceful 여유 → + PV-TIGHT → obstacle_max_range 4.5 → escape 보강. 회귀 묶음과 CPU 60 % 를 지킨다.

## 4. sim 재현 결과 (11-03 오후)
- **도구:**
  - 참값 위치추정 `SIM_LOCALIZATION=truth` (`scripts/truth_localizer.py`)
  - `safety_fields/corner_rig.py` + `run_corner.sh` + `corner_geom.py` (workflow wf_a501a250-80c, pytest 118)
  - `appear: on_path` (첫 /plan 기준 배치, 사용자 제안)
- **조건:** 지도 0.05, amhs fleet, roboteq, emu PLC, 참값 위치추정, amhs 기준 점검 PASS.

| 판 (원자료 `$SIM_RUNS/prox_1102/corner_*`) | 결과 | 관찰 |
|---|---|---|
| S1 보정 (기둥 없음) 6 판 | 6/6 도달, 약 30 s | 코너 꼭짓점 C 까지 몸체 간격 16–37 cm |
| S2b 18 판 — 가려진 기둥 (1 m 앞에서 보임), 늦게 나타나는 기둥 (0.8 m), 45° 꼭짓점 기둥 (계획 때 3 m 밖) | **18/18 도달** | 기둥이 경로에 걸치면 path_validator 가 잡아 replan 1 회. 경로 옆 3–5 cm 면 path_validator 가 조용하고 그대로 2.7–5.4 cm 로 지나감. 6 판에서 PLC 가 잠깐 끊김 (STO 4.2 s → Narrow 로 풀림) |
| S3 13 판 — 첫 계획 직후 경로 옆 4–4.75 cm 에 기둥 (global padding 포함 footprint 와 1–3 칸 겹침) | **13/13 도달** | 최소 간격 2.9–5.1 cm, **global 겹침 1–3 칸 실측** (사용자 사례와 같은 상태). 그래도 stuck 없음 |

**왜 stuck 이 안 났나 (S3 판 흐름):**
1. 로봇이 기둥에 다가갈 때 **앞 protective 필드 (주행 중 case 11, 앞 31–35 cm)** 가 기둥을 잡아 PLC 가 끊기고 BT 가 PAUSED 가 된다.
2. 7 s 뒤 Narrow 로 바뀌면 BT 는 UNPAUSED 가 된다. 이때 "Clearing costmaps before resuming FollowPath" — **다시 계획하지 않고 기존 경로를 따라간다.**
3. local controller (0.02, padding 0.001) 는 4 cm 를 충돌로 보지 않으므로 그대로 통과한다.
4. → global 겹침 (1–3 칸) 이 있어도 **global planner 를 다시 부르는 일이 없으면 stuck 이 안 난다.**

**함께 확인된 것:**
- 현장 사례는 "STO 없음" 인데, sim 에서는 기둥에 4 cm 로 다가가는 길에 앞 필드 (31–35 cm) 가 거의 늘 걸렸다.
- nav_safety_manager B4 (전진 중 복원 verify 거짓 실패, 10 회 재시도 후 포기) 가 판마다 재현됐다.

**다음 (사용자 확인 필요):** 현장에서 멈춘 직접 계기가 무엇이었는지 확인해야 한다.
- 예: fleet pause 뒤 replan, 관제 재명령 · reroute, Graceful "Collision detected", PLC 경고·정지.
- 그 계기를 sim 에 넣는다. 예를 들어 기둥 옆에서 /request_replan 을 보내거나 goal 을 다시 보낸다 → 출발 겹침 → 305 → recovery → 코너에서 회전 불가.

## 5. 재현 탐색 S4 · S5 (11-03 저녁)
- **사용자 확인:**
  - 관제 재명령·reroute 는 계기가 아니었다.
  - 처음에 PLC 로 한 번 멈춘 뒤 Narrow 로 바뀌었다.
  - padding 은 local 만 바뀐다: 평소 0.001, RECOVERY 0. global 0.02 는 고정 (`roi_range_manager_node.py:38-39`).
- **S4 sweep (48 판, `corner_s4`):** 41 판 도달. 분석 `s4/` (workflow wf_55d4424f-83b).
  - `S4_R_y00_ap20_g4`: **STO 없이 기둥 옆 약 3 cm 에서 약 40 s 정지.** Graceful "Collision detected" 672 회 → 104 → recovery → RG1 Reeds-Shepp 으로 탈출. 일시적 stall 이다.
  - `S4_L_y00_am20_g4`: MPPI 가 기둥 반대로 꺾을 때 뒤 모서리가 기둥 쪽으로 튐 → PLC 두 번째 끊김 (Narrow) → **STO 교착**. 2.5 cm, global 겹침 1–2 칸.
  - 나머지 실패 5 판 (벽 Narrow 교착 3 · planner 3 중 2) 은 기둥 배치 때문에 생긴 부산물이다: goal 점유 → waypoint 삭제 → 코너 벽을 깎는 경로, 또는 기둥이 차선을 막음.
  - S4 에서 기둥 옆 4 cm 판에 global 겹침이 없었던 이유: 경로가 y 3.600 에 있어 기둥 칸 위상이 겹치지 않는 쪽이었다.
- **rig:** `stall_signature` 추가 — 판 도중 STO 없는 정지 구간과 현장 사례 판정 S1–S6 (FULL / PERSISTENT_FULL / PARTIAL / STO_VARIANT). S4 원자료로 다시 계산하면 위 두 판이 PARTIAL / STO_VARIANT 로 나온다. pytest 32.
- **S5 (`corner_cases_s5.yaml`, 설계 `s4/s5_design.md` (비공개)):**
  - 출발 y 3.575 로 0.05 격자 위상을 옮긴다 → 실제 3.5–5 cm 에서 global 겹침 1–3 칸, PV 조용.
  - 이상적 라이다 30 판 + 기본 잡음 (σ 1 cm) 10 판.
  - pilot 은 배치가 설계대로였다 (예측 겹침 3 칸, PV 0). 로봇은 1.7 cm 까지 붙고 도달했다.

- **11-03 종료:** S5 는 부팅 중 중단했다 (판 0). 11-04 에 `safety_fields/run_corner_s5.sh` 로 다시 돌린다 (`NEXT_1104.md` (비공개)).

## 6. S5 결과 (11-04) — 상세 `s5/README.md`
- 이상적 30 판: 도달 18, Narrow PLC 교착 12. **현장 형태 (PAUSED·STO 없는 stall + global 겹침 + 기둥 옆 2–5 cm) 1 판** (`S5C_R_ap20_g045_ph0_r1`, 34 s, 2.4 cm, 겹침 2 칸).
  - 사슬: PLC 끊김 → Narrow → UNPAUSED 가 옛 경로로 재개 (PV 조용) → FollowPath (graceful) `Collision detected in trajectory` 로 움직이지 않음 → 104 → recovery·replan 도 못 빠짐.
  - 나머지 교착은 1.1–2.0 cm 까지 붙어 Narrow 옆 필드로 STO (STO_VARIANT).
- 잡음 10 판: 기둥 4.5–5.3 cm stuck 3 판이 수치는 현장과 가장 가깝다. 다만 PLC 경계 깜빡임으로 Narrow 에 못 가는 다른 사슬이다 (PENDING SIM5).
- 첫 실행은 rig 거짓 stale 로 무효 (벽 면이 격자선 위 → 벽 옆 칸 라이다 표시). 수정 완료.
- 다음: S6 (팔 C 설계 간격 5.0–6.5 cm) 로 현장 형태를 반복 판으로 굳힌다.
- **S6 (11-04):** 팔 C 설계 간격 5.0–6.5 cm 12 판, 판정에 `FULL_PREFIX` (stall 앞부분 ≥ 20 s 가 현장 형태) 추가.
  - 현장 형태: S5 9/30, S6 4/12.
  - **팔 C 설계 4.0–5.0 cm 에서 7/9 → 재현 조건으로 굳힘.** 상세 `s5/README.md` 4 절.
