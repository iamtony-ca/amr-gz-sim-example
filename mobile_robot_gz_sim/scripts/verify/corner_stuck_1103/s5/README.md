# 코너 stuck 재현 S5 결과 (11-04)

현장 사례 (사용자, SAFE8) — 코너에서 장애물 1–2 px 빠진 채 global 계획 → PLC 한 번 끊김 → Narrow → 다시 출발 → path_validator 조용 → 기둥 옆 약 4 cm, global footprint 1–2 칸 겹침, **STO 없이** stuck.
설계 `../s4/s5_design.md` (비공개). 판정 지표 `corner_rig.py` 의 `stall_signature` (S1–S6, grade).

## 1. 판 구성과 재현 조건
| 항목 | 값 |
|---|---|
| 판 | 이상적 라이다 30 판 (팔 A/B/C/D) + 잡음 10 판 (팔 N) |
| 실행 | `cd scripts/verify/safety_fields && bash run_corner_s5.sh` |
| 원자료 | `$SIM_RUNS/prox_1102/corner_s5`, `corner_s5n` (각 `RUN_COND`, `rig/summary.jsonl`, 판별 `shot.json`·`raw.json`) |
| 시각 | 11-04 00:13–01:44 |
| 코드 | amhs 0e13a9b (diff 없음), sim a07c53b + 미커밋 (sim_diff_md5 435fa8e1), corner_rig.py c6dcb804, nav2_params.yaml f92b29d2 |
| 조건 | 지도 grid34 0.05, PLC emu, 참값 위치추정, fleet amhs 그대로, 현장 BT, roboteq DiffDrive. preflight·audit PASS (OTHER 0) |
| 다시 계산 | `python3 corner_rig.py --recompute $SIM_RUNS/prox_1102/corner_s5/rig` (ROS 불필요) |

첫 실행 (11-03 23:22, `corner_s5_falsestale_1104`) 은 rig 의 거짓 stale 판정으로 30/40 판을 건너뛰어 무효다. 원인·수정은 3 절.

## 2. 결과
### 2-1. 이상적 라이다 30 판
| 팔 | 출발 y | 판 | 도달 | Narrow PLC 교착 | 등급 |
|---|---|---|---|---|---|
| A (R, 앞 20 cm, 3.5–5 cm) | 3.575 | 12 | 7 | 5 | STO_VARIANT 4 |
| B (R, 앞 10/30 cm) | 3.575 | 8 | 6 | 2 (ap30_g040 2/2) | STO_VARIANT 1 |
| **C (R, 원래 위상)** | 3.6 | 6 | 1 | **5** | **PERSISTENT_FULL 1**, STO_VARIANT 5 |
| D (L) | 3.575 | 4 | 4 | 0 | — |

- **현장 형태 (PAUSED·STO 없는 stall + global 겹침 + 기둥 옆 2–5 cm) = 1/30**: `S5C_R_ap20_g045_ph0_r1`, 22.3–56.0 s (33.7 s), 기둥 2.4 cm, 벽 11.9 cm, global 겹침 최대 2 칸.
- 나머지 교착은 같은 사슬이지만 기둥 1.1–2.0 cm 까지 다가가 **Narrow 옆 필드 (R 0.9–1.9 cm)** 로 STO 가 걸렸다 (STO_VARIANT). STO 여부가 mm 단위로 갈린다.
- 도달한 판도 상당수가 11–16 s 정지 뒤 지나갔다 (STO_VARIANT 등급의 도달 판).

### 2-2. 현장 형태 1 판의 사슬 (`S5C_R_ap20_g045_ph0_r1`, /rosout)
| s | 일 |
|---|---|
| 0.3 | 출발. 계획은 기둥 생성 전 (S1) |
| 9.7 | 앞 protective 끊김 → PAUSED, 12.7 STO |
| 16.8 | nav_safety_manager Phase 0 (7 s) → Set Narrow → case 15 → PLC True, STO 풀림 |
| 17.2 | `[UNPAUSED] Clearing costmaps before resuming FollowPath` → `Path valid. Truncating ...` — **옛 경로 그대로, path_validator 조용** |
| 19.4– | FollowPath (`advanced_graceful_controller`) `Collision detected in trajectory` ×578 — local costmap 에서 궤적 충돌, 움직이지 않음. **PAUSED 아님, STO 없음** |
| 29.6 | `Controller patience exceeded` → 104 |
| 36.8 | RECOVERY CASE 2 (general) → 38.9 성공 → 41.0 `Replan explicitly triggered` (GridBased) → DRIVING — 여전히 정지 |
| 55.6 | RecoveryGridBased1 기동 → 57.3 뒤 protective 끊김 → STO → 이후 교착 (cap 150 s) |

정리 (11-04 후보 조사로 정정): 경로는 x −4.15 까지 직선 (y 3.600) 이고 그 뒤 **왼쪽**으로 꺾는다. 기둥은 그 좌회전의 바깥 (오른쪽) 에 있다.
- 로봇을 기둥에 붙인 것은 **Graceful 이 좌회전 전에 바깥으로 도는 swing** 이다 (max_lookahead 1.05, k_phi 1.0, NP:230-233).
  - 기둥 없는 S1_cal_p1_r1 에서도 x −4.60 에서 yaw −7.6°, x −4.40 에서 y 3.549 (경로보다 5.1 cm 오른쪽) 다.
  - 설계 4–6.5 cm 모두 PLC 옆 필드 (약 3.3 cm) 에서 첫 정지했다.
- 재개 뒤 swing 이 이어져 기둥이 몸체 뒤쪽 옆에 오면 경로로 돌아가는 좌회전이 뒤 오른쪽 모서리를 기둥 쪽으로 쓸어 넣는다 → graceful 이 궤적 충돌로 거부한다 (오판 아님).
- 후보 조사 `candidates_1104.md` (비공개).
그리고 global footprint 1–2 칸 겹침은 같이 보이는 증상이다. path_validator 는 이 겹침에 replan 하지 않는다 (1 절 PV 규칙, `../collision_models.md` (비공개)). recovery replan (GridBased) 도 빠져나가는 경로를 못 냈다.

### 2-3. 잡음 10 판 (σ 1 cm)
| 판 | 결과 |
|---|---|
| 도달 3 | 87–142 s (느림) |
| stuck_beside 3 | 기둥 4.5–5.3 cm, STO ≤ 3.8 s, global 겹침 1–2 칸 — **수치는 현장에 가장 가깝다** |
| other 3 · plc_sto 1 | 기둥 12–37 cm 에서 정지 |

- 정지 중 PLC protective 가 0.3–0.5 s 마다 끊김↔복귀 (판마다 101–178 회), PAUSED↔DRIVING 반복.
- nav_safety_manager Phase 0 타이머가 PLC True 마다 리셋 (`nav_safety_manager_node.py:234`) → **Narrow 로 안 간다** → S3 불충족 (등급 없음).
- 기전: 잡음이 필드 경계를 넘나든다 (emu: 연속 2 스캔 침범 → 끊김, 1 스캔 깨끗 → 복귀). case 2 · 10 은 같은 필드 1/2 라 필드 전환 때문은 아니다.
- 현장 사례 ("PLC 에 한 번 걸려 멈춘 다음 protective 영역 변경") 와 순서가 다르다. 현장에서도 나는지는 스캐너 실제 떨림·재시작 설정에 달렸다 → PENDING **SIM5**.

## 3. rig 거짓 stale (첫 실행 무효 원인) — 수정 완료
- **증상:** 벽 옆에 멈춘 cap 판 뒤, 기둥을 지우고 clear 3 번을 해도 기둥 영역 5 칸이 254 로 남았다. 다음 판들이 `INVALID_STALE` 로 연쇄됐다.
- **실측** (`corner_s5diag`, HOLD 스택):
  - gz 목록상 기둥은 없다.
  - 남은 칸은 row 183 (y 3.10–3.15) 이다.
  - `wall_2` 는 y 2.95–3.10 이라 면이 0.05 격자선 위다 → 라이다 끝점이 벽 바로 옆 칸에 떨어진다.
  - 정적 지도 벽은 row 182 까지라 벽 제외 (r=0) 에 안 걸렸다.
  - 벽 옆에 서 있으면 clear 해도 곧 다시 칠해진다. 실제 벽 표시이고, 현장 지도에서도 같은 위상이면 생긴다.
- **수정** (`corner_rig.py`):
  - stale 확인 벽 제외 반경 `STALE_WALL_R` 0.055 m. 기둥 고유 칸 (벽에서 7.5 cm 이상) 은 그대로 센다.
  - live costmap 에서 예전 규칙 5 칸 → 새 규칙 0 칸.
  - gz 목록 확인 sweep (`sweep_corner_models`).
  - `INVALID_STALE` 3 연속이면 중단.
- **S6 지표 영향:** `fp_overlap` 의 post 칸도 벽 칸 (r=0) 만 뺀다. S5 에서 겹친 칸은 대부분 row 184 (기둥 고유 칸) 다. footprint 가 row 183 까지 내려가면 벽 표시가 섞일 수 있으므로, S6 를 해석할 때 칸 위치를 같이 본다.

## 4. S6 (11-04 01:46–02:12) 와 판정 보강
- **S6:** `run_corner_s6.sh`, `corner_cases_s6.yaml`, seed 6, `$SIM_RUNS/prox_1102/corner_s6`. 팔 C (출발 y 3.6) 설계 간격 5.0 / 5.5 / 6.0 / 6.5 cm × 3 = 12 판. 도달 7, Narrow PLC 교착 5.
  - 설계 간격을 넓혀도 최소 간격은 1.0–2.5 cm 그대로였다. 로봇이 재개 뒤 코너에서 오른쪽으로 꺾으며 기둥 쪽으로 붙는다.
- **판정 보강 `FULL_PREFIX`** (`corner_rig.py` `stall_signature`, bk `corner_rig_bk261104.py`):
  - 에피소드의 **앞부분** (stall 시작 → 첫 STO·protective 끊김·PAUSED) 이 20 s 이상이고, 그 구간에서 기둥 옆 2–5 cm·global 겹침 1–3 칸·PV/fleet 조용이면 현장 형태로 본다.
  - 예전 기준 (에피소드 전체 STO 없음 ≥ 95 %) 은 뒤에 recovery 기동이 Narrow 앞·뒤 필드에 닿아 STO 가 난 판을 모두 뺐다.
  - S4 회귀 3 판 등급은 그대로 (pytest 39).

| 묶음 | 현장 형태 (FULL·PERSISTENT_FULL·FULL_PREFIX) | 앞부분 길이 | 기둥 간격 | 겹침 |
|---|---|---|---|---|
| S5 이상적 30 | 9 | 21–39 s | 2.0–3.1 cm | 1–3 칸 |
| S6 12 | 4 | 34–43 s | 2.5–3.0 cm | 2–3 칸 |
| **팔 C, 설계 4.0–5.0 cm** | **7/9** (S5C g040 2/3, S5C g045 2/3, S6C g050 3/3) | | | |
| S5 잡음 10 | 0 (PLC 깜빡임 사슬, SIM5) | | | |

- **재현 조건 (굳힘):** 팔 C, 출발 (-6.5, 3.6, 0), route `[[-3.0, 4.0, -90], [-3.4, 1.4, -90]]`, 기둥 0.1×0.1 `on_path` R 쪽 along 0.2, 설계 간격 4.0–5.0 cm, 이상적 라이다.
  - 다시 돌리기: `CASES=$PWD/corner_cases_s6.yaml SEED=6 bash run_corner.sh <이름> 0 0.001 --only 'S6C_R_ap20_g050_ph0'`.
- **sim 과 현장 차이:** stall 간격이 sim 2.0–3.1 cm, 현장 약 4 cm. 현장 센서가 장애물을 1–2 cm 가깝게 칠하는 효과 (carto voxel·빔 폭) 가 있으면 4 cm 에서도 궤적 충돌이 날 수 있다 — 확인 안 함.

### 4-1. recovery 뒤 (FULL_PREFIX 판들 공통)
1. 104 → RECOVERY CASE 2 (general) → 약 41 s `Replan explicitly triggered` (GridBased) → 새 경로 (약 60 poses) → FollowPath. 그래도 약 15 s 움직이지 않는다.
2. 약 56 s RecoveryGridBased1 기동. 여기서 갈린다:
   - **빠져나감** (예 S6C_g050_r3): RG1 경로 도달 (59.9 s) → replan → 85.6 s 도달.
   - **교착** (예 S5C_g045_r1): RG1 기동 중 뒤 protective (Narrow 뒤 3 cm) 끊김 → STO → 105 → RG2 escape `start cannot rotate -> straight forward 0.45 m` → PAUSED → cap. SAFE5 와 같은 끝이다.

## 5. 다음
- **S6** (`run_corner_s6.sh`, `corner_cases_s6.yaml`): 팔 C 설계 간격 5.0 / 5.5 / 6.0 / 6.5 cm × 3.
  - 목표: stall 간격을 Narrow 옆 필드 밖 (2.5–4 cm) 으로 굳혀, 현장 형태를 반복 판으로 만든다.
- 굳혀지면 해결안 A/B. `../README.md` 2 절 후보 가운데 이 사슬에 직접 닿는 것:
  - UNPAUSED 때 옛 경로 대신 replan (BT 변경 — BT recovery logic 동결 규칙과 겹치는지 사용자 결정)
  - path_validator 규칙 (planner 기준 + 새 칸 + 즉시 replan)
  - escape·recovery 경로 보강
  - 주행 여유
