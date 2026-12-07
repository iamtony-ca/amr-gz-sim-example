# chains — 여러 계획을 묶어 돌리고 판정까지 하는 스크립트 (10-30 sim_runs 에서 옮김)

| 스크립트 | 목록 | 하는 일 |
| --- | --- | --- |
| `pf/chain_pf.sh <목록> [이름표]` | `pf/p1_list.txt`, `p2_list.txt`, `pff_list.txt`, `*rerun*` | 현장 전 회귀 (PREFIELD_TEST_PLAN_1007.md). 계획마다 잔여 프로세스 확인 → md5 (src·설치본 일치 확인) → run_plan → analyze_run·recovery_stats·attr_stats·(swap) → pf_gate. hard fail 이면 멈춘다 |
| `big/chain_big.sh` | (스크립트 안) | 큰 지도 시험 (BIGMAP_RESULT_1009.md). proc_watch·probe_bigmap 을 붙인다. 먼저 `bigmap_1009/make_big_maps.sh` |
| `q62/chain_q62.sh <목록>` | `q62/w2L_list.txt`, `w2L3_list.txt` | Q62 (상자 옆 우회 끼임) 반복. `*_bug` 판은 옛 overlay 가 필요해 보관됨 (`plans/archive/`) |

- 경로는 `../../paths.sh` (WS·AMHS·SIM_RUNS …). 로그는 보통 `bash chains/pf/chain_pf.sh chains/pf/p1_list.txt > $SIM_RUNS/op_pf/chain_p1.log 2>&1`.
- 목록에 있는 계획 가운데 `plans/archive/` 로 옮긴 것은 run_plan 이 "계획 없음" 으로 멈춘다 — 목록에서 빼거나 원인을 고쳐 되돌릴 것.
- 옛 chain (op_batch2–6, 09-28–10-06) 은 이 PC 의 `$SIM_RUNS/op_batch*/` 에만 있다 (기록용).
