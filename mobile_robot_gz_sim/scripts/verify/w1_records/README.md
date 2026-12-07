# W1 (큰 지도 global costmap) 단계 기록 — pv_*_ws 에서 옮김 (10-30)

W1 은 sim overlay 작업공간 `pv_w0_ws` … `pv_w7_ws` (저장소 밖) 에서 단계별로 만들고 시험한 뒤 10-10 amhs 에 반영됐다 (amhs `13fa38b`).
그 작업공간들은 10-30 정리하며 지웠고, 기록 문서·md5 목록·시험 스크립트만 여기로 옮겼다.

| 폴더 | 내용 |
| --- | --- |
| `pv_w0_ws/` | W1 끈 대조군 (`W1_AB_CONTROL.md` (비공개), `SRC_MD5.txt`, `ab_watch.sh`) |
| `pv_w1_ws/` | 1 단계 global 갱신분 merge (`W1_PV_UPDATES.md` (비공개)) |
| `pv_w2_ws/` … `pv_w5_ws/` | AgentLayer mask 갱신분, 보강, diff_publisher layer (`W1_DIFF_PUBLISHER.md` (비공개)), 빠른 전체 지우기 |
| `pv_w7_ws/` | 최종 (`W1_STEP7.md` (비공개), `SRC_MD5.txt`, fleet `_on_map` numpy 동등성 시험 `tests/`) |

- 소스 (src/) 는 이 PC 의 `~/volume/work/sim_cleanup_bk_261030/pv_ws_src_docs_261030.tar.gz` 에만 있다. 최종 상태 (pv_w7) 는 amhs 13fa38b 와 같다 (10-11 대조, PV-SEGV clamp·W1-g 등은 amhs 가 앞섬).
- `tests/*.py`·`ab_watch.sh` 는 경로를 `simpaths`/`paths.sh` 로 바꿨지만, pv_w7_ws 소스를 가리키는 줄은 그 작업공간이 있어야 돈다. numpy 동등성을 다시 보려면 NEW 를 amhs 의 `fleet_decision_node.py` 로, ORIG 를 amhs 의 W1 전 사본 (`fleet_decision_node_bk261010.py`) 으로 바꿔 돌린다 (AMHS_W1_APPLIED_1010.md 참고).
