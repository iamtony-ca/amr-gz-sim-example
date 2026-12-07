# Isaac 판 요약 도구 (S5 g2-2, 2026-11-18)

`SR/isaac/harness/` (옛 Isaac 하네스 사본, 은퇴 — `isaac/harness/RETIRED.md` (비공개)) 에서 판 뒤 도구 둘만 바이트 그대로 옮겼다.
공통 하네스 (`../multi`) 판에 그대로 쓴다. 옛 사본은 지우지 않았다 (U3 답 전).

| 파일 | 하는 일 | 쓰는 법 |
|---|---|---|
| `check_run.py` | Isaac 판 하나 요약 (world.log RTF·late frames·kit CPU, rN.log missed rate·사망, relay [OK]·완주, poses 거리, res_monitor, watch.log). stdlib 만 | `python3 -I check_run.py <판 폴더> --skip-sec 300 --json <판>/check_run.json` |
| `loc_check.py` | 로봇 한 대 실시간 점검 (/clock RTF, /tracked_pose 대 Isaac 참값, /multi_agent_infos). rclpy | `ROS_DOMAIN_ID=<도메인> python3 loc_check.py --run <판> --robot r1 --sec 30` |

- sha256 은 옛 사본과 같다 (`check_run.py` 4187c608…, `loc_check.py` f62c013d…).
- 판 드라이버: `isaac/measure/run/run_scale.sh` (SW 배포본 `SW/measure/run/run_scale.sh`, [정리 11-18] 옛 IFW `measure/layout/s5g/run_scale_s5g.sh` 의 일반판) 가 이 `check_run.py` 를 쓴다 (예전 `SW/harness/check_run.py`).
