# relay 운영 흉내 자체 확인 (ROS·gz 없이)

`fleet_relay_server.py` 의 09-28 운영 흉내 기능(dwell·도킹·yaw, operator pause/STOP, 시나리오 모드, 흐름제어 resume 억제, 제어 명령 seq)을
**가짜 winros_bridge** 로 확인한다. 실제 하네스처럼 relay 는 netns `fleet` 에서, 가짜 브리지는 root netns 에서 돈다.

| 파일 | 무엇 |
| --- | --- |
| `fake_bridge_ops.py` | 로봇마다 UDP 포트 3개(base, base+1, base+2)를 연다. 단순 운동 모델: 목표로 1.0 m/s 직진 → 목표 yaw 로 90°/s 회전 → 다음 목표. PAUSE(8017)=제자리 정지, RESUME(8018)=재개, STOP(8019)=취소, RESET(8039)=초기화. 받은 명령·자세를 `--log` 에 JSON 한 줄씩 남긴다 |
| `test_relay_ops.py` | 경우 C0~C12 를 돌리고 판정한다. 결과 폴더 기본값 `~/volume/work/sim_runs/op_h1_selftest` |

## `fake_bridge_ops.py`
```bash
python3 fake_bridge_ops.py --robots <robots.json> --log <out.jsonl> [--duration 120] [--fleet-pause MID:T0:T1 ...]
```
- `--fleet-pause MID:T0:T1`: 시작 후 T0~T1 초 동안 그 로봇이 **fleet 조정 pause** 를 흉내 낸다(STATUS pause 비트 0x08 + 정지). 주행 중일 때만이다.
- 실제 navigation_manager 처럼 operator pause 는 STATUS pause 비트를 켜지 않는다.
- 새 move 는 보류 중인 pause 를 버린다(현장 cmd_node B2 의 대기 단계 동작 흉내).

## `test_relay_ops.py`
```bash
python3 test_relay_ops.py [--out <폴더>] [--only C3,C4,C6]
```

| 경우 | 내용 | 네트워크 |
| --- | --- | --- |
| C0 | 옵션 없음 → 수정 전 relay 와 명령열이 같다 | netns `fleet` + UDP |
| C1 | dwell 8 s(도킹 4 s) + yaw +90 | 〃 |
| C2 | 긴 operator pause 동안 relay 시한 동결 (주행 약 14 s + pause 8 s > goal_timeout 17 s 인데 성공) | 〃 |
| C3 | 시나리오 모드: 주행 중 pause·resume, 관제 STOP(`op_stop`), 두 대 순서(mark), loop | 〃 |
| C4 | 흐름제어 resume 억제 / pause 끝에 흐름제어가 잡고 있으면 resume 을 넘긴다 | **모듈 직접 호출(네트워크 없음)** |
| C5 | 기동 신호 파일 `man_<mid>` → 즉시 operator pause(r1) / STOP(r2) | netns `fleet` + UDP |
| C6 | 노드 도착 시 pause(+mark), fleet pause 뒤 operator pause(`--fleet-pause`), `opcmd_<mid>` 파일 명령(pause·stop) | 〃 |
| C7 | [10-01 현장 맞춤] move·pause·resume·stop 이 한 카운터를 +1 (move 1·pause 2·resume 3·stop 4), `owns` 로 상태를 이동 명령에 묶음, 새 move 뒤 옛 move 아님, 255 다음 0 | **모듈 직접 호출(네트워크 없음)** |
| C8 | 흐름제어·관제 pause 대기 중 새 move 뒤 pause 를 다시 건다 (관제 pause 중 move 7 → pause 8) | 모듈 직접 |
| C9 | ACS 허가 요청 응답 대기 5 s(TimeoutLevel 기본) × 재요청 300 회, 개방 응답 2 s | 모듈 직접 |
| C10 | 허가 = 요청 순간 자리가 비어 있으면, 강제 해제 없음, 시간초과 기본 = 허가 없이 진입 | 모듈 직접 |
| C11 | [10-01 D14 재현] 기동 실행 표시 1 s 뒤 r1 Move 중 Move(사이에 stop·reset 없음) / r2 Stop → Move, 공지만 있는 신호는 무시, cooldown | netns `fleet` + UDP |
| C12 | [10-01] 주행 중 주기 명령: r1 Stop 직후 Move(0~1 ms), r2 Move 중 Move 6 번 → 두 대 완주, abort 뒤 reset 이 아니라 Stop | 〃 |

주의:
- **C0~C3·C5·C6·C11·C12 는 sim 판이 도는 동안 돌리지 않는다.** netns `fleet` 과 winros UDP 포트(5001~)를 실제 하네스와 같이 쓰므로 충돌한다. sudo 가 비밀번호 없이 되어야 한다.
- **C4·C7~C10 은 모듈만 불러 쓰므로 sim 이 돌 때도 돌릴 수 있다:** `python3 test_relay_ops.py --only C4,C7,C8,C9,C10`.
- C0 은 옛 relay(`RELAY_OLD`, 기본 `sim_runs/fleet_relay_server.py.before_ops`)와 비교한다. 이 사본은 verify 폴더 밖에 있어서 `fake_fleet_server` 를 찾지 못하므로, 스크립트가 `PYTHONPATH=<verify>` 를 넣어 띄운다.

## 기록 (09-28)
- 21/21 → C3/C4/C6 재실행 전부 통과 → C7 추가 3/3 (결과 `sim_runs/op_h1_selftest/result*.txt` (비공개)).
- relay `cur_seq` 수정(09-28 14:25) 뒤 C0~C7 전체 재실행은 큐 뒤(`sim_runs/op_batch2/after_batch.sh`)에서 돈다 (`result_all_curseq.txt`).

## 기록 (09-29 ~ 10-01)
- 09-29: C8(새 move 뒤 재pause)·C9(V2V 시간 300 × 5 s) 추가.
- 09-30 11:45: relay 를 ACS 허가 방식에 맞춘 뒤 C10 추가.
- 10-01 00:35: C0~C10 전부 통과 (`sim_runs/relay_selftest_1001.log`).
- 10-01 11:30: C11 (D14 재현 주입) 추가.
- 10-01 12:00: relay 를 현장 seq·abort 뒤 Stop 으로 바꾸면서 C7 을 새 규칙으로 고쳤다. C8-3 기대값 바꿈, C4 가짜 로봇에 카운터를 붙였고 C12 를 추가했다. **C0~C12 55항목 전부 통과** (`sim_runs/relay_selftest_1001i.log`, test_relay_ops.py dc81c9b3, relay f8faacdd).
