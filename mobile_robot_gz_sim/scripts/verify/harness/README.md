# 롱런 하네스 — 다시 띄우는 법

세션 scratchpad 에만 있던 실행 래퍼를 옮겨 둔 것. 롱런 2차(4시간 33분)를
돌린 바로 그 구성이다. 모두 `ROS_DOMAIN_ID=43` 을 쓴다.

> **복수대·정책 A/B·관제 운영 흉내(09-28 OP·NS·RR 검증)는 [`multi/`](multi/README.md) 에 있다.**
> 계획 파일로 판을 차례로 돌리는 것은 [`multi/experiments/`](multi/experiments/README.md),
> relay 자체 확인(가짜 winros_bridge)은 [`multi/ops_test/`](multi/ops_test/README.md) 이다.
> 이 폴더의 래퍼는 09-18 1대 롱런 구성 그대로다.

## 순서

```bash
sudo ip netns add fleet 2>/dev/null            # 이미 있으면 무시
bash harness/stopall.sh                        # 기존 것부터 정리 (항상 먼저)
setsid nohup bash harness/launch_stack.sh    < /dev/null > /tmp/stack.log  2>&1 &
sleep 60
setsid nohup bash harness/launch_fleet_soak.sh < /dev/null > /tmp/fleet.log 2>&1 &
setsid nohup bash harness/launch_rec.sh      < /dev/null > /tmp/rec.log    2>&1 &
setsid nohup bash harness/launch_scenario.sh < /dev/null > /tmp/scen.log   2>&1 &
```

집계: `python3 soak_report.py --dir <로그폴더> --jsonl /tmp/soak_full.jsonl`

## 함정 (다 한 번씩 당한 것들)

- **`soak_ctl.json` 은 관제보다 먼저 tony 소유로 만들어 둘 것.** 관제는 netns 안에서
  root 로 돌아 제어 파일을 root 소유로 만들어 버리고, 그러면 시나리오(`soak_scenario.py`,
  tony)가 `PermissionError` 로 첫 hold 에서 죽는다 (3차에서 당함). 새 폴더로 돌릴 때는
  `touch <폴더>/soak_ctl.json` 을 먼저 하거나, 죽었으면 `sudo chown tony:tony` 후
  시나리오만 다시 띄우면 된다 (관제·기록기는 그대로).
- **`setsid` 를 빼면 안 된다.** 하네스가 백그라운드 작업을 회수하면서 스택까지
  같이 죽는다. 한번은 2시간짜리가 통째로 날아갔다.
- **netns `fleet` 은 세션마다 다시 만들어야 한다.** 묵은 것이 남아 있으면
  `Invalid argument` 로 실패한다.
- **`pkill -f` 를 직접 쓰지 말 것.** 자기 자신이 패턴에 걸려 exit 144 로 죽는다.
  `stopall.sh` 는 `$$` 제외 + cwd 필터로 그걸 피한다. 관제는 netns 안에서 root 로
  돌아 cwd 필터에 안 걸리므로 경로로 따로 잡는다.
- **다른 컨테이너가 같은 호스트에서 ros2 를 쓴다.** 도메인을 겹치게 두지 말고,
  `nstat` 같은 호스트 전역 카운터로 판단하지 말 것(`/proc/net/udp` 의 소켓별
  `drops` 를 볼 것). PID 네임스페이스는 분리되어 있어 다른 컨테이너 프로세스는
  보이지도 죽지도 않는다.
- **`env.sh` 만 도메인 88** 이다. 단발 점검용이라 롱런과 섞이지 않게 해 둔 것.
- **CPU 는 호스트 전체 1분 평균 60 % 미만으로** 돌린다 (사용자 기준 09-28). `/proc/stat` 첫 줄을 60 s 동안 잰다. load average 나 프로세스별 `%CPU` 로 재지 않는다.
- **도는 bash 스크립트를 `sed -i` 로 고치면 도는 프로세스에는 반영되지 않는다** (새 inode). 죽이고 다시 띄운다. 죽일 PID 는 `ps -eo pid,args | grep '[이]름'` 으로 먼저 확인한다.
