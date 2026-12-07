#!/bin/bash
# [S8 판 단계] 판 도중 TF 점검 (컨테이너 isaac-sim, S8_DESIGN.md 7.3절 T1·T3·T4·T5). 한 번만 돈다. 판 폴더에는 쓰지 않는다 (읽기만).
# [S9 T3] PRIV/history/measure_layout/s8/tools/tf_probe.sh (sha256 511cb3d879b1f874…, 40 줄) 를 SR 측정 도구로 옮김 (PRIV 사본은 그대로).
#   바뀐 것 셋: ① env.sh 를 자기 위치에서 찾는다 (SW/measure/run 또는 SR/isaac/measure/run → W/sim_ws, SIM_SW 로 바꿈; 옛: /isaac-sim/volume/work/sim_ws 고정)
#   ② 출력 폴더가 판 폴더 안이면 rc 2 (옛: 설명만) ③ robots.env 가 없으면 rc 2. 옆의 rd_dump.py 는 PRIV 사본과 바이트 같음.
#   bash tf_probe.sh <판 폴더 (컨테이너 표기, RUN_INFO 있는 곳)> <출력 폴더> <isaac|gz> <amcl|cartographer> [gz_partition]
# 로봇마다 (robots.env 4번째 칸 = 도메인):
#   T1  ros2 topic echo --no-daemon /tf_static (transient_local, reliable, 12 s) → tf_static_<r>.yaml
#       /robot_description 한 메시지 (rd_dump.py) → robot_description_<r>.urdf (sha 는 판 뒤 RUN_INFO 와 대조)
#   T3  sim_monitor --check (groups core, 15 s, self_hit·collision_stop 뺌) → sim_monitor_<r>.json (판정은 tf_edges 항목만 쓴다)
#       [F29 11-23] RUN_INFO 에 'carto_tf=field' 줄이 있으면 --odom-child base_link --base-frame base_link (현장 트리: odom->base_link)
#   T5  tf2_tools view_frames (기록용) → frames_<r>.gv
#   T4  (gz) gz model -m <r> -l (GZ_PARTITION) → gz_model_<r>.txt
# 판 표식 (ISF_RUN·SIM_RUN) 을 물려받지 않는다. 띄운 것은 모두 timeout 아래 foreground 라 끝나면 남는 프로세스가 없다.
D=${1:?판 폴더}; O=${2:?출력}; BK=${3:?isaac|gz}; LOC=${4:?amcl|cartographer}; PART=${5:-}
unset ISF_RUN SIM_RUN
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
SW=${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}
[ -f "$SW/env.sh" ] || { echo "[tf_probe] SW env.sh 없음 ($SW) — SIM_SW 를 준다"; exit 2; }
[ -f "$D/robots.env" ] || { echo "[tf_probe] robots.env 없음: $D"; exit 2; }
_rd=$(realpath -m "$D"); _ro=$(realpath -m "$O")
case "$_ro/" in "$_rd"/*) echo "[tf_probe] 출력 $O 이 판 폴더 $D 안이다 — 판 폴더에 쓰지 않는다"; exit 2;; esac
source "$SW/env.sh" >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONDONTWRITEBYTECODE=1
mkdir -p "$O" || exit 2
cd "$O" || exit 2
_OC=(); grep -q '^carto_tf=field' "$D/RUN_INFO" 2>/dev/null && _OC=(--odom-child base_link --base-frame base_link)   # [F29]
{
echo "== $(date '+%F %T') tf_probe 판 $D 백엔드 $BK 위치추정 $LOC gz_partition ${PART:-없음}"
[ ${#_OC[@]} -gt 0 ] && echo "== [F29] RUN_INFO carto_tf=field → sim_monitor ${_OC[*]}"
while read -r mid name prefix domain rest; do
  export ROS_DOMAIN_ID=$domain
  echo "== 로봇 $name domain $domain"
  echo "-- T1 /tf_static (12 s)"
  timeout -s INT 12 ros2 topic echo --no-daemon --spin-time 3 --qos-durability transient_local --qos-reliability reliable --full-length /tf_static tf2_msgs/msg/TFMessage > "tf_static_$name.yaml" 2> "tf_static_$name.err"
  echo "(rc $?) 메시지 $(grep -c '^transforms:' "tf_static_$name.yaml") 변환 $(grep -c 'child_frame_id' "tf_static_$name.yaml")"
  echo "-- T1 /robot_description"
  timeout 30 python3 -s -B "$HERE/rd_dump.py" "robot_description_$name.urdf" 15; echo "(rc $?) $(cat "robot_description_$name.urdf.info" 2>/dev/null) sha256=$(sha256sum < "robot_description_$name.urdf" 2>/dev/null | cut -c1-16) bytes=$(stat -c %s "robot_description_$name.urdf" 2>/dev/null)"
  echo "-- T3 sim_monitor --check (15 s)"
  timeout 90 ros2 run amr_sim_bridge sim_monitor --check --run "$D" --robot "$name" --mode "$LOC" --duration 15 --groups core \
      --skip self_hit,collision_stop "${_OC[@]}" --json "$O/sim_monitor_$name.json" > "sim_monitor_$name.log" 2>&1
  echo "(rc $?) $(python3 -I -c 'import json,sys; j=json.load(open(sys.argv[1])); c=[x for x in j.get("checks",[]) if x.get("name")=="tf_edges"]; print(json.dumps(c)[:600])' "$O/sim_monitor_$name.json" 2>&1)"
  echo "-- T5 view_frames"
  mkdir -p "vf_$name" && ( cd "vf_$name" && timeout 40 ros2 run tf2_tools view_frames > view_frames.log 2>&1; echo "(rc $?) $(ls)" )
  if [ "$BK" = gz ] && [ -n "$PART" ]; then
    echo "-- T4 gz model -m $name -l"
    GZ_PARTITION=$PART timeout 30 gz model -m "$name" -l > "gz_model_$name.txt" 2>&1; echo "(rc $?) 링크 줄 $(grep -c 'Name:' "gz_model_$name.txt")"
  fi
done < "$D/robots.env"
echo "== $(date '+%F %T') 끝"
} > "$O/tf_probe.log" 2>&1
