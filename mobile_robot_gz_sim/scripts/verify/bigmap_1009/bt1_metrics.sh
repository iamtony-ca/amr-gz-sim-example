#!/bin/bash
# usage: bt1_metrics.sh <run_dir>   — BT1 검증 지표 (r*.log 기준)
d=$1; for L in $d/r[0-9].log; do [ -f $L ] || continue; echo "== $L"
 printf ' bt_timeout fast_clear  %s\n' $(grep -c 'timed out while executing service call to /global_costmap/fast_clear' $L)
 printf ' bt_timeout local_clear %s\n' $(grep -c 'timed out while executing service call to /local_costmap/clear_entirely' $L)
 printf ' fast_clear 실행        %s\n' $(grep -c 'fast_clear clear: layer' $L)
 printf ' Variable not found     %s\n' $(grep -c 'Variable not found' $L)
 printf ' bt_navigator ERROR     %s\n' $(grep -E '^\[bt_navigator[^]]*\] .*\[ERROR' $L | wc -l)
 printf ' RECOVERY 진입          %s\n' $(grep -c '!!! RECOVERY !!!' $L)
 printf ' UNPAUSED               %s\n' $(grep -c '\[UNPAUSED\]' $L)
 printf ' Goal succeeded         %s\n' $(grep -ciE 'Goal succeeded|navigation succeeded' $L)
 printf ' Goal failed/aborted    %s\n' $(grep -ciE 'Goal failed|Navigation failed|aborted' $L)
done
[ -f $d/relay.log ] && { printf ' relay SUCCEEDED %s / ABORTED %s\n' $(grep -c SUCCEEDED $d/relay.log) $(grep -c ABORTED $d/relay.log); }
