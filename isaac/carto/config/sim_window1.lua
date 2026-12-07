-- [isaac_fleet_ws carto] sim 전용 lua 덧붙임 (현장 설정 아님). ISF_CARTO_LUA_EXTRA=win1 일 때만
-- harness/launch/isaac_cartographer_localization.launch.py 가 cartographer_sim_localization.lua 의 마지막 `return options` 앞에 넣는다.
-- 이유: grid34 는 통로·교차로가 x 5 m / y 4 m 주기로 똑같다. 현장 lua 는 fast_correlative_scan_matcher.linear_search_window 를
-- 정하지 않아 기본 7 m 로 찾으므로 한 주기 옆 (5 m) 에도 같은 점수로 맞고, pure localization 이 1–5 m 튄다
-- (results/runs/isaac_aw1_n1_carto1: 761 s 중 26 % 가 0.25 m 넘음, 최대 4.98 m). init pose 를 주고 odom 이 참값이라 1 m 창이면 충분하다.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.0
