-- [SIM_LAYOUT S3 11-17] sim 대조 판 전용 extra (현장 설정 아님). ISF_CARTO_LUA_EXTRA=win1,hold_off 일 때만
-- mobile_robot_gz_sim/scripts/carto_lua.py 가 [sim delta] 블록 끝에 넣는다 (lua_base:=amhs).
-- 현장 cartographer_localization.lua 의 stationary hold 블록 (11-16, enabled = true) 을 끈다 → hold on/off 같은 길이 판 비교용.
TRAJECTORY_BUILDER_2D.pose_extrapolator.constant_velocity.stationary_hold.enabled = false
