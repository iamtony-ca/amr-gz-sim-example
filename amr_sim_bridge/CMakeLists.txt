# [isaac_fleet_ws] prev_sim amr_sim_bridge 의 파이썬·스크립트 부분만 (C/C++ 타깃 없음:
#   libamr_sim_netredirect.so, netredirect_selftest, clock_throttle 은 가져오지 않았다 — 이전 sim 메모 (비공개)).
# 빌드는 integ 담당:  build_ws.sh --packages-select amr_sim_bridge   (기본 build_ws.sh 는 build_targets.txt 만 빌드하므로 영향 없음)
cmake_minimum_required(VERSION 3.8)
project(amr_sim_bridge)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/sim_monitor
  scripts/fake_windows_client
  scripts/imu_filter
  scripts/odom_relay
  scripts/cmd_watchdog
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# winros_bridge 노드 전용 PATH shim 과 도메인 한정 amr_batch (launch_helpers.winros_shim_env)
install(DIRECTORY sim_bin amr_batch DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
install(DIRECTORY test DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)

ament_package()
