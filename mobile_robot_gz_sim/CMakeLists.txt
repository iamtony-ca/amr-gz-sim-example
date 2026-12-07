cmake_minimum_required(VERSION 3.8)
project(mobile_robot_gz_sim)

find_package(ament_cmake REQUIRED)

# [12-07 공개 정리] config/safety_plc·amhs_overrides 는 PRIV sr_overlay 에서 오므로 (sync_src.sh) SR 만으로 빌드하면 없을 수 있다 → 있을 때만
foreach(_opt_dir config amhs_overrides)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${_opt_dir})
    install(DIRECTORY ${_opt_dir} DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
  endif()
endforeach()

install(DIRECTORY
  urdf
  configs
  params
  launch
  worlds
  models
  maps
  behavior_trees
  scripts
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE   # [10-30 이식] 컴파일 캐시는 설치하지 않는다
)

# ros2 run mobile_robot_gz_sim safety_plc_sim.py 로 실행할 수 있게 설치한다.
install(PROGRAMS
  scripts/safety_plc_sim.py
  scripts/safety_plc_emu.py
  scripts/safety_plc_emu_core.py   # safety_plc_emu.py 가 같은 폴더에서 import 한다
  scripts/dock_monitoring_sim.py
  scripts/tracked_pose_sim.py
  scripts/truth_localizer.py       # [11-03 corner_stuck P3] SIM_LOCALIZATION=truth (field_stack)
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
