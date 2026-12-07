# [S6] amr_sim_robots — spec·urdf 만 share 에 설치한다 (C/C++·파이썬 대상 없음).
#   [S7] gz/ (cad_gz_assets.py: gz 로봇 A 의 CAD 파생 메시를 런타임에 git 밖 캐시로 만든다) 도 share 에. launch 가 robot_model:=cad 일 때 읽는다.
#   빌드: build_ws.sh --packages-select amr_sim_robots  (build_targets.txt 의 '?amr_sim_robots' 선택 패키지)
#   isaac/·tools/ 는 설치하지 않는다 (run_fleet.py 와 도구가 소스 트리 — SW 스냅샷 — 에서 읽는다).
cmake_minimum_required(VERSION 3.8)
project(amr_sim_robots)

find_package(ament_cmake REQUIRED)

install(DIRECTORY spec urdf gz DESTINATION share/${PROJECT_NAME})

ament_package()
