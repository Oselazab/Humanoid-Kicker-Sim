cmake_minimum_required(VERSION 3.8)
project(humanoid_kicker)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch worlds trajectories
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/play_kick
  DESTINATION lib/${PROJECT_NAME})

ament_package()
