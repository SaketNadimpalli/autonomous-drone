cmake_minimum_required(VERSION 3.8)
project(drone_description NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_lidar.py scripts/check_camera.py scripts/check_range.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/sim_truth.py DESTINATION lib/${PROJECT_NAME})

ament_package()
