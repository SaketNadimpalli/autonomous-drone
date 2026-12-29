cmake_minimum_required(VERSION 3.8)
project(drone_panel)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)
set(CMAKE_AUTOMOC ON)       # Qt needs this for Q_OBJECT

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(drone_panel SHARED src/drone_panel.cpp include/drone_panel/drone_panel.hpp)
target_include_directories(drone_panel PUBLIC include)
ament_target_dependencies(drone_panel pluginlib rclcpp rviz_common std_msgs std_srvs)
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS drone_panel LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_panel test/test_panel.cpp)
  target_link_libraries(test_panel drone_panel)
endif()

ament_package()
