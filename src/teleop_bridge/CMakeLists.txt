cmake_minimum_required(VERSION 3.16)
project(teleop_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(teleop_common REQUIRED)

add_executable(teleop_bridge src/bridge_node.cpp)
target_link_libraries(teleop_bridge
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  teleop_common::teleop_common)
target_compile_options(teleop_bridge PRIVATE -Wall -Wextra)

add_executable(udp_monitor src/udp_monitor.cpp)
target_link_libraries(udp_monitor
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  teleop_common::teleop_common)
target_compile_options(udp_monitor PRIVATE -Wall -Wextra)

install(TARGETS teleop_bridge udp_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
