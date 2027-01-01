cmake_minimum_required(VERSION 3.16)
project(teleop_controllers LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(THIS_PACKAGE_DEPS
  controller_interface
  hardware_interface
  franka_semantic_components
  geometry_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  teleop_common)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
foreach(dep ${THIS_PACKAGE_DEPS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/cartesian_impedance_teleop_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen teleop_common::teleop_common)
ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPS})
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)

pluginlib_export_plugin_description_file(controller_interface teleop_controllers_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${THIS_PACKAGE_DEPS})
ament_package()
