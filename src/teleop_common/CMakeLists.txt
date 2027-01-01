cmake_minimum_required(VERSION 3.16)
project(teleop_common VERSION 0.2.0 LANGUAGES CXX)

# 纯 C++ 库：不依赖 ROS。既能被 colcon 当普通 CMake 包构建，也能在树莓派 / PC B 上单独编译。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)  # 要被 ROS 2 插件 (.so) 链接

set(TELEOP_UDP_BACKEND "AUTO" CACHE STRING "UDP 后端：AUTO（有 Boost 用 ASIO，否则用 POSIX）、ASIO 或 POSIX")
set_property(CACHE TELEOP_UDP_BACKEND PROPERTY STRINGS AUTO ASIO POSIX)
# AUTO：队友和树莓派不一定装了 Boost，两种后端行为一致，没有就自动用 POSIX
if(TELEOP_UDP_BACKEND STREQUAL "AUTO")
  find_package(Boost 1.66 QUIET COMPONENTS system)
  if(Boost_FOUND)
    set(TELEOP_UDP_BACKEND "ASIO")
  else()
    set(TELEOP_UDP_BACKEND "POSIX")
  endif()
endif()

find_package(Threads REQUIRED)

if(TELEOP_UDP_BACKEND STREQUAL "ASIO")
  find_package(Boost 1.66 REQUIRED COMPONENTS system)
  set(UDP_SRC src/udp_asio.cpp)
else()
  set(UDP_SRC src/udp_posix.cpp)
endif()
message(STATUS "teleop_common：UDP 后端 = ${TELEOP_UDP_BACKEND}")

add_library(teleop_common STATIC ${UDP_SRC})
target_include_directories(teleop_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(teleop_common PROPERTIES POSITION_INDEPENDENT_CODE ON)   # 要链接进 ros2_control 插件（动态库）
target_link_libraries(teleop_common PUBLIC Threads::Threads)
# GCC 8（较旧的树莓派系统）的 std::filesystem 在单独的库里
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
  target_link_libraries(teleop_common PUBLIC stdc++fs)
endif()
target_compile_options(teleop_common PRIVATE -Wall -Wextra)
if(TELEOP_UDP_BACKEND STREQUAL "ASIO")
  target_link_libraries(teleop_common PRIVATE Boost::system)
endif()
add_library(teleop_common::teleop_common ALIAS teleop_common)

# ---------------- 测试 ----------------
option(TELEOP_COMMON_BUILD_TESTS "Build teleop_common tests" ON)
if(TELEOP_COMMON_BUILD_TESTS)
  add_executable(test_teleop_common test/test_common.cpp)
  target_link_libraries(test_teleop_common teleop_common)
  enable_testing()
  add_test(NAME test_teleop_common COMMAND test_teleop_common)
  add_executable(test_press_assist test/test_press_assist.cpp)
  target_link_libraries(test_press_assist teleop_common)
  target_compile_options(test_press_assist PRIVATE -Wall -Wextra)
  target_compile_definitions(test_press_assist PRIVATE PRESS_CASES="${CMAKE_CURRENT_SOURCE_DIR}/test/press_cases.csv")
  add_test(NAME test_press_assist COMMAND test_press_assist)
endif()

# ---------------- 工具（纯 C++，两端都能用） ----------------
option(TELEOP_COMMON_BUILD_TOOLS "Build mock_follower and udp_baseline" ON)
if(TELEOP_COMMON_BUILD_TOOLS)
  add_executable(mock_follower tools/mock_follower.cpp)
  target_link_libraries(mock_follower teleop_common)
  add_executable(udp_baseline tools/udp_baseline.cpp)
  target_link_libraries(udp_baseline teleop_common)
  install(TARGETS mock_follower udp_baseline RUNTIME DESTINATION bin)
endif()

# ---------------- 安装 / 导出（供 colcon 下游 find_package(teleop_common)） ----------------
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS teleop_common EXPORT teleop_commonTargets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT teleop_commonTargets NAMESPACE teleop_common:: DESTINATION share/teleop_common/cmake)
configure_package_config_file(cmake/teleop_commonConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/teleop_commonConfig.cmake
  INSTALL_DESTINATION share/teleop_common/cmake)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/teleop_commonConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/teleop_commonConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/teleop_commonConfigVersion.cmake
  DESTINATION share/teleop_common/cmake)
install(FILES package.xml DESTINATION share/teleop_common)
