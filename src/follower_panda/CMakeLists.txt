cmake_minimum_required(VERSION 3.10)
project(follower_panda VERSION 0.1.0 LANGUAGES CXX)

# 真机 Panda 从端：libfranka + UDP，不依赖 ROS。只在连机械臂的电脑上编译：
#   cmake -S src/follower_panda -B build/panda -DCMAKE_PREFIX_PATH=<libfranka 安装或编译目录>
#   cmake --build build/panda -j
# Panda（FER）要用 libfranka 0.9.x；0.10 以后的版本面向 FR3，不能连 Panda。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Franka REQUIRED)
if(Franka_VERSION VERSION_GREATER_EQUAL 0.10)
  message(WARNING "follower_panda：libfranka ${Franka_VERSION} 面向 FR3，连接 Panda 需要 0.9.x")
endif()
find_package(Eigen3 REQUIRED)
set(TELEOP_COMMON_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../teleop_common ${CMAKE_BINARY_DIR}/teleop_common)

add_executable(follower_panda src/follower_panda.cpp)
target_link_libraries(follower_panda Franka::Franka Eigen3::Eigen teleop_common::teleop_common)
target_compile_options(follower_panda PRIVATE -Wall -Wextra)

add_executable(test_safety test/test_safety.cpp)
target_include_directories(test_safety PRIVATE src)
target_link_libraries(test_safety Eigen3::Eigen teleop_common::teleop_common)
enable_testing()
add_test(NAME test_safety COMMAND test_safety)
