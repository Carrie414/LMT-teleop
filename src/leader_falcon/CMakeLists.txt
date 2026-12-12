cmake_minimum_required(VERSION 3.16)
project(leader_falcon VERSION 0.2.0 LANGUAGES CXX)

# Leader 程序：纯 C++ + CMake，不依赖 ROS。
#   在 teleop_ws 里用 colcon 构建，或单独构建（PC B / 树莓派）：
#     cmake -S src/leader_falcon -B build/leader -DDHD_ROOT=$HOME/chai3d/external/DHD
#     cmake --build build/leader -j
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ---- teleop_common：优先用已安装的（colcon），否则直接把源码目录加进来（单独构建） ----
find_package(teleop_common QUIET)
if(NOT teleop_common_FOUND)
  message(STATUS "leader_falcon: teleop_common not installed, building it from ../teleop_common")
  set(TELEOP_COMMON_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../teleop_common ${CMAKE_BINARY_DIR}/teleop_common)
endif()

# ---- DHD SDK（Force Dimension，CHAI3D 自带在 external/DHD 下） ----
set(DHD_ROOT "$ENV{DHD_ROOT}" CACHE PATH "Path to the DHD SDK (folder containing include/dhdc.h)")
find_path(DHD_INCLUDE_DIR dhdc.h HINTS ${DHD_ROOT}/include ${DHD_ROOT})
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm")
  set(_dhd_arch_dirs lin-aarch64 lin-armv7l lin-arm lin-armv7 lin-aarch64-gcc lin-armv7l-gcc)
else()
  set(_dhd_arch_dirs lin-x86_64 lin-x86_64-gcc lin-x86_64-clang)
endif()
set(_dhd_hints)
foreach(d ${_dhd_arch_dirs})
  list(APPEND _dhd_hints ${DHD_ROOT}/lib/${d} ${DHD_ROOT}/lib/release/${d})
endforeach()
find_library(DHD_LIBRARY NAMES dhd libdhd.a HINTS ${_dhd_hints} ${DHD_ROOT}/lib)

set(LEADER_SRC src/leader_main.cpp src/leader_core.cpp src/mock_device.cpp)
if(DHD_INCLUDE_DIR AND DHD_LIBRARY)
  message(STATUS "leader_falcon: DHD SDK found: ${DHD_LIBRARY}")
  list(APPEND LEADER_SRC src/dhd_device.cpp)
  set(HAVE_DHD ON)
  # 设备硬件看门狗 dhdSetWatchdog()：程序卡住（例如虚拟机停顿）时由设备固件自动断力。
  # 老版本 SDK 可能没有这个函数，所以先只编译检查头文件里有没有声明。
  include(CheckCXXSourceCompiles)
  set(CMAKE_REQUIRED_INCLUDES ${DHD_INCLUDE_DIR})
  set(_saved_try_type ${CMAKE_TRY_COMPILE_TARGET_TYPE})
  set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
  check_cxx_source_compiles("#include <dhdc.h>\nint f() { return dhdSetWatchdog(160); }"
                            LEADER_DHD_HAS_WATCHDOG)
  set(CMAKE_TRY_COMPILE_TARGET_TYPE ${_saved_try_type})
  unset(CMAKE_REQUIRED_INCLUDES)
  if(LEADER_DHD_HAS_WATCHDOG)
    message(STATUS "leader_falcon: dhdSetWatchdog available (hardware force watchdog)")
  else()
    message(WARNING "leader_falcon: this DHD SDK has no dhdSetWatchdog(); the hardware force watchdog "
                    "is unavailable (leader_falcon refuses to open the Falcon unless require_hw_watchdog=false)")
  endif()
else()
  message(WARNING "leader_falcon: DHD SDK NOT found -> only --device=mock is available. "
                  "Set -DDHD_ROOT=<chai3d>/external/DHD to enable the Falcon.")
  set(HAVE_DHD OFF)
endif()

add_executable(leader_falcon ${LEADER_SRC})
target_include_directories(leader_falcon PRIVATE src)
target_link_libraries(leader_falcon teleop_common::teleop_common)
target_compile_options(leader_falcon PRIVATE -Wall -Wextra)
if(HAVE_DHD)
  target_compile_definitions(leader_falcon PRIVATE LEADER_WITH_DHD)
  if(LEADER_DHD_HAS_WATCHDOG)
    target_compile_definitions(leader_falcon PRIVATE LEADER_DHD_HAS_WATCHDOG)
  endif()
  target_include_directories(leader_falcon PRIVATE ${DHD_INCLUDE_DIR})
  # DHD 静态库还需要 usb-1.0 / pthread / rt / dl
  find_library(USB1_LIBRARY usb-1.0)
  target_link_libraries(leader_falcon ${DHD_LIBRARY} ${USB1_LIBRARY} pthread rt dl)
endif()

# ---- 力限制最小测试（子任务 1.2：发力之前先确认 10 N 限力生效） ----
if(HAVE_DHD)
  add_executable(falcon_force_test src/falcon_force_test.cpp src/leader_core.cpp)
  target_include_directories(falcon_force_test PRIVATE src ${DHD_INCLUDE_DIR})
  target_link_libraries(falcon_force_test teleop_common::teleop_common ${DHD_LIBRARY} ${USB1_LIBRARY} pthread rt dl)
  if(LEADER_DHD_HAS_WATCHDOG)
    target_compile_definitions(falcon_force_test PRIVATE LEADER_DHD_HAS_WATCHDOG)
  endif()
  install(TARGETS falcon_force_test RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

# ---- 单元测试（不需要设备） ----
option(LEADER_BUILD_TESTS "Build leader_falcon unit tests" ON)
if(LEADER_BUILD_TESTS)
  add_executable(test_leader_core test/test_leader_core.cpp src/leader_core.cpp)
  target_include_directories(test_leader_core PRIVATE src)
  target_link_libraries(test_leader_core teleop_common::teleop_common)
  enable_testing()
  add_test(NAME test_leader_core COMMAND test_leader_core)
endif()

install(TARGETS leader_falcon RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS leader_falcon RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
