cmake_minimum_required(VERSION 3.8)
project(pnc)

if(NOT DEFINED CMAKE_INTERFACE_CONFIG_DIR)
  set(CMAKE_INTERFACE_CONFIG_DIR ${CMAKE_CURRENT_SOURCE_DIR}/modules/devops/src/build/platform/linux/cmake)
endif()

include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)

# Dual-mode build detection: standalone vs workspace
if(NOT DEFINED ROS2_PROTO_MSG)
  # Standalone build - set apollo/pavaro header paths from thirdparty
  set(ABS_THRLIB_DIR "$ENV{PROJECT_LOCAL_THRLIB}")
  set(ABS_DEST_DIR "$ENV{TARGET_DESTDIR}")

  set(APOLLO_INCLUDE_DIR ${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/apollo/include)
  set(ROS2_PROTO_MSG ${APOLLO_INCLUDE_DIR}/pavaro)

  # Add link directories for standalone build
  link_directories(${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/apollo/lib)
  link_directories(${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/ros2_dep/lib)
  link_directories(${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/interface/lib)

  # Add include directories for standalone build
  include_directories(${APOLLO_INCLUDE_DIR})
  include_directories(${ROS2_PROTO_MSG})
  include_directories(${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/apollo/include/proto)
  include_directories(${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/ros2_dep/include)

  # Interface include directories (all protobuf message domains)
  file(GLOB INTERFACE_DIRS "${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/interface/*/include")
  include_directories(${INTERFACE_DIRS})
else()
  message(STATUS "pnc: Workspace build mode detected")
endif()

# Read version from local version.json
include(${CMAKE_INTERFACE_CONFIG_DIR}/common.cmake)
get_module_version("${CMAKE_CURRENT_SOURCE_DIR}/version.json" module_version)
if(NOT module_version)
    set(module_version "0.1.0")
endif()
message(STATUS "pnc module version: ${module_version}")

# ── 单元测试支持 ──（CI 单测集成说明 步骤 1）
option(ENABLE_GTEST "Build unit tests" OFF)
if(DEFINED ENV{UT_COMPILE} AND "$ENV{UT_COMPILE}" STREQUAL "true")
    set(ENABLE_GTEST ON CACHE BOOL "" FORCE)
endif()
# BUILD_TEST 兼容别名：devops build_env.sh 在 CI -U 时注入 -DBUILD_TEST=ON，
# 本地 planning_ut.sh / control_ut.sh 等也传该开关；命中即等价开启 ENABLE_GTEST。
if(BUILD_TEST)
    set(ENABLE_GTEST ON CACHE BOOL "" FORCE)
endif()

if(ENABLE_GTEST)
    enable_testing()
endif()
# 测试子目录在 modules/{planning,control,safety_guardian} 的 CMakeLists.txt
# 里按 ENABLE_GTEST 引入（pnc 的 test/ 分布在三个模块下）。

# Add subdirectories for packages
add_subdirectory(modules)

# Install DAG files
file(GLOB DAG_FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/dag/*.dag
)
install(FILES ${DAG_FILES} DESTINATION dag/)
install(FILES ${DAG_FILES} DESTINATION apollo/dag/)

# Install config directory (now in modules/)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/modules/configs/
    DESTINATION conf/pnc)
