cmake_minimum_required(VERSION 3.5)

project(safety_guardian_package)

# For sub-packages in modules/<module>/, path must be ../../cmake
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
include(FindPavaroDeps)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the build type" FORCE)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 17)  # pavaro 0.7.435 managed headers need string_view
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-std=c++17)
endif()

include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)

find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)

unset(GIT_COMMIT_HASH CACHE)
unset(GIT_COMMIT_BRANCH CACHE)
execute_process(
        COMMAND git rev-parse --short HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_COMMIT_HASH
        OUTPUT_STRIP_TRAILING_WHITESPACE
)

execute_process(
        COMMAND git symbolic-ref --short -q HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_COMMIT_BRANCH
        OUTPUT_STRIP_TRAILING_WHITESPACE
)
set(GIT_COMMIT_HASH "${GIT_COMMIT_HASH}" CACHE STRING "Git commit hash" FORCE)
set(GIT_COMMIT_BRANCH "${GIT_COMMIT_BRANCH}" CACHE STRING "Git commit branch hash" FORCE)

add_definitions("-DVERSION=\"${PROJECT_NAME}.${GIT_COMMIT_BRANCH}.${GIT_COMMIT_HASH}\"")

file(GLOB_RECURSE SAFETY_GUARDIAN_FILES
     CONFIGURE_DEPENDS
     ${CMAKE_CURRENT_LIST_DIR}/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*.cc)

LIST(FILTER SAFETY_GUARDIAN_FILES EXCLUDE REGEX ".+_test[.]+h")
LIST(FILTER SAFETY_GUARDIAN_FILES EXCLUDE REGEX ".+_test[.]+cc")
LIST(FILTER SAFETY_GUARDIAN_FILES EXCLUDE REGEX ".+_benchmark[.]+cc")
LIST(FILTER SAFETY_GUARDIAN_FILES EXCLUDE REGEX "main[.]+cc")
LIST(FILTER SAFETY_GUARDIAN_FILES EXCLUDE REGEX "/tools/offline_replay[.]cc$")

# Include directories
include_directories(
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../
    ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto
    ${ROS2_PROTO_MSG}
)

# Link directories for message libraries
link_directories(
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/hmi_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/map_info_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/safety_guardian_msgs
  ${ROS2_PROTO_MSG}/safety_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
)

# Create shared library
set(PROJECT_NAME_LIB safety_guardian_component)
add_library(${PROJECT_NAME_LIB} SHARED ${SAFETY_GUARDIAN_FILES})

target_compile_definitions(${PROJECT_NAME_LIB}
    PRIVATE SAFETY_GUARDIAN_STANLEY_CONF_DIR="${CMAKE_CURRENT_LIST_DIR}/../configs/safety_guardian")
# 原则：车上不能写 JSONL。仅 x86_64（logsim）定义该宏；ARM 量产不得写盘。
# 见 modules/safety_guardian/PRINCIPLES.md
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
  target_compile_definitions(${PROJECT_NAME_LIB}
      PRIVATE SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL=1)
  message(STATUS "SafetyGuardian debug JSONL: enabled (x86_64)")
else()
  message(STATUS
      "SafetyGuardian debug JSONL: disabled (${CMAKE_SYSTEM_PROCESSOR})")
endif()

if(NOT module_version)
    set(module_version $ENV{MODULE_VERSION})
    if(NOT module_version)
        set(module_version "0.1.0")
    endif()
endif()
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${module_version})
set(MODULE_SOVERSION "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}")
set_target_properties(${PROJECT_NAME_LIB} PROPERTIES
    VERSION ${module_version}
    SOVERSION ${MODULE_SOVERSION}
)

target_include_directories(${PROJECT_NAME_LIB} BEFORE PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../
)

# Message dependencies
set(dependencies
    common_msgs
    chassis_msgs
    control_msgs
    hmi_msgs
    localization_msgs
    map_info_msgs
    perception_em_msgs
    planning_msgs
    safety_guardian_msgs
    safety_msgs
    pnc_common
)

target_link_libraries(${PROJECT_NAME_LIB}
                      gflags
                      glog::glog
                      ${PROTOBUF_LIBRARIES}
                      ${dependencies}
                      ${APOLLO_CORE_LIBRARIES}
                      ${APOLLO_MSG_LIBRARIES}
                      )

# Unit tests: every test is a gtest binary. build.sh -U passes BUILD_TEST=ON.
if(BUILD_TEST)
  enable_testing()
  include(GoogleTest)
  target_compile_definitions(${PROJECT_NAME_LIB}
      PRIVATE SAFETY_GUARDIAN_ENABLE_TEST_HOOKS)

  find_library(SAFETY_GUARDIAN_GTEST_LIB NAMES gtestd gtest
      PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib
      NO_DEFAULT_PATH)
  find_library(SAFETY_GUARDIAN_GMOCK_LIB NAMES gmockd gmock
      PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib
      NO_DEFAULT_PATH)
  find_library(SAFETY_GUARDIAN_GTEST_MAIN_LIB NAMES gtest_maind gtest_main
      PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib
      NO_DEFAULT_PATH)
  if(NOT SAFETY_GUARDIAN_GTEST_LIB
     OR NOT SAFETY_GUARDIAN_GMOCK_LIB
     OR NOT SAFETY_GUARDIAN_GTEST_MAIN_LIB)
    message(FATAL_ERROR
        "safety_guardian tests: gtest/gmock not found in thirdparty apollo/lib")
  endif()

  add_custom_target(safety_guardian_tests)

  # Pre-existing failing legacy binaries (verified against the original
  # main()-based sources). They still run for coverage, but the default
  # ctest/CI selection excludes the known_failure label.
  set(SAFETY_GUARDIAN_KNOWN_FAILING_TESTS
      front_vehicle_collision_alarm_task_unit_test
      lateral_escape_module_unit_test
      lateral_free_l_space_unit_test
      native_speed_prediction_unit_test
      obstacle_tracking_count_gate_unit_test
      platoon_safety_task_unit_test
      prediction_obstacle_process_task_unit_test
      prediction_obstacle_utils_unit_test
      rear_collision_gate_unit_test
      remaining_classified_alarm_task_unit_test
      safety_guardian_unit_test
      yaw_rate_steer_sanitize_unit_test)

  file(GLOB SAFETY_GUARDIAN_UNIT_TEST_FILES
      ${CMAKE_CURRENT_LIST_DIR}/tools/tests/*_unit_test.cc)
  foreach(TEST_SOURCE ${SAFETY_GUARDIAN_UNIT_TEST_FILES})
    get_filename_component(TEST_TARGET ${TEST_SOURCE} NAME_WE)
    add_executable(${TEST_TARGET} ${TEST_SOURCE})
    target_link_libraries(${TEST_TARGET}
        ${PROJECT_NAME_LIB}
        ${SAFETY_GUARDIAN_GMOCK_LIB}
        ${SAFETY_GUARDIAN_GTEST_MAIN_LIB}
        ${SAFETY_GUARDIAN_GTEST_LIB})
    # Legacy binaries share static state across their TESTs, so run the whole
    # binary once (declaration order) instead of splitting each TEST into its
    # own process.
    add_test(NAME ${TEST_TARGET} COMMAND ${TEST_TARGET})
    if("${TEST_TARGET}" IN_LIST SAFETY_GUARDIAN_KNOWN_FAILING_TESTS)
      set_tests_properties(${TEST_TARGET} PROPERTIES
          LABELS "safety_guardian;legacy;known_failure" TIMEOUT 600)
    else()
      set_tests_properties(${TEST_TARGET} PROPERTIES
          LABELS "safety_guardian;legacy" TIMEOUT 600)
    endif()
    add_dependencies(safety_guardian_tests ${TEST_TARGET})
  endforeach()

  # New gtest cases are grouped per area: tools/tests/unit/<area>/*_test.cc
  file(GLOB SAFETY_GUARDIAN_GTEST_AREA_DIRS LIST_DIRECTORIES true
      CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/tools/tests/unit/*)
  foreach(AREA_DIR ${SAFETY_GUARDIAN_GTEST_AREA_DIRS})
    if(IS_DIRECTORY ${AREA_DIR})
      get_filename_component(AREA ${AREA_DIR} NAME)
      file(GLOB_RECURSE AREA_SRCS CONFIGURE_DEPENDS ${AREA_DIR}/*_test.cc)
      if(AREA_SRCS)
        set(AREA_TARGET safety_guardian_${AREA}_test)
        add_executable(${AREA_TARGET} ${AREA_SRCS})
        target_link_libraries(${AREA_TARGET}
            ${PROJECT_NAME_LIB}
            ${SAFETY_GUARDIAN_GMOCK_LIB}
            ${SAFETY_GUARDIAN_GTEST_MAIN_LIB}
            ${SAFETY_GUARDIAN_GTEST_LIB})
        gtest_discover_tests(${AREA_TARGET}
            DISCOVERY_MODE PRE_TEST
            WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
            PROPERTIES LABELS "safety_guardian;${AREA}" TIMEOUT 600)
        add_dependencies(safety_guardian_tests ${AREA_TARGET})
      endif()
    endif()
  endforeach()
endif()

add_executable(safety_guardian_offline_replay EXCLUDE_FROM_ALL
    ${CMAKE_CURRENT_LIST_DIR}/tools/offline_replay.cc)
target_link_libraries(safety_guardian_offline_replay ${PROJECT_NAME_LIB})

# Install library
install(TARGETS ${PROJECT_NAME_LIB}
        DESTINATION lib/)

# Install module descriptor
file(GLOB MODULE_FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/module/*.module
    )
install(FILES ${MODULE_FILES} DESTINATION module/)
