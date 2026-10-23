cmake_minimum_required(VERSION 3.5)

project(control_package)

# For sub-packages in modules/<module>/modules/<sub-package>/, path must be ../../cmake
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
include(FindPavaroDeps)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 17)  # pavaro 0.7.435 managed headers need string_view
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-std=c++17)
endif()

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=uninitialized")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-local-addr")

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the build type" FORCE)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")

include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)

# Protobuf dependency
find_package(Protobuf REQUIRED)

find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_pavaro_dependency(Eigen3 REQUIRED)
find_pavaro_dependency(Boost REQUIRED COMPONENTS system thread program_options)
find_pavaro_dependency(osqp REQUIRED)
#find_pavaro_dependency(absl REQUIRED)  # Optional, commented out for now

# Git version tracking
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

add_definitions("-DVERSION=\"${PROJECT_NAME}.${GIT_COMMIT_BRANCH}.${GIT_COMMIT_HASH}\"")

# Gather all source files
file(GLOB CONTROL_FILES
     ${CMAKE_CURRENT_LIST_DIR}/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.cc)

# Filter out test files and main
LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+main[.]+cc") #remove main.cc

# Include directories
include_directories(
    ${CMAKE_CURRENT_LIST_DIR}/../
    ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto
    ${ROS2_PROTO_MSG}
    ${GUARD_DIR}/include/guard_alarm_reporter
)

include_directories(${Boost_INCLUDE_DIRS})

# Link directories for ROS2 messages
# zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
link_directories(
  ${ROS2_PROTO_MSG}/map_package
  ${ROS2_PROTO_MSG}/canbus_sensor_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/perception_nn_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/visualization_msgs
  ${ROS2_PROTO_MSG}/platoon_control_msgs
  ${ROS2_PROTO_MSG}/routing_msgs
  ${ROS2_PROTO_MSG}/safety_guardian_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
  ${GUARD_DIR}/lib
)

# Create shared library
set(PROJECT_NAME_LIB control_component)
add_library(${PROJECT_NAME_LIB} SHARED ${CONTROL_FILES})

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
# zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
set(dependences
        std_msgs
        control_msgs
        planning_msgs
        chassis_msgs
        localization_msgs
        visualization_msgs
        perception_em_msgs
        perception_nn_msgs
        platoon_control_msgs
        pnc_common
        routing_msgs
        safety_guardian_msgs
        guard_alarm_reporter
)

target_link_libraries(${PROJECT_NAME_LIB}
                      gflags
                      glog::glog
                      Eigen3::Eigen
                      Boost::system
                      Boost::thread
                      Boost::program_options
                      osqp::osqp
                      ${PROTOBUF_LIBRARIES}
                      #absl::strings
                      ${dependences}
                      ${APOLLO_CORE_LIBRARIES}
                      ${APOLLO_MSG_LIBRARIES}
                      )

# Install library
install(TARGETS ${PROJECT_NAME_LIB}
        DESTINATION lib/)

# Install module descriptor
file(GLOB MODULE_FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/module/*.module
)
install(FILES ${MODULE_FILES} DESTINATION module/)
