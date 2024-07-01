cmake_minimum_required(VERSION 3.5)
project(debug_tool_package)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++14")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 14)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
  add_compile_options(-std=c++14)
endif()

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=uninitialized")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=conversion")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-variable")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-result") 
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=undefined -fno-sanitize-recover=all")
# set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=undefined")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-local-addr")

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development)
find_package(planning_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(localization_msgs REQUIRED)
find_package(perception_nn_msgs REQUIRED)
find_package(perception_em_msgs REQUIRED)
find_package(routing_msgs REQUIRED)
find_package(common_msgs REQUIRED)
find_package(chassis_msgs REQUIRED)
find_package(rviz_2d_overlay_msgs REQUIRED)
find_package(logutility REQUIRED)

find_package(pnc_common_package REQUIRED)

find_package(Protobuf REQUIRED) 
find_package(gflags REQUIRED)
find_package(glog REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(osqp REQUIRED)
find_package(absl REQUIRED)
find_package(logutility REQUIRED) 
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(common_msgs REQUIRED)
find_package(chart_msgs REQUIRED)
find_package(chassis_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(localization_msgs REQUIRED)
find_package(perception_em_msgs REQUIRED)
find_package(planning_msgs REQUIRED)
find_package(routing_msgs REQUIRED)  
find_package(tf2 REQUIRED)
find_package(perception_nn_msgs REQUIRED) 

include_directories(${Python3_INCLUDE_DIRS})
include_directories(${logutility_INCLUDE_DIRS})

ament_auto_find_build_dependencies()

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

set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/proto)
set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../../common)
file(GLOB PLANNING_FILES
     ${proto_gen_folder}/*.pb.cc
     ${pnc_common_folder}/file/file.cc
     ${pnc_common_folder}/math/box2d.cc
     ${pnc_common_folder}/math/math_utils.cc
     ${pnc_common_folder}/math/polygon2d.cc
     ${pnc_common_folder}/math/vec2d.cc
     ${pnc_common_folder}/gflags/global_gflags.cc
     ${pnc_common_folder}/truck_config/truck_config_provider.cc
     ${pnc_common_folder}/time/time.cc     
     ${pnc_common_folder}/third_party/collision_lib/gjk.cc
     ${pnc_common_folder}/math/line_segments.cc
     ${pnc_common_folder}/math/line_segment2d.cc
    )

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)

include_directories(
    ${INCLUDE_DIRECTORIES}
    ${proto_gen_folder})

ament_auto_add_executable(planning_debug_tool_node
                          planning_debug/planning_main.cpp
                          planning_debug/planning_debug_tool.cpp
                          ${PLANNING_FILES}
                          )

target_link_libraries(planning_debug_tool_node
                      ${Protobuf_LIBRARIES}
                      glog::glog
                      python3.8
                      ${logutility_LIBRARIES}
                      )

ament_auto_add_executable(control_debug_tool_node
                          control_debug/control_main.cpp
                          control_debug/control_debug_tool.cpp
                          ${PLANNING_FILES}
                          )

target_link_libraries(control_debug_tool_node
                      ${Protobuf_LIBRARIES}
                      glog::glog
                      python3.8
                      ${logutility_LIBRARIES}
                      )

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/
        DESTINATION share/${PROJECT_NAME}/configs/)
