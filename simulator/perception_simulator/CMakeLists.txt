cmake_minimum_required(VERSION 3.5)
project(perception_simulator_package)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++14")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(osqp REQUIRED)
find_package(absl REQUIRED)
find_package(perception_em_msgs REQUIRED)
find_package(localization_msgs REQUIRED)
find_package(logutility REQUIRED)
find_package(map_package REQUIRED)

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



set(pnc_map_folder ${CMAKE_CURRENT_LIST_DIR}/../../pnc_map)
set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../../common)
set(simulator_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)
set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/proto)
file(GLOB PLANNING_FILES
     ${proto_gen_folder}/*.pb.cc
     ${pnc_common_folder}/math/curve_math.cc
     ${pnc_common_folder}/math/vec2d.cc
     ${pnc_common_folder}/math/box2d.cc
     ${pnc_common_folder}/math/polygon2d.cc
     ${pnc_common_folder}/math/line_segment2d.cc
     ${pnc_common_folder}/math/line_segments.cc
     ${pnc_common_folder}/math/math_utils.cc
     ${pnc_common_folder}/file/file.cc
     ${pnc_common_folder}/gflags/global_gflags.cc
     ${pnc_common_folder}/time/time.cc
     ${pnc_common_folder}/third_party/collision_lib/gjk.cc
     ${pnc_common_folder}/util/coordinate.cc
     ${pnc_common_folder}/idm/intelligent_driver_model.cc
     ${pnc_common_folder}/truck_config/truck_config_provider.cc
#      ${pnc_common_folder}/truck_state/truck_state_provider.cc
#      ${simulator_common_folder}/scenario_interface/scenario_interface.cc
     ${simulator_common_folder}/transform_wgs84_utm/projection_tool.cc
     ${simulator_common_folder}/hdmap_interface/hdmap_interface.cc
     ${simulator_common_folder}/tinyxml/tinyxml2.cpp
    )

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)
include_directories(
    ${INCLUDE_DIRECTORIES}
    ${proto_gen_folder}
    )

include_directories(${logutility_INCLUDE_DIRS})

include_directories(${map_package_INCLUDE_DIRS})

ament_auto_add_executable(perception_simulator_node
               src/main.cpp
               src/object.cpp
               src/perception_node.cpp
               ${PLANNING_FILES}
               )

target_link_libraries(perception_simulator_node
                      glog::glog
                      ${Protobuf_LIBRARIES}
                      osqp::osqp
                      hpipm
                      absl::strings
                      ${logutility_LIBRARIES}
                      ${map_package_LIBRARIES}
                      )

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/simulator
        DESTINATION share/${PROJECT_NAME}/configs/)
