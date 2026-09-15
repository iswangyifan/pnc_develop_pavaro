cmake_minimum_required(VERSION 3.5)
project(perception_simulator_package)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++17")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
set(CMAKE_BUILD_TYPE "Relese")

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(osqp REQUIRED)
# find_package(absl REQUIRED)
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
# find_package(absl REQUIRED)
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
find_package(tf2_geometry_msgs REQUIRED)
find_package(perception_nn_msgs REQUIRED) 
find_package(platoon_control_msgs REQUIRED)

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

set(simulator_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)
# set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/proto)
file(GLOB PLANNING_FILES
     ${simulator_common_folder}/transform_wgs84_utm/projection_tool.cc
     ${simulator_common_folder}/hdmap_interface/hdmap_interface.cc
     ${simulator_common_folder}/tinyxml/tinyxml2.cpp
    )

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)
include_directories(
    ${INCLUDE_DIRECTORIES}
#     ${proto_gen_folder}
    )

include_directories(${pnc_common_package_INCLUDE_DIRS})

include_directories(${map_package_INCLUDE_DIRS})

add_executable(perception_simulator_node
               src/main.cc
               src/object.cc
               src/perception_node.cc
               src/lead_vehicle_sim.cc
               ${PLANNING_FILES}
               )

target_link_libraries(perception_simulator_node
                      glog::glog
                      ${Protobuf_LIBRARIES}
                      osqp::osqp
                      hpipm
                #       absl::strings
                      ${logutility_LIBRARIES}
                      ${map_package_LIBRARIES}
                      )

ament_target_dependencies(perception_simulator_node
                      rclcpp
                      geometry_msgs
                      visualization_msgs
                      common_msgs
                      chart_msgs
                      chassis_msgs
                      control_msgs
                      localization_msgs
                      tf2
                      tf2_geometry_msgs
                      perception_em_msgs
                      perception_nn_msgs
                      platoon_control_msgs
                      planning_msgs
                      routing_msgs
                      map_package
                      pnc_common_package
                      platoon_control_msgs
                      )

ament_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/simulator
        DESTINATION share/${PROJECT_NAME}/configs/)

install(TARGETS perception_simulator_node
        DESTINATION
        ARCHIVE DESTINATION lib/${PROJECT_NAME}
        LIBRARY DESTINATION lib/${PROJECT_NAME}
        RUNTIME DESTINATION lib/${PROJECT_NAME})
