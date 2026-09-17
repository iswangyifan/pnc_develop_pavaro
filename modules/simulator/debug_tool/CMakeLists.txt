cmake_minimum_required(VERSION 3.5)
project(debug_tool_package)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++17")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
#set(CMAKE_BUILD_TYPE "Release")

# Default to C99
if(NOT CMAKE_C_STANDARD)
        set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 17)

if(CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
        # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
        add_compile_options(-std=c++17)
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
include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)

#find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development)
#find_package(planning_msgs REQUIRED)
#find_package(control_msgs REQUIRED)
#find_package(localization_msgs REQUIRED)
#find_package(perception_nn_msgs REQUIRED)
#find_package(perception_em_msgs REQUIRED)
#find_package(routing_msgs REQUIRED)
#find_package(common_msgs REQUIRED)
#find_package(chassis_msgs REQUIRED)
#find_package(rviz_2d_overlay_msgs REQUIRED)
#find_package(logutility REQUIRED)
#find_package(platoon_control_msgs REQUIRED)

#find_package(pnc_common_package REQUIRED)

find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(osqp REQUIRED)
#find_package(logutility REQUIRED)
#find_package(geometry_msgs REQUIRED)
#find_package(visualization_msgs REQUIRED)
#find_package(common_msgs REQUIRED)
#find_package(chart_msgs REQUIRED)
#find_package(chassis_msgs REQUIRED)
#find_package(control_msgs REQUIRED)
#find_package(localization_msgs REQUIRED)
#find_package(perception_em_msgs REQUIRED)
#find_package(planning_msgs REQUIRED)
#find_package(routing_msgs REQUIRED)
#find_package(perception_nn_msgs REQUIRED)
#find_package(rviz_2d_overlay_msgs REQUIRED)
#find_package(tf2_geometry_msgs REQUIRED)
#find_package(rclcpp_components REQUIRED)
# find_package(absl REQUIRED)


include_directories(${Python3_INCLUDE_DIRS})

#find_package(calibration_msgs REQUIRED)

#include_directories(${pnc_common_package_INCLUDE_DIRS})

#execute_process(
#        COMMAND git rev-parse --short HEAD
#        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
#        OUTPUT_VARIABLE GIT_COMMIT_HASH
#        OUTPUT_STRIP_TRAILING_WHITESPACE
#)
#execute_process(
#        COMMAND git symbolic-ref --short -q HEAD
#        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
#        OUTPUT_VARIABLE GIT_COMMIT_BRANCH
#        OUTPUT_STRIP_TRAILING_WHITESPACE
#)
#add_definitions("-DVERSION=\"${PROJECT_NAME}.${GIT_COMMIT_BRANCH}.${GIT_COMMIT_HASH}\"")

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../)

message("===================== ${INCLUDE_DIRECTORIES}")

include_directories(
        ${ROS2_PROTO_MSG}
        ${INCLUDE_DIRECTORIES}
        ${CMAKE_CURRENT_LIST_DIR}/planning_debug/
        ${proto_gen_folder}
        ${TOP_PNC_CMAKE_SOURCE_DIR}
        ${PNC_SIMULATOR_SOURCE_DIR}
        ${TOP_PNC_CMAKE_BINARY_DIR}
        ${TOP_SWCS_SOURCE_DIR}/common/tf2/include
        ${TOP_SWCS_SOURCE_DIR}/common/tf2_ros/include
        ${PNC_SOURCE_DIR}/build-special/proto
        ${PNC_SOURCE_DIR}
        ${PNC_BINARY_DIR}/simulator/proto
        /usr/local/lib/python3.10/dist-packages/numpy/_core/include)

link_directories(
    ${ROS2_PROTO_MSG}/geometry_msgs
    ${ROS2_PROTO_MSG}/visualization_msgs
    ${ROS2_PROTO_MSG}/common_msgs
    ${ROS2_PROTO_MSG}/chart_msgs
    ${ROS2_PROTO_MSG}/chassis_msgs
    ${ROS2_PROTO_MSG}/control_msgs
    ${ROS2_PROTO_MSG}/localization_msgs
    ${ROS2_PROTO_MSG}/perception_em_msgs
    ${ROS2_PROTO_MSG}/planning_msgs
    ${ROS2_PROTO_MSG}/routing_msgs
    ${ROS2_PROTO_MSG}/safety_msgs
    ${TOP_PNC_CMAKE_BINARY_DIR}/common
    ${PNC_BINSRY_DIR}/simulator/proto
)
set(dependencies
       geometry_msgs
       visualization_msgs
       common_msgs
       chart_msgs
       chassis_msgs
       control_msgs
       localization_msgs
       perception_em_msgs
       perception_nn_msgs
       platoon_control_msgs
       planning_msgs
       routing_msgs
       pnc_common
       rviz_2d_overlay
       rosgraph_msgs
       calibration_msgs
       safety_msgs
#        guard_alarm_reporter
)

#add_executable(planning_debug_tool_node
#        planning_debug/planning_main.cpp
#        planning_debug/planning_debug_tool.cpp
#)

#target_link_libraries(planning_debug_tool_node
#        ${Protobuf_LIBRARIES}
#        glog::glog
#        Python3::Python
#        ${logutility_LIBRARIES}
#)

#ament_target_dependencies(planning_debug_tool_node
#        rclcpp
#        geometry_msgs
#        visualization_msgs
#        common_msgs
#        chart_msgs
#        chassis_msgs
#        control_msgs
#        localization_msgs
#        tf2
#        perception_em_msgs
#        perception_nn_msgs
#        platoon_control_msgs
#        planning_msgs
#        routing_msgs
#        pnc_common_package
#        rviz_2d_overlay_msgs
#        tf2_geometry_msgs
#        rclcpp_components
#        calibration_msgs
#)

add_library(planning_debug_tool_component SHARED
        planning_debug/planning_debug_tool.cpp
)

target_link_libraries(planning_debug_tool_component
        ${Protobuf_LIBRARIES}
        glog::glog
        Python3::Python
        ${dependencies}
        #${logutility_LIBRARIES}
)

#ament_target_dependencies(planning_debug_tool_component
#        rclcpp
#        geometry_msgs
#        visualization_msgs
#        common_msgs
#        chart_msgs
#        chassis_msgs
#        control_msgs
#        localization_msgs
#        tf2
#        perception_em_msgs
#        perception_nn_msgs
#        platoon_control_msgs
#        planning_msgs
#        routing_msgs
#        pnc_common_package
#        rviz_2d_overlay_msgs
#        tf2_geometry_msgs
#        rclcpp_components
#        calibration_msgs
#)
#rclcpp_components_register_nodes(planning_debug_tool_component "deepway::simulator::planning::DebugTool")

#add_executable(control_debug_tool_node
#        control_debug/control_main.cpp
#        control_debug/control_debug_tool.cpp
#)

#target_link_libraries(control_debug_tool_node
#        ${Protobuf_LIBRARIES}
#        glog::glog
#        Python3::Python
#        ${logutility_LIBRARIES}
#)

#ament_target_dependencies(control_debug_tool_node
#        rclcpp
#        geometry_msgs
#        visualization_msgs
#        common_msgs
#        chart_msgs
#        chassis_msgs
#        control_msgs
#        localization_msgs
#        tf2
#        perception_em_msgs
#        perception_nn_msgs
#        platoon_control_msgs
#        planning_msgs
#        routing_msgs
#        pnc_common_package
#        rviz_2d_overlay_msgs
#        tf2_geometry_msgs
#        rclcpp_components
#        calibration_msgs
#)

#add_library(control_debug_tool_component SHARED
#        control_debug/control_debug_tool.cpp
#)

#target_link_libraries(control_debug_tool_component
#        ${Protobuf_LIBRARIES}
#        ${dependencies}
#        glog::glog
#        Python3::Python
#)

#ament_target_dependencies(control_debug_tool_component
#        rclcpp
#        geometry_msgs
#        visualization_msgs
#        common_msgs
#        chart_msgs
#        chassis_msgs
#        control_msgs
#        localization_msgs
#        tf2
#        perception_em_msgs
#        perception_nn_msgs
#        platoon_control_msgs
#        planning_msgs
#        routing_msgs
#        pnc_common_package
#        rviz_2d_overlay_msgs
#        tf2_geometry_msgs
#        rclcpp_components
#        calibration_msgs
#)
#rclcpp_components_register_nodes(control_debug_tool_component "deepway::simulator::control::DebugTool")
#ament_package()

#install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(NOT module_version)
    set(module_version $ENV{MODULE_VERSION})
    if(NOT module_version)
        set(module_version "0.1.0")
    endif()
endif()
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${module_version})
set(MODULE_SOVERSION "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}")
set_target_properties(planning_debug_tool_component PROPERTIES
    VERSION ${module_version}
    SOVERSION ${MODULE_SOVERSION}
)

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/
        DESTINATION conf/pnc/)

install(TARGETS planning_debug_tool_component
        DESTINATION
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib)

#install(TARGETS control_debug_tool_component
#        DESTINATION
#        ARCHIVE DESTINATION lib
#        LIBRARY DESTINATION lib
#        RUNTIME DESTINATION lib)

file(GLOB MODULE_FILES
        ${CMAKE_CURRENT_SOURCE_DIR}/module/*.module
    )
install(FILES ${MODULE_FILES} DESTINATION module/)
