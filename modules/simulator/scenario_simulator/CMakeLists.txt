cmake_minimum_required(VERSION 3.5)
project(scenario_simulator_package)

set(CMAKE_CXX_STANDARD 17)  # pavaro 0.7.435 managed headers need string_view
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++17")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type -Werror=return-local-addr")

include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)

find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

set(proto_gen_folder ${PNC_SOURCE_DIR}/build-special/proto)

include_directories(
        ${ROS2_PROTO_MSG}
        ${CMAKE_CURRENT_LIST_DIR}/..
        ${CMAKE_CURRENT_LIST_DIR}
        ${proto_gen_folder}
        ${PNC_SOURCE_DIR}
        ${PNC_SOURCE_DIR}/safety_guardian
        ${PNC_SOURCE_DIR}/build-special/proto
)

link_directories(
        ${ROS2_PROTO_MSG}/geometry_msgs
        ${ROS2_PROTO_MSG}/visualization_msgs
        ${ROS2_PROTO_MSG}/common_msgs
        ${ROS2_PROTO_MSG}/chassis_msgs
        ${ROS2_PROTO_MSG}/control_msgs
        ${ROS2_PROTO_MSG}/localization_msgs
        ${ROS2_PROTO_MSG}/perception_em_msgs
        ${ROS2_PROTO_MSG}/perception_nn_msgs
        ${ROS2_PROTO_MSG}/planning_msgs
        ${ROS2_PROTO_MSG}/routing_msgs
        ${ROS2_PROTO_MSG}/platoon_control_msgs
        ${PNC_BINARY_DIR}/common
)

set(dependencies
        geometry_msgs
        visualization_msgs
        common_msgs
        chassis_msgs
        control_msgs
        localization_msgs
        perception_em_msgs
        perception_nn_msgs
        platoon_control_msgs
        planning_msgs
        routing_msgs
        pnc_common
)

add_library(scenario_simulator_component SHARED
        scenario_simulator.cc
        sim_console.cc
        sim_virtual_scene.cc
        run_recorder.cc
        trigger_scene_engine.cc
        ../../safety_guardian/virtual_scene/virtual_scene_engine.cc
        ../../safety_guardian/virtual_scene/virtual_scene_motion.cc
        ../../safety_guardian/virtual_scene/virtual_scene_publish.cc
        server/http_server.cc
        world/lane_source.cc
        world/procedural_lane_source.cc
        world/osm_lane_source.cc
        ../common/hdmap_interface/hdmap_interface.cc
        ../common/tinyxml/tinyxml2.cpp
        world/ego_dynamics.cc
        world/agent.cc
        world/agent_manager.cc
        publisher/sim_publisher.cc
)

target_link_libraries(scenario_simulator_component
        ${Protobuf_LIBRARIES}
        glog::glog
        ${dependencies}
)

if(NOT module_version)
    set(module_version $ENV{MODULE_VERSION})
    if(NOT module_version)
        set(module_version "0.1.0")
    endif()
endif()
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${module_version})
set(MODULE_SOVERSION "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}")
set_target_properties(scenario_simulator_component PROPERTIES
    VERSION ${module_version}
    SOVERSION ${MODULE_SOVERSION}
)

install(TARGETS scenario_simulator_component
        DESTINATION
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib)

file(GLOB MODULE_FILES ${CMAKE_CURRENT_SOURCE_DIR}/module/*.module)
install(FILES ${MODULE_FILES} DESTINATION module/)

# 网页控制台静态资源
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/web/
        DESTINATION conf/pnc/simulator/web/)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/console/virtual_scene_library.pb.txt
        DESTINATION conf/pnc/simulator/)
add_executable(scene_case_setup EXCLUDE_FROM_ALL tools/case_setup.cc)
target_link_libraries(scene_case_setup ${Protobuf_LIBRARIES} pnc_common)

# 引擎级验证（无需 pavaro 运行时）：新旧引擎对拍 + 圆形触发器语义
add_executable(trigger_scene_engine_test EXCLUDE_FROM_ALL
        tools/trigger_scene_engine_test.cc
        trigger_scene_engine.cc
        ../../safety_guardian/virtual_scene/virtual_scene_engine.cc
        ../../safety_guardian/virtual_scene/virtual_scene_motion.cc
)
target_link_libraries(trigger_scene_engine_test
        ${Protobuf_LIBRARIES}
        glog::glog
        pnc_common
        common_msgs
        pthread
)
