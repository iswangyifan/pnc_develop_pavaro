cmake_minimum_required(VERSION 3.5)
project(safety_guardian_close_loop_package)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../../cmake")
include(FindPavaroDeps)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)
find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../../
  ${ROS2_PROTO_MSG}
)

link_directories(
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/geometry_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/perception_nn_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/platoon_control_msgs
  ${ROS2_PROTO_MSG}/routing_msgs
  ${ROS2_PROTO_MSG}/safety_msgs
  ${ROS2_PROTO_MSG}/safety_guardian_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
)

add_library(safety_guardian_close_loop_component SHARED
  safety_guardian_close_loop_component.cc
  coordinate_normalizer_component.cc
)

add_executable(ebag_topic_remapper
  ebag_topic_remapper.cc
)

target_link_libraries(safety_guardian_close_loop_component
  glog::glog
  chassis_msgs
  control_msgs
  geometry_msgs
  localization_msgs
  perception_em_msgs
  perception_nn_msgs
  planning_msgs
  platoon_control_msgs
  routing_msgs
  safety_msgs
  safety_guardian_msgs
  common_msgs
  pnc_common
  pavaro_service
  ${PROTOBUF_LIBRARIES}
  ${APOLLO_CORE_LIBRARIES}
  ${APOLLO_MSG_LIBRARIES}
)

target_link_libraries(ebag_topic_remapper
  glog::glog
  pavaro_service
  ${APOLLO_CORE_LIBRARIES}
)

add_executable(hybrid_pnc_handoff_unit_test EXCLUDE_FROM_ALL
  tools/tests/hybrid_pnc_handoff_unit_test.cc
)
target_link_libraries(hybrid_pnc_handoff_unit_test
  planning_msgs control_msgs common_msgs ${PROTOBUF_LIBRARIES} pthread
)

add_executable(control_arbitration_unit_test EXCLUDE_FROM_ALL
  tools/tests/control_arbitration_unit_test.cc
)
target_link_libraries(control_arbitration_unit_test
  control_msgs common_msgs ${PROTOBUF_LIBRARIES}
)

add_executable(longitudinal_actuator_unit_test EXCLUDE_FROM_ALL
  tools/tests/longitudinal_actuator_unit_test.cc
)

install(TARGETS safety_guardian_close_loop_component DESTINATION lib/)
add_executable(switch_timing_unit_test EXCLUDE_FROM_ALL
  tools/tests/switch_timing_unit_test.cc
)
target_link_libraries(switch_timing_unit_test
  localization_msgs common_msgs ${PROTOBUF_LIBRARIES}
)
add_executable(coordinate_transform_unit_test EXCLUDE_FROM_ALL
  tools/tests/coordinate_transform_unit_test.cc
)
target_link_libraries(coordinate_transform_unit_test
  perception_em_msgs perception_nn_msgs common_msgs ${PROTOBUF_LIBRARIES}
)

install(TARGETS ebag_topic_remapper DESTINATION bin/)
install(FILES module/safety_guardian_close_loop.module DESTINATION module/)
