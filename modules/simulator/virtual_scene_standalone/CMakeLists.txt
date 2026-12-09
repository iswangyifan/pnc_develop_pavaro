cmake_minimum_required(VERSION 3.5)
project(virtual_scene_standalone_package)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../../cmake")
include(FindPavaroDeps)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)
find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 复用 Safety Guardian 的虚拟场景引擎/发布源（不搬移，SG 零改动）
set(SG_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../safety_guardian)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../../
  ${SG_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../../build-special/proto
  ${ROS2_PROTO_MSG}
)

link_directories(
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
)

add_library(virtual_scene_standalone_component SHARED
  virtual_scene_component.cc
  ${SG_DIR}/virtual_scene/virtual_scene_engine.cc
  ${SG_DIR}/virtual_scene/virtual_scene_motion.cc
  ${SG_DIR}/virtual_scene/virtual_scene_publish.cc
)

target_link_libraries(virtual_scene_standalone_component
  glog::glog
  chassis_msgs
  localization_msgs
  perception_em_msgs
  common_msgs
  pnc_common
  pavaro_service
  ${PROTOBUF_LIBRARIES}
  ${APOLLO_CORE_LIBRARIES}
  ${APOLLO_MSG_LIBRARIES}
)

install(TARGETS virtual_scene_standalone_component DESTINATION lib/)
install(FILES module/virtual_scene_standalone.module DESTINATION module/)
install(DIRECTORY conf/ DESTINATION conf/pnc/virtual_scene_standalone)
install(DIRECTORY dag/ DESTINATION dag)

# 引擎级验证（无需 pavaro 运行时）：加载库→Init→Tick→断言生成目标
add_executable(virtual_scene_engine_test EXCLUDE_FROM_ALL
  tools/virtual_scene_engine_test.cc
  ${SG_DIR}/virtual_scene/virtual_scene_engine.cc
  ${SG_DIR}/virtual_scene/virtual_scene_motion.cc
)
target_link_libraries(virtual_scene_engine_test
  glog::glog
  pnc_common
  common_msgs
  ${PROTOBUF_LIBRARIES}
  pthread
)
