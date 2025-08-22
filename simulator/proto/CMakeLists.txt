# Minimal CMakeLists.txt for guard_interfaces
cmake_minimum_required(VERSION 3.5)
project(rviz_2d_overlay)

#find_package(std_msgs REQUIRED)
#find_package(common_msgs REQUIRED)

include(${TOP_PNC_CMAKE_SOURCE_DIR}/config/cmake/Pavaro.cmake)
include(${TOP_PNC_CMAKE_SOURCE_DIR}/config/cmake/Protobuf.cmake)

#file(GLOB PROTO_FILES ${CMAKE_CURRENT_SOURCE_DIR}/*.proto)
#PROTOBUF_GENERATE_CPP(${CMAKE_CURRENT_BINARY_DIR} proto_srcs proto_hdrs "${PROTO_FILES}")

set(PROTOBUF_IMPORT_DIRS 
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PAVARO_BASE_PROTO}
)
FILE(GLOB proto_files "${CMAKE_CURRENT_SOURCE_DIR}/*.proto")
message(STATUS "proto_files in ${proto_files}")
set(relative_path "")
PROTOBUF_GENERATE_CPP_ROS("${CMAKE_CURRENT_BINARY_DIR}" "${relative_path}" proto_srcs proto_hdrs "${proto_files}")

include_directories(
  ${ROS2_PROTO_MSG}
)

link_directories(
    ${ROS2_PROTO_MSG}/common_msgs
)
add_library(${PROJECT_NAME} SHARED ${proto_srcs} ${proto_hdrs})

target_link_libraries(
  ${PROJECT_NAME}
  std_msgs
  common_msgs
)
install(
  FILES ${proto_hdrs}
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)