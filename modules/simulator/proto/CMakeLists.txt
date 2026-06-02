# Minimal CMakeLists.txt for guard_interfaces
cmake_minimum_required(VERSION 3.5)
project(rviz_2d_overlay)

#find_package(std_msgs REQUIRED)
#find_package(common_msgs REQUIRED)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Protobuf.cmake)

#file(GLOB PROTO_FILES ${CMAKE_CURRENT_SOURCE_DIR}/*.proto)
#PROTOBUF_GENERATE_CPP(${CMAKE_CURRENT_BINARY_DIR} proto_srcs proto_hdrs "${PROTO_FILES}")

if(NOT DEFINED ALGORITHM)
    # Standalone build - use downloaded dependencies
    set(ABS_THRLIB_DIR "$ENV{PROJECT_LOCAL_THRLIB}")
    set(ABS_DEST_DIR "$ENV{TARGET_DESTDIR}")
    set(PROTOBUF_IMPORT_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}/
        ${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/interface/common_msgs/proto
        ${ABS_THRLIB_DIR}/${ABS_DEST_DIR}/apollo/proto
    )
else()
    # Workspace build - use workspace paths
    set(PROTOBUF_IMPORT_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}/
        ${ALGORITHM}/interface/modules/interface_msgs
        ${PAVARO_BASE_PROTO}
    )
endif()
FILE(GLOB proto_files "${CMAKE_CURRENT_SOURCE_DIR}/*.proto")
message(STATUS "proto_files in ${proto_files}")
set(relative_path "")
PROTOBUF_GENERATE_CPP_ROS("${CMAKE_CURRENT_BINARY_DIR}" "${relative_path}" proto_srcs proto_hdrs "${proto_files}")

#FILE(GLOB proto_files "${CMAKE_CURRENT_SOURCE_DIR}/*.proto")
#message(STATUS "proto_files in ${proto_files}")
#set(relative_path "")
#PROTOBUF_GENERATE_CPP_ROS("${CMAKE_CURRENT_BINARY_DIR}" "${relative_path}" proto_srcs proto_hdrs "${proto_files}")

include_directories(
  ${ROS2_PROTO_MSG}
)

link_directories(
    ${ROS2_PROTO_MSG}/common_msgs
)
add_library(${PROJECT_NAME} SHARED ${proto_srcs} ${proto_hdrs})

if(NOT module_version)
    set(module_version $ENV{MODULE_VERSION})
    if(NOT module_version)
        set(module_version "0.1.0")
    endif()
endif()
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${module_version})
set(MODULE_SOVERSION "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}")
set_target_properties(${PROJECT_NAME} PROPERTIES
    VERSION ${module_version}
    SOVERSION ${MODULE_SOVERSION}
)

target_link_libraries(
  ${PROJECT_NAME}
  std_msgs
  common_msgs
  geometry_msgs
  ${PROTOBUF_LIBRARIES}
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