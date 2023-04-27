cmake_minimum_required(VERSION 3.5)
project(perception_simulator)

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(Protobuf REQUIRED)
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

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)
include_directories(
    ${INCLUDE_DIRECTORIES}
    )

ament_auto_add_executable(perception_simulator_node
               src/main.cpp
               src/object.cpp
               src/perception_node.cpp
               ${pnc_map_folder}/hdmap_server/hdmap_server.cc
               ${pnc_common_folder}/math/vec2d.cc
               ${pnc_common_folder}/file/file.cc
               ${pnc_common_folder}/gflags/global_gflags.cc
               )

target_link_libraries(perception_simulator_node
                      glog::glog
                      ${PROTOBUF_LIBRARIES}
                      /usr/lib/x86_64-linux-gnu/libtinyxml.so
                      )

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/simulator
        DESTINATION share/${PROJECT_NAME}/configs/)
install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/pnc_map
        DESTINATION share/${PROJECT_NAME}/configs/)