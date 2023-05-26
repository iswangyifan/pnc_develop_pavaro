cmake_minimum_required(VERSION 3.5)
project(debug_tool)

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
find_package(osqp REQUIRED)
find_package(Protobuf REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development)
include_directories(${Python3_INCLUDE_DIRS})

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
     ${pnc_common_folder}/*.c
     ${pnc_common_folder}/*.cc
     ${pnc_common_folder}/*/*.c
     ${pnc_common_folder}/*/*.cc
     ${pnc_common_folder}/*/*/*.c
     ${pnc_common_folder}/*/*/*.cc
    )
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_main[.]+cc") #remove *_test.cc

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)

include_directories(
    ${INCLUDE_DIRECTORIES}
    ${proto_gen_folder})

ament_auto_add_executable(debug_tool_node
                          src/main.cpp
                          src/debug_tool.cpp
                          src/realtime_plot.cpp
                          ${PLANNING_FILES}
                          )

target_link_libraries(debug_tool_node
                      ${PROTOBUF_LIBRARIES}
                      glog::glog
                      python3.8
                      osqp::osqp)

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
