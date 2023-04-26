cmake_minimum_required(VERSION 3.5)
project(dynamic_model_simulator)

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

set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/proto)
set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/lib)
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

# include_directories(${Boost_INCLUDE_DIRS})

ament_auto_add_executable(dynamic_model_simulator_node
                          src/main.cpp
                          src/dynamic_model.cpp
                          ${PLANNING_FILES}
                          )

target_link_libraries(dynamic_model_simulator_node
                      ${PROTOBUF_LIBRARIES}
                      glog::glog)

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../configs/simulator
        DESTINATION share/${PROJECT_NAME}/configs/)