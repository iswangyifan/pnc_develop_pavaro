cmake_minimum_required(VERSION 3.5)
project(perception_simulator)

find_package(ament_cmake_auto REQUIRED)
find_package(glog REQUIRED)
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

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../../)

include_directories(
    ${INCLUDE_DIRECTORIES}
    )

ament_auto_add_executable(perception_simulator_node
               src/main.cpp
               src/object.cpp
               src/perception_node.cpp)

target_link_libraries(perception_simulator_node
                      glog::glog)

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})