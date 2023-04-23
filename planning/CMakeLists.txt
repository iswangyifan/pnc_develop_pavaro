cmake_minimum_required(VERSION 3.5)

project(planning)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 14)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
  add_compile_options(-std=c++14 -g)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O0 -g -pthread -std=c++11")
#set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -DENABLE_DEBUG")
set(CMAKE_BUILD_TYPE "Relese")

find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(osqp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   # the following line skips the linter which checks for copyrights
#   # uncomment the line when a copyright and license is not present in all source files
#   #set(ament_cmake_copyright_FOUND TRUE)
#   # the following line skips cpplint (only works in a git repo)
#   # uncomment the line when this package is not in a git repo
#   #set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()

# ament_package()

# 定义GCC 参数VERSION=${PROJECT_VERSION}.${GIT_COMMIT_HASH}
# 其中PROJECT_NAME, ${PROJECT_NAME}_VERSION两个参数在执行完catkin_package之后会被自动赋值，值为package.xml中的name和version字段。
# 例如，假设commit hash = 93b4a56,
# catkin_package command执行完之后，PROJECT_NAME=example, example_VERSION=1.0.0，
# 那么VERSION=1.0.0.93b4a56
add_definitions("-DVERSION=\"${${PROJECT_NAME}_VERSION}.${GIT_COMMIT_HASH}\"")

set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto)
set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/lib)
set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)
set(pnc_map_folder ${CMAKE_CURRENT_LIST_DIR}/../pnc_map)

# message(STATUS "====================================")
# message(STATRS ${CMAKE_CURRENT_LIST_DIR})
# message(STATRS ${pnc_common_folder})
# message(STATRS ${pnc_map_folder})

file(GLOB PLANNING_FILES
     ${CMAKE_CURRENT_LIST_DIR}/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.cc
     ${proto_gen_folder}/*.pb.cc
     ${pnc_common_folder}/*.c
     ${pnc_common_folder}/*.cc
     ${pnc_common_folder}/*/*.c
     ${pnc_common_folder}/*/*.cc
     ${pnc_common_folder}/*/*/*.c
     ${pnc_common_folder}/*/*/*.cc
     ${pnc_map_folder}/*.c
     ${pnc_map_folder}/*.cc
     ${pnc_map_folder}/*/*.c
     ${pnc_map_folder}/*/*.cc)

# message("${PLANNING_FILES}")

LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_main[.]+cc") #remove *_test.cc

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../)

include_directories(
    ${INCLUDE_DIRECTORIES}
    ${proto_gen_folder})

# message("${CMAKE_CURRENT_LIST_DIR} ${proto_gen_folder} ${pnc_common_folder} ${pnc_map_folder}")

# message(STATUS "====================================")
# message(STATUS ${CMAKE_CURRENT_LIST_DIR})
include_directories(${Boost_INCLUDE_DIRS})

# add_library(${PROJECT_NAME} SHARED
#             ${PLANNING_FILES})

add_executable(${PROJECT_NAME} interface/ros/main.cc
               ${PLANNING_FILES})

target_link_libraries(${PROJECT_NAME} gflags
                      Eigen3::Eigen
                      ${Boost_LIBRARIES}
                      osqp::osqp
                      glog::glog
                      ${PROTOBUF_LIBRARIES})

# install configs
set(PLANNIG_PACKAGE_SAVED_FOLDER ${CMAKE_CURRENT_LIST_DIR}/../output)
install(TARGETS ${PROJECT_NAME} DESTINATION ${PLANNIG_PACKAGE_SAVED_FOLDER}/node/)
install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../configs/planning DESTINATION ${PLANNIG_PACKAGE_SAVED_FOLDER}/configs)

ament_target_dependencies(${PROJECT_NAME} rclcpp)