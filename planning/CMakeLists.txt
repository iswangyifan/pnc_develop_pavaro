cmake_minimum_required(VERSION 3.5)

project(planning_package)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 17)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
  add_compile_options(-std=c++14)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -g -pthread -std=c++14")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O0  -pthread -std=c++14")
#set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -DENABLE_DEBUG")
set(CMAKE_BUILD_TYPE "Release")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=uninitialized")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=conversion")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-variable")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-result") 
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=undefined -fno-sanitize-recover=all")
# set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=undefined")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-local-addr")

include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)
#include(${CMAKE_INTERFACE_CONFIG_DIR}/Protobuf.cmake)

#find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
#find_package(ament_cmake REQUIRED)
#find_package(ament_cmake_ros REQUIRED)
#find_package(rclcpp REQUIRED)
#find_package(std_msgs REQUIRED)
# find_package(absl REQUIRED)
find_package(Boost REQUIRED COMPONENTS
  system
  thread
  program_options)

# interface
#find_package(geometry_msgs REQUIRED)
#find_package(visualization_msgs REQUIRED)
#find_package(common_msgs REQUIRED)
#find_package(chart_msgs REQUIRED)
#find_package(chassis_msgs REQUIRED)
#find_package(control_msgs REQUIRED)
#find_package(localization_msgs REQUIRED)
#find_package(perception_em_msgs REQUIRED)
#find_package(platoon_control_msgs REQUIRED)
#find_package(planning_msgs REQUIRED)
#find_package(routing_msgs REQUIRED)
#find_package(logutility REQUIRED)
#find_package(tf2 REQUIRED)
#find_package(perception_nn_msgs REQUIRED)
#find_package(rclcpp_components REQUIRED)
#find_package(pnc_common_package REQUIRED)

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
unset(GIT_COMMIT_HASH CACHE)
unset(GIT_COMMIT_BRANCH CACHE)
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
set(GIT_COMMIT_HASH "${GIT_COMMIT_HASH}" CACHE STRING "Git commit hash" FORCE)
set(GIT_COMMIT_BRANCH "${GIT_COMMIT_BRANCH}" CACHE STRING "Git commit branch hash" FORCE)

add_definitions("-DVERSION=\"${PROJECT_NAME}.${GIT_COMMIT_BRANCH}.${GIT_COMMIT_HASH}\"")

# set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto)
# set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/lib)
# set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)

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
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.cc)

LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER PLANNING_FILES EXCLUDE REGEX ".+_benchmark[.]+cc") #remove *_benchmark.cc
LIST(FILTER PLANNING_FILES EXCLUDE REGEX "main[.]+cc") #remove *_test.cc

include_directories(${CMAKE_CURRENT_LIST_DIR})
include_directories(${Boost_INCLUDE_DIRS})
include_directories(
    ${ROS2_PROTO_MSG}
    ${TOP_PNC_CMAKE_SOURCE_DIR}
    ${TOP_PNC_CMAKE_SOURCE_DIR}/build-special/proto
)
# include_directories(${logutility_INCLUDE_DIRS})
#include_directories(${pnc_common_package_INCLUDE_DIRS})

# add_library(${PROJECT_NAME} SHARED
#             ${PLANNING_FILES})

link_directories(
  ${ROS2_PROTO_MSG}/map_package
  ${ROS2_PROTO_MSG}/canbus_sensor_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/perception_nn_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/geometry_msgs
  ${ROS2_PROTO_MSG}/visualization_msgs
  ${ROS2_PROTO_MSG}/chart_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/platoon_control_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/routing_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
  ${ALGORITHM_LIB}/pnc/common
)

set(dependencies
        geometry_msgs
        visualization_msgs
        common_msgs
        chart_msgs
        chassis_msgs
        control_msgs
        localization_msgs
        #tf2
        perception_em_msgs
        perception_nn_msgs
        platoon_control_msgs
        planning_msgs
        routing_msgs
        pnc_common
)
set(PROJECT_NAME_NODE planning_node)
#add_executable(${PROJECT_NAME_NODE} interface/ros/main.cc
#               ${PLANNING_FILES})

#target_link_libraries(${PROJECT_NAME_NODE} gflags
#                      Eigen3::Eigen
#                      ${Boost_LIBRARIES}
#                      osqp::osqp
#                      glog::glog
#                      ${Protobuf_LIBRARIES}
#                      hpipm
#                      blasfeo
#                      absl::strings
#                      ${logutility_LIBRARIES}
                #       ${pnc_common_package_LIBRARIES}
#                      )

#ament_target_dependencies(${PROJECT_NAME_NODE}
#        rclcpp
#        geometry_msgs
#        visualization_msgs
#        common_msgs
#        chart_msgs
#        chassis_msgs
#        control_msgs
#        localization_msgs
#        tf2
#        perception_em_msgs
#        perception_nn_msgs
#        platoon_control_msgs
#        planning_msgs
#        routing_msgs
#        pnc_common_package
#        rclcpp_components)

set(PROJECT_NAME_LIB planning_component)
add_library(${PROJECT_NAME_LIB} SHARED
        ${PLANNING_FILES})

target_link_libraries(${PROJECT_NAME_LIB} gflags
        Eigen3::Eigen
        ${Boost_LIBRARIES}
        osqp::osqp
        glog::glog
        ${Protobuf_LIBRARIES}
        hpipm
        blasfeo
        #absl::strings
        #${logutility_LIBRARIES}
        ${dependencies}
        # ${pnc_common_package_LIBRARIES}
)

# install to default directory using colcon
#install(TARGETS ${PROJECT_NAME_NODE}
#        DESTINATION
#        ARCHIVE DESTINATION lib/${PROJECT_NAME}
#        LIBRARY DESTINATION lib/${PROJECT_NAME}
#        RUNTIME DESTINATION lib/${PROJECT_NAME})
        
install(TARGETS ${PROJECT_NAME_LIB}
        DESTINATION lib/ )
file(GLOB MODULE_FILES
        ${CMAKE_CURRENT_SOURCE_DIR}/module/*.module
    )
install(FILES ${MODULE_FILES} DESTINATION module/)