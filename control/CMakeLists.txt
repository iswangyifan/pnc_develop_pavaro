cmake_minimum_required(VERSION 3.5)

project(control_package)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 14)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
  add_compile_options(-std=c++14)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -pthread -std=c++14")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -g -pthread -std=c++14")
set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_BUILD_TYPE "Debug")
# set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -DENABLE_DEBUG")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=uninitialized")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=conversion")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-variable")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-result") 
# # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=undefined -fno-sanitize-recover=all")
# # set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=undefined")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-local-addr")

find_package(Protobuf REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS
  system
  thread
  program_options)
find_package(osqp REQUIRED)
#find_package(ament_cmake REQUIRED)
#find_package(rclcpp REQUIRED)
#find_package(ament_cmake_ros REQUIRED)
#find_package(std_msgs REQUIRED)
#find_package(control_msgs REQUIRED)
#find_package(planning_msgs REQUIRED)
#find_package(routing_msgs REQUIRED)
#find_package(chassis_msgs REQUIRED)
#find_package(localization_msgs REQUIRED)
#find_package(visualization_msgs REQUIRED)
#find_package(tf2 REQUIRED)
#find_package(tf2_ros REQUIRED)
#find_package(perception_em_msgs REQUIRED)
#find_package(rosbag2_cpp REQUIRED)
#find_package(logutility REQUIRED)
#find_package(perception_nn_msgs REQUIRED)
#find_package(platoon_control_msgs REQUIRED)
#find_package(rclcpp_components REQUIRED)
#find_package(pnc_common_package REQUIRED) 
find_package(absl REQUIRED)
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
include(${CMAKE_PNC_CONFIG_DIR}/Pavaro.cmake)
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

# set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto)
# set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/lib)
# set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)

# message(STATUS "====================================")
# message(STATRS ${CMAKE_CURRENT_LIST_DIR})
# message(STATRS ${pnc_common_folder})
# message(STATRS ${pnc_map_folder})

file(GLOB CONTROL_FILES
     ${CMAKE_CURRENT_LIST_DIR}/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*.cc
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*/*/*/*/*.cc  )
 
# message("${CONTROL_FILES}")

LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER CONTROL_FILES EXCLUDE REGEX ".+main[.]+cc") #remove *_test.cc

include_directories(${CMAKE_CURRENT_LIST_DIR})
include_directories(
    ${ROS2_PROTO_MSG}
    ${TOP_PNC_CMAKE_SOURCE_DIR}
    ${TOP_PNC_CMAKE_SOURCE_DIR}/build-special/proto
)

# message("${CMAKE_CURRENT_LIST_DIR} ${proto_gen_folder} ${pnc_common_folder} ${pnc_map_folder}")

# message(STATUS "====================================")
# message(STATUS ${CMAKE_CURRENT_LIST_DIR})
include_directories(${Boost_INCLUDE_DIRS})
# include_directories(${logutility_INCLUDE_DIRS})

# add_library(${PROJECT_NAME} SHARED
#             ${CONTROL_FILES})
set(dependences 
        std_msgs 
        control_msgs
        planning_msgs
        chassis_msgs
        localization_msgs
        visualization_msgs
        #tf2
        #tf2_ros
        perception_em_msgs
        perception_nn_msgs
        platoon_control_msgs
        #rclcpp_components
        pnc_common
        routing_msgs
        #rosbag2_cpp
)
link_directories(
  ${ROS2_PROTO_MSG}/map_package
  ${ROS2_PROTO_MSG}/canbus_sensor_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/perception_nn_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/visualization_msgs
  ${ROS2_PROTO_MSG}/platoon_control_msgs
  ${ROS2_PROTO_MSG}/routing_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
  ${ALGORITHM_LIB}/pnc/common
)
#set(PROJECT_NAME_NODE control_node)
#add_executable(${PROJECT_NAME_NODE} interface/ros/main.cc
#               ${CONTROL_FILES})

#target_link_libraries(${PROJECT_NAME_NODE} gflags
#                      Eigen3::Eigen
#                      ${Boost_LIBRARIES}
#                      osqp::osqp
#                      glog::glog
#                      absl::strings
#                      ${Protobuf_LIBRARIES}
#                      #${logutility_LIBRARIES}
#                      ${dependences}
#                      )


set(PROJECT_NAME_LIB control_component)
add_library(${PROJECT_NAME_LIB} SHARED  
               ${CONTROL_FILES})

target_link_libraries(${PROJECT_NAME_LIB} gflags
                      Eigen3::Eigen
                      ${Boost_LIBRARIES}
                      osqp::osqp
                      glog::glog
                #       absl::strings
                      ${Protobuf_LIBRARIES}
                      ${logutility_LIBRARIES}
                      ${dependences}
                      )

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