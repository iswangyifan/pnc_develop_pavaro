cmake_minimum_required(VERSION 3.5)

project(pnc_common_package)
# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 14)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  # add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
  add_compile_options(-std=c++14)
endif()
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -g -pthread -std=c++14")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2  -pthread -std=c++14")
#set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -DENABLE_DEBUG")
set(CMAKE_BUILD_TYPE "Relese")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-type")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=uninitialized")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=conversion")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-variable")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-result")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=undefined -fno-sanitize-recover=all")
# set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=undefined")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Werror=return-local-addr")

add_subdirectory(proto) 

#include(${CMAKE_PNC_CONFIG_DIR}/Pavaro.cmake)
#include(${CMAKE_LOCALIZATION_CONFIG_DIR}/Protobuf.cmake)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Pavaro.cmake)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Protobuf.cmake)

#find_package(ament_cmake REQUIRED) 
#find_package(rclcpp REQUIRED)
#find_package(Protobuf REQUIRED) 
find_package(gflags REQUIRED)
find_package(glog REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(osqp REQUIRED)
find_package(absl REQUIRED)
#find_package(logutility REQUIRED) 
#find_package(geometry_msgs REQUIRED)
#find_package(visualization_msgs REQUIRED)
#find_package(common_msgs REQUIRED)
#find_package(chart_msgs REQUIRED)
#find_package(chassis_msgs REQUIRED)
#find_package(control_msgs REQUIRED)
#find_package(localization_msgs REQUIRED)
#find_package(perception_em_msgs REQUIRED)
#find_package(planning_msgs REQUIRED)
#find_package(routing_msgs REQUIRED)  
#find_package(tf2 REQUIRED)
#find_package(perception_nn_msgs REQUIRED) 
#find_package(platoon_control_msgs REQUIRED)

set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto)

file(GLOB PNC_COMMON_FILES
     */*.c
     */*.cc
     */*/*.c
     */*/*.cc
     */*/*/*.c
     */*/*/*.cc
     */*/*/*/*.c
     */*/*/*/*.cc 
     #${proto_gen_folder}/*.pb.cc
)

LIST(FILTER PNC_COMMON_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER PNC_COMMON_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc

include_directories(
    ${CMAKE_CURRENT_LIST_DIR}/../
    ${proto_gen_folder}
    ${ROS2_PROTO_MSG}
)


include_directories(${Boost_INCLUDE_DIRS})

link_directories(
  ${ROS2_PROTO_MSG}/map_package
  ${ROS2_PROTO_MSG}/canbus_sensor_msgs
  ${ROS2_PROTO_MSG}/localization_msgs
  ${ROS2_PROTO_MSG}/chassis_msgs
  ${ROS2_PROTO_MSG}/perception_nn_msgs
  ${ROS2_PROTO_MSG}/common_msgs
  ${ROS2_PROTO_MSG}/geometry_msgs
  ${ROS2_PROTO_MSG}/visualization_msgs
  ${ROS2_PROTO_MSG}/chart_msgs
  ${ROS2_PROTO_MSG}/control_msgs
  ${ROS2_PROTO_MSG}/perception_em_msgs
  ${ROS2_PROTO_MSG}/platoon_control_msgs
  ${ROS2_PROTO_MSG}/planning_msgs
  ${ROS2_PROTO_MSG}/routing_msgs
  ${CURRENT_ROOT_INSTALL_DIR}/lib
)

add_library(pnc_common SHARED
            ${PNC_COMMON_FILES})
 
set(dedependent 
  geometry_msgs
  visualization_msgs
  common_msgs
  chart_msgs
  chassis_msgs
  control_msgs
  localization_msgs
  perception_em_msgs
  perception_nn_msgs
  platoon_control_msgs
  planning_msgs
  routing_msgs
)

target_link_libraries(pnc_common
  gflags
  glog::glog
  Eigen3::Eigen
  ${Boost_LIBRARIES}
  osqp::osqp
  ${PROTOBUF_LIBRARIES}
  hpipm
  blasfeo 
  pnc_proto
  #absl::strings
  ${dedependent}
  ${APOLLO_CORE_LIBRARIES}
  ${APOLLO_MSG_LIBRARIES}
)

# set(lib_file ${CMAKE_CURRENT_LIST_DIR}/../build-special/lib)
# install(TARGETS ${PROJECT_NAME} DESTINATION ${lib_file})

# # install configs
# set(PNC_COMMON_CONFIGS_SAVED_FOLDER ${CMAKE_CURRENT_LIST_DIR}/../output)
# install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../configs/common DESTINATION ${PNC_COMMON_CONFIGS_SAVED_FOLDER}/configs)


# install to default directory using colcon
install(TARGETS pnc_common
      DESTINATION lib/ )

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/ 
        DESTINATION include/common/
        FILES_MATCHING PATTERN "*.h"
        PATTERN "proto" EXCLUDE)