cmake_minimum_required(VERSION 3.5)

project(demo_test)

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
find_package(osqp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(GTest REQUIRED)
find_package(Boost REQUIRED COMPONENTS
  system
  thread
  program_options)

set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/proto)
set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../build-special/lib)
set(pnc_common_folder ${CMAKE_CURRENT_LIST_DIR}/../common)
set(pnc_map_folder ${CMAKE_CURRENT_LIST_DIR}/../pnc_map)
set(planning_folder ${CMAKE_CURRENT_LIST_DIR}/../planning)

file(GLOB TEST_FILES
     ${CMAKE_CURRENT_LIST_DIR}/*.c
     ${CMAKE_CURRENT_LIST_DIR}/*.cc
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
     ${pnc_map_folder}/*/*.cc
     ${planning_folder}/*.c
     ${planning_folder}/*.cc
     ${planning_folder}/*/*.c
     ${planning_folder}/*/*.cc
     ${planning_folder}/*/*/*.c
     ${planning_folder}/*/*/*.cc
     ${planning_folder}/*/*/*/*.c
     ${planning_folder}/*/*/*/*.cc)

LIST(FILTER TEST_FILES EXCLUDE REGEX ".+_test[.]+h")  #remove *_test.h
LIST(FILTER TEST_FILES EXCLUDE REGEX ".+_test[.]+cc") #remove *_test.cc
LIST(FILTER TEST_FILES EXCLUDE REGEX "main[.]+cc") #remove *_test.cc

set(INCLUDE_DIRECTORIES ${CMAKE_CURRENT_LIST_DIR}/../)

include_directories(
    ${INCLUDE_DIRECTORIES}
    ${proto_gen_folder})

include_directories(${Boost_INCLUDE_DIRS})


add_executable(${PROJECT_NAME} demo_test.cc
               ${TEST_FILES})

target_link_libraries(${PROJECT_NAME} gflags
                      Eigen3::Eigen
                      ${Boost_LIBRARIES}
                      osqp::osqp
                      glog::glog
                      ${PROTOBUF_LIBRARIES}
                      /usr/lib/x86_64-linux-gnu/libtinyxml.so
                      GTest::GTest
                      GTest::Main
                      ${GTEST_MAIN_LIBRARIES})

# install to default directory using colcon
install(TARGETS ${PROJECT_NAME}
        DESTINATION
        ARCHIVE DESTINATION lib/${PROJECT_NAME}
        LIBRARY DESTINATION lib/${PROJECT_NAME}
        RUNTIME DESTINATION lib/${PROJECT_NAME})
        
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs)
