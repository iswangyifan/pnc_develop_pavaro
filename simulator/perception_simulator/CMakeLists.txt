cmake_minimum_required(VERSION 3.5)
project(perception_simulator)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(perception_simulator_node
               src/main.cpp
               src/object.cpp
               src/perception_node.cpp)

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})