cmake_minimum_required(VERSION 3.5)
project(dynamic_model_simulator)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(dynamic_model_simulator_node
               src/main.cpp
               src/dynamic_model.cpp)

ament_auto_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})