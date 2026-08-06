#cmake_minimum_required(VERSION 3.5)

#project(simulator_package)

# For sub-packages in modules/<module>/modules/<sub-package>/, path must be ../../cmake
#list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
#include(FindPavaroDeps)

#set(PNC_SIMULATOR_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
#set(PNC_SIMULATOR_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR})

add_subdirectory(proto)
add_subdirectory(debug_tool)
add_subdirectory(scenario_simulator)
