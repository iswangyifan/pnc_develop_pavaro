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
# Close-loop remapper is an x86 logsim host executable; aarch64 cross-link
# fails on FastDDS/ncurses symbols that .so targets can leave unresolved.
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
  add_subdirectory(virtual_scene_standalone)
  add_subdirectory(safety_guardian_close_loop)
else()
  message(STATUS
    "Skip safety_guardian_close_loop on ${CMAKE_SYSTEM_PROCESSOR}")
endif()
