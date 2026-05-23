# PNC sub-packages
# Note: Simulator is skipped on J6M platform (RViz not available on ARM)
set(PNC_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(PNC_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR})
set(GUARD_DIR $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/guard)
set(version_json ${CMAKE_CURRENT_SOURCE_DIR}/../version.json)
if(NOT DEFINED CMAKE_INTERFACE_CONFIG_DIR)
    set(CMAKE_INTERFACE_CONFIG_DIR ${CMAKE_CURRENT_LIST_DIR}/devops/src/build/platform/linux/cmake CACHE INTERNAL "cmake config dir")
endif()

include(${CMAKE_INTERFACE_CONFIG_DIR}/Config.cmake)
if ("$ENV{YOCTO_RUN_ENV}" STREQUAL "true")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC")
    execute_process(
        COMMAND  bash -c "jq .version ${version_json} | tr -d '\"\\n'"
        OUTPUT_VARIABLE module_version
    )
else ()
    get_module_version(${version_json} module_version)
endif ()
add_subdirectory(common)
add_subdirectory(control)
add_subdirectory(planning)
add_subdirectory(safety)
add_subdirectory(safety_monitor)
add_subdirectory(simulator)
