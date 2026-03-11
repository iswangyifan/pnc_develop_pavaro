cmake_minimum_required(VERSION 3.5)

# set the project name 
project(pnc_proto)
set(CMAKE_CXX_STANDARD 11)

if (CMAKE_COMPILER_IS_GNUCXX OR MAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-std=c++11 -g -Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2  -pthread -std=c++11")
#set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -DENABLE_DEBUG")
set(CMAKE_BUILD_TYPE "Relese")

# find dependencies
#find_package(Protobuf REQUIRED)
#include(${CMAKE_LOCALIZATION_CONFIG_DIR}/Protobuf.cmake)
include(${CMAKE_INTERFACE_CONFIG_DIR}/Protobuf.cmake)
# find_package(ament_cmake REQUIRED)
# copy from FindProtobuf.cmake
#[[
function(PNC_PROTOBUF_GENERATE_CPP OUTPUT_DIR SRCS HDRS)
    if(NOT ARGN)
        message(FATAL_ERROR "Error: no proto files")
    endif()

    # Proto 根目录
    set(PROTO_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

    # 通用 include path
    set(_protobuf_include_path
        -I ${PROTO_ROOT}
        -I ${PROTO_ROOT}/common
        -I ${PROTO_ROOT}/control
        -I ${PROTO_ROOT}/interface
        -I ${PROTO_ROOT}/planning
        -I ${PROTO_ROOT}/simulator
    )

    foreach(FIL ${ARGN})
        get_filename_component(ABS_FIL ${FIL} ABSOLUTE)
        get_filename_component(FIL_WE ${FIL} NAME_WE)

        list(APPEND ${SRCS} "${OUTPUT_DIR}/${FIL_WE}.pb.cc")
        list(APPEND ${HDRS} "${OUTPUT_DIR}/${FIL_WE}.pb.h")

        add_custom_command(
            OUTPUT "${OUTPUT_DIR}/${FIL_WE}.pb.cc"
                   "${OUTPUT_DIR}/${FIL_WE}.pb.h"
            COMMAND ${CMAKE_COMMAND} -E make_directory "${OUTPUT_DIR}"
            COMMAND ${PROTOBUF_PROTOC_EXECUTABLE}
            ARGS
                ${_protobuf_include_path}
                --cpp_out=${OUTPUT_DIR}
                ${ABS_FIL}
            DEPENDS ${ABS_FIL}
            COMMENT "Running protoc on ${FIL}"
        )
    endforeach()

    set(${SRCS} ${${SRCS}} PARENT_SCOPE)
    set(${HDRS} ${${HDRS}} PARENT_SCOPE)
endfunction()
]]

function(PNC_PROTOBUF_GENERATE_CPP OUTPUT_DIR SRCS HDRS)
    if(NOT ARGN)
        message(SEND_ERROR "Error: PROTOBUF_GENERATE_CPP() called without any proto files")
        return()
    endif()
    #list(APPEND _protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR}/common)
    #list(APPEND _protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR}/control)
    #list(APPEND _protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR}/interface)
    #list(APPEND _protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR}/planning)
    #list(APPEND _protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR}/simulator)

    if(PROTOBUF_GENERATE_CPP_APPEND_PATH)
        # Create an include path for each file specified
        foreach(FIL ${ARGN})
            get_filename_component(ABS_FIL ${FIL} ABSOLUTE)
            get_filename_component(ABS_PATH ${ABS_FIL} PATH)
            list(FIND _protobuf_include_path ${ABS_PATH} _contains_already)
            if(${_contains_already} EQUAL -1)
                list(APPEND _protobuf_include_path -I ${ABS_PATH})
            endif()
        endforeach()
    else()
        set(_protobuf_include_path -I ${CMAKE_CURRENT_SOURCE_DIR})
    endif()
    if(DEFINED PROTOBUF_IMPORT_DIRS)
        foreach(DIR ${PROTOBUF_IMPORT_DIRS})
            get_filename_component(ABS_PATH ${DIR} ABSOLUTE)
            list(FIND _protobuf_include_path ${ABS_PATH} _contains_already)
            if(${_contains_already} EQUAL -1)
                list(APPEND _protobuf_include_path -I ${ABS_PATH})
            endif()
        endforeach()
    endif()
    set(${SRCS})
    set(${HDRS})
    foreach(FIL ${ARGN})
        get_filename_component(ABS_FIL ${FIL} ABSOLUTE)
        get_filename_component(FIL_WE ${FIL} NAME_WE)
        list(APPEND ${SRCS} "${OUTPUT_DIR}/${FIL_WE}.pb.cc")
        list(APPEND ${HDRS} "${OUTPUT_DIR}/${FIL_WE}.pb.h")
        add_custom_command(
                OUTPUT "${OUTPUT_DIR}/${FIL_WE}.pb.cc"
                "${OUTPUT_DIR}/${FIL_WE}.pb.h"
                COMMAND ${CMAKE_COMMAND} -E make_directory "${OUTPUT_DIR}"
                COMMAND  ${PROTOBUF_PROTOC_EXECUTABLE}
                ARGS --cpp_out  ${OUTPUT_DIR} ${_protobuf_include_path} ${ABS_FIL}
                DEPENDS ${ABS_FIL} ${PROTOBUF_PROTOC_EXECUTABLE}
                COMMENT "Running C++ protocol buffer compiler on ${FIL}"
                VERBATIM )
    endforeach()
    set_source_files_properties(${${SRCS}} ${${HDRS}} PROPERTIES GENERATED TRUE)
    set(${SRCS} ${${SRCS}} PARENT_SCOPE)
    set(${HDRS} ${${HDRS}} PARENT_SCOPE)
endfunction()
# By default have PROTOBUF_GENERATE_CPP macro pass -I to protoc
# for each directory where a proto file is referenced.
if(NOT DEFINED PROTOBUF_GENERATE_CPP_APPEND_PATH)
    set(PROTOBUF_GENERATE_CPP_APPEND_PATH TRUE)
endif() 
# place where to generate protobuf sources
set(proto_gen_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/proto)
set(proto_lib_folder ${CMAKE_CURRENT_LIST_DIR}/../../build-special/lib)

file(GLOB PNC_PROTO_FILES
     */*.proto
)

# check proto name repeated
set(PROTO_CHECK_FIRST_LIST ${PNC_PROTO_FILES})
set(PROTO_CHECK_SECOND_LIST "")
foreach (proto_check_file1 ${PROTO_CHECK_FIRST_LIST})
    get_filename_component(proto_check_basename1 ${proto_check_file1} NAME)
    foreach (proto_check_file2 ${PROTO_CHECK_SECOND_LIST})
        get_filename_component(proto_check_basename2 ${proto_check_file2} NAME)
        if (${proto_check_basename1} STREQUAL ${proto_check_basename2})
            message(FATAL_ERROR "proto files with the same basename: ${proto_check_file1}, ${proto_check_file2}")
        endif ()
    endforeach()
    list(APPEND PROTO_CHECK_SECOND_LIST ${proto_check_file1})
endforeach()
# check proto name repeated

PROTOBUF_GENERATE_CPP(${proto_gen_folder} PROTO_SRCS PROTO_HDRS "${PNC_PROTO_FILES}")
 
add_library(pnc_proto SHARED
            ${PROTO_SRCS})

target_link_libraries(
    pnc_proto
    ${PROTOBUF_LIBRARIES}
)

set(module_version $ENV{MODULE_VERSION})
if(NOT module_version)
    set(module_version "0.1.0")
endif()
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" _ ${module_version})
set(MODULE_SOVERSION "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}")
set_target_properties(pnc_proto PROPERTIES
    VERSION ${module_version}
    SOVERSION ${MODULE_SOVERSION}
)

install(TARGETS pnc_proto EXPORT MyProjectTargets
        DESTINATION
        ARCHIVE DESTINATION lib 
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib)

install(FILES ${PROTO_HDRS}
        DESTINATION include/)
 
# ament_export_targets(pnc_proto)

 
 