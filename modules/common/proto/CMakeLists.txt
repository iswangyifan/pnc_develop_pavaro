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

# Protobuf config provided by parent (common/CMakeLists.txt) via Protobuf.cmake
# which sets PROTOBUF_PROTOC_EXECUTABLE and defines PROTOBUF_GENERATE_CPP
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

# Link protobuf runtime - use library name directly since Protobuf.cmake
target_link_libraries(pnc_proto PRIVATE protobuf)

if(NOT module_version)
    set(module_version $ENV{MODULE_VERSION})
    if(NOT module_version)
        set(module_version "0.1.0")
    endif()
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

