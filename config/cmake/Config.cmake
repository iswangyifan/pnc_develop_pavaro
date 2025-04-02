cmake_minimum_required(VERSION 3.8)

#arch_type
if ( "x${TARGET_ARCH_TYPE}" STREQUAL "x")
	set(TARGET_ARCH_TYPE arm)
	MESSAGE(STATUS "set TARGET_ARCH_TYPE to arm")
ENDIF ()
if (NOT ((${TARGET_ARCH_TYPE} STREQUAL "arm") OR (${TARGET_ARCH_TYPE} STREQUAL "x86")))
	MESSAGE(FATAL_ERROR "only support arm and x86 arch type!")
	return()
endif()	
#hardware platform wuren, sixi
if ( "x${HW_PLATFORM}" STREQUAL "x")
	MESSAGE(STATUS "HW_PLATFORM not set, default to wuren.")
	set(HW_PLATFORM "wuren" CACHE INTERNAL "hardware platform")
else ()
	set(HW_PLATFORM ${HW_PLATFORM} CACHE INTERNAL "hardware platform")
	MESSAGE(STATUS "HW_PLATFORM will be set to ${HW_PLATFORM}")
endif ()

#product feature
if ("x${PROJECT_FEATURE}" STREQUAL "x")
	set(PROJECT_FEATURE ${PROJECT_FEATURE} CACHE INTERNAL "product feature in wormhole, default is wm")
endif()

#set target
set(TARGET_PLATFORM linux-${TARGET_ARCH_TYPE})

#pavaro library
if (DEFINED LOCAL_THRLIB_DIR)
	set(LOCAL_THRLIB_DIR ${LOCAL_THRLIB_DIR} CACHE INTERNAL "local third lib")
else ()
	set(LOCAL_THRLIB_DIR ${TOP_LOCALIZATION_CMAKE_SOURCE_DIR}/thirdparty/linux-${TARGET_ARCH_TYPE} CACHE INTERNAL "local third lib")
endif ()

#configure the dependent libraries(boost, jpeg, protobuf,and so on), later you can configure this variable in env
if (DEFINED SYS_THRLIB_DIR)
	set(SYS_THRLIB_DIR  ${SYS_THRLIB_DIR} CACHE INTERNAL "third party dependent libraries, such as boost")
else ()
	set(SYS_THRLIB_DIR  /opt/pavaro/${HW_PLATFORM}/linux/linux-${TARGET_ARCH_TYPE}/thirdparty CACHE INTERNAL "third party dependent libraries, such as boost")
endif ()

if (BUILD_TEST)
	enable_testing()
endif ()

#cmake config
set(CMAKE_PNC_CONFIG_DIR ${TOP_PNC_CMAKE_SOURCE_DIR}/config/cmake CACHE INTERNAL "cmake file dir")

#include(${CMAKE_CONFIG_DIR}/general_function.cmake)

#set output
#set(TOP_BUILD_PATH ${TOP_CMAKE_BINARY_DIR} CACHE INTERNAL "the building path")
#set(TOP_BUILD_OUTPUT ${TOP_CMAKE_BINARY_DIR}/output CACHE INTERNAL "the output path")
#set(TOP_BUILD_OUTPUT_MODULES ${TOP_BUILD_OUTPUT}/linux-${TARGET_ARCH_TYPE} CACHE INTERNAL "install a module to this output path")
#set(TOP_BUILD_OUTPUT_MODULES_ANP ${TOP_BUILD_OUTPUT}/linux-${TARGET_ARCH_TYPE}/ANP CACHE INTERNAL "install anp to this output path")

