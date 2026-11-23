# Control unit tests.
# Layout: support/ -> control_test_support (shared fixtures),
#         unit/<area>/*_test.cc -> control_<area>_test per area.
include(GoogleTest)

set(CONTROL_TEST_ROOT ${CMAKE_CURRENT_LIST_DIR})
set(PNC_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../..)

find_library(CONTROL_GTEST_LIB NAMES gtestd gtest
    PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib NO_DEFAULT_PATH)
find_library(CONTROL_GMOCK_LIB NAMES gmockd gmock
    PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib NO_DEFAULT_PATH)
find_library(CONTROL_GTEST_MAIN_LIB NAMES gtest_maind gtest_main
    PATHS $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/apollo/lib NO_DEFAULT_PATH)
if(NOT CONTROL_GTEST_LIB OR NOT CONTROL_GMOCK_LIB OR NOT CONTROL_GTEST_MAIN_LIB)
    message(FATAL_ERROR "control tests: gtest/gmock not found in thirdparty apollo/lib")
endif()

file(GLOB CONTROL_TEST_SUPPORT_SRCS CONFIGURE_DEPENDS
    ${CONTROL_TEST_ROOT}/support/*.cc)
add_library(control_test_support STATIC ${CONTROL_TEST_SUPPORT_SRCS})
target_include_directories(control_test_support PUBLIC
    ${CONTROL_TEST_ROOT}
    ${CMAKE_CURRENT_LIST_DIR}/..
    ${CMAKE_CURRENT_LIST_DIR}/../..)
target_compile_definitions(control_test_support PUBLIC
    CONTROL_TEST_CONFIG_DIR="${PNC_ROOT}/modules/configs"
    CONTROL_TEST_DATA_DIR="${PNC_ROOT}/modules/control/tasks")
target_link_libraries(control_test_support PUBLIC
    control_component
    ${CONTROL_GMOCK_LIB}
    ${CONTROL_GTEST_LIB}
    ${CONTROL_GTEST_MAIN_LIB}
    pthread)

add_custom_target(control_tests)

function(control_add_test_binary name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} control_test_support)
    gtest_discover_tests(${name}
        DISCOVERY_MODE PRE_TEST
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
        PROPERTIES LABELS "control;${name}" TIMEOUT 600)
    add_dependencies(control_tests ${name})
endfunction()

file(GLOB CONTROL_TEST_AREAS LIST_DIRECTORIES true
    CONFIGURE_DEPENDS ${CONTROL_TEST_ROOT}/unit/*)
foreach(area_dir ${CONTROL_TEST_AREAS})
    if(IS_DIRECTORY ${area_dir})
        get_filename_component(area ${area_dir} NAME)
        file(GLOB_RECURSE area_srcs CONFIGURE_DEPENDS
            ${area_dir}/*_test.cc)
        if(area_srcs)
            control_add_test_binary(control_${area}_test ${area_srcs})
        endif()
    endif()
endforeach()
