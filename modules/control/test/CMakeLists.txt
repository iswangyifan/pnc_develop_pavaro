# Control unit tests.
# Layout: support/ -> control_test_support (shared fixtures),
#         unit/<area>/*_test.cc -> control_<area>_test per area.
include(GoogleTest)

set(CONTROL_TEST_ROOT ${CMAKE_CURRENT_LIST_DIR})
set(PNC_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../..)

# Pavaro 提供的 GoogleTest（CI 单测集成说明 步骤 3）：
# configure_gtest_libraries 按构建类型在 thirdparty gtest/lib 与 apollo/lib
# 中选择库文件，避免链接器选中镜像里的系统 gtest。control 的 main 由
# support/test_main.cc 提供，不链接 gtest_main。
configure_gtest_libraries(CONTROL_GTEST_LIB CONTROL_GTEST_MAIN_LIB)
if(NOT CONTROL_GTEST_LIB)
    message(FATAL_ERROR
        "control tests: configure_gtest_libraries returned no gtest (ENABLE_GTEST off?)")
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
    CONTROL_TEST_DATA_DIR="${CONTROL_TEST_ROOT}/data")
target_link_libraries(control_test_support PUBLIC
    control_component
    ${CONTROL_GTEST_LIB}
    z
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

file(GLOB_RECURSE CONTROL_REPLAY_SRCS CONFIGURE_DEPENDS
    ${CONTROL_TEST_ROOT}/replay/*_test.cc)
if(CONTROL_REPLAY_SRCS)
    control_add_test_binary(control_replay_test ${CONTROL_REPLAY_SRCS})
endif()
