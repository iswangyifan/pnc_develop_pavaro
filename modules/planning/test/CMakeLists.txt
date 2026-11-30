# Planning unit tests.
# Layout: support/ -> planning_test_support (shared fixtures),
#         unit/<area>/*_test.cc -> one executable planning_<area>_test per area,
#         replay/*_test.cc -> planning_replay_test (bag frame replay).
include(GoogleTest)

set(PLANNING_TEST_ROOT ${CMAKE_CURRENT_LIST_DIR})
set(PNC_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../..)

# Pavaro 提供的 GoogleTest（CI 单测集成说明 步骤 3）：
# configure_gtest_libraries 按构建类型在 thirdparty gtest/lib 与 apollo/lib
# 中选择库文件，避免链接器选中镜像里的系统 gtest。planning 的 main 由
# support/test_main.cc 提供，不链接 gtest_main。
configure_gtest_libraries(PLANNING_GTEST_LIB PLANNING_GTEST_MAIN_LIB)
if(NOT PLANNING_GTEST_LIB)
    message(FATAL_ERROR
        "planning tests: configure_gtest_libraries returned no gtest (ENABLE_GTEST off?)")
endif()

file(GLOB PLANNING_TEST_SUPPORT_SRCS CONFIGURE_DEPENDS ${PLANNING_TEST_ROOT}/support/*.cc)
add_library(planning_test_support STATIC ${PLANNING_TEST_SUPPORT_SRCS})
target_include_directories(planning_test_support PUBLIC
    ${PLANNING_TEST_ROOT}
    ${CMAKE_CURRENT_LIST_DIR}/..
    ${CMAKE_CURRENT_LIST_DIR}/../..)
target_compile_definitions(planning_test_support PUBLIC
    PLANNING_TEST_CONFIG_DIR="${PNC_ROOT}/modules/configs"
    PLANNING_TEST_DATA_DIR="${PLANNING_TEST_ROOT}/data")
target_link_libraries(planning_test_support PUBLIC
    planning_component
    ${PLANNING_GTEST_LIB}
    z
    pthread)

add_custom_target(planning_tests)

# Each test binary runs in its own process; PRE_TEST discovery keeps
# configure free of test execution. Label = binary name; ctest -L is a regex,
# so -L planning selects all of them.
function(planning_add_test_binary name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} planning_test_support)
    gtest_discover_tests(${name}
        DISCOVERY_MODE PRE_TEST
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
        PROPERTIES LABELS ${name} TIMEOUT 600)
    add_dependencies(planning_tests ${name})
endfunction()

file(GLOB PLANNING_TEST_AREAS LIST_DIRECTORIES true CONFIGURE_DEPENDS ${PLANNING_TEST_ROOT}/unit/*)
foreach(area_dir ${PLANNING_TEST_AREAS})
    if(IS_DIRECTORY ${area_dir})
        get_filename_component(area ${area_dir} NAME)
        file(GLOB_RECURSE area_srcs CONFIGURE_DEPENDS ${area_dir}/*_test.cc)
        if(area_srcs)
            planning_add_test_binary(planning_${area}_test ${area_srcs})
        endif()
    endif()
endforeach()

file(GLOB_RECURSE PLANNING_REPLAY_SRCS CONFIGURE_DEPENDS ${PLANNING_TEST_ROOT}/replay/*_test.cc)
if(PLANNING_REPLAY_SRCS)
    planning_add_test_binary(planning_replay_test ${PLANNING_REPLAY_SRCS})
endif()
