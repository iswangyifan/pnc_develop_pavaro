#!/bin/bash
# pnc_tests.sh — 模块自定义测试运行器（CI 单测集成说明 步骤 5）
# do_build.sh -T 经 build.sh 的 run_unit_tests() source 本脚本，运行
# planning + control + safety_guardian 的 gtest 用例。
# 环境（由 run_unit_tests 设置）：
#   CMAKE_BUILD_DIR    — CMake 构建目录绝对路径
#   MODULE_NAME        — 当前模块名（pnc）
#   UT_EXECUTED_TESTS  — 进入前置 0；ut_run_ctest 统计实际执行的用例数
#                        写入该变量（「零用例即失败」硬门禁要求）
#
# 不设置 UT_CTEST_DIR：根 CMakeLists 在 ENABLE_GTEST 时 enable_testing()，
# 构建根的 CTestTestfile 递归包含三个模块的用例（psm_adapter 同款模式，
# ut_run_ctest 在 ${CMAKE_BUILD_DIR} 内执行 ctest）。
# -L 是正则：planning 二进制标签为 planning_<area>_test，control 二进制带
# control;<area> 标签，safety_guardian 二进制都带 safety_guardian 标签；
# known_failure 为已知的存量失败用例标签，CI 不执行。
pnc_ut_main() {
    if [[ -n "${PROJECT_LOCAL_THRLIB:-}" && -n "${TARGET_DESTDIR:-}" ]]; then
        local d
        for d in "${PROJECT_LOCAL_THRLIB}/${TARGET_DESTDIR}"/*/lib; do
            [[ -d "${d}" ]] && export LD_LIBRARY_PATH="${d}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
        done
    fi
    ut_run_ctest --output-on-failure -L "(planning|control|safety_guardian)" -LE "known_failure"
}

pnc_ut_main
