#!/bin/bash
# planning 单测本地入口（容器内执行），独立的插桩 build 目录，不影响日常 build/output。
#   bash modules/planning/test/planning_ut.sh [configure|build|run|cov|all|check] [选项]
#     configure  配置 build_ut_x86（BUILD_TEST=ON + gcov 插桩，与 devops g2c 参数一致）
#     build      编译（-t <target>，默认 planning_tests 全部）
#     run        清 .gcda 后跑 ctest（-L <测试二进制名> / -R <用例正则>）
#     cov        gcovr 出报告（-f 限定目录），正式口径 + 业务分支口径
#     all        configure + build + run + cov（默认）
#     check      build -t <T> + run -L <T> + cov，一次完成，适合单个领域迭代
#   选项: -j N 并发（默认 8）  -t <target>  -L <label>  -R <regex>
#         -f <planning 下的相对目录或文件，可重复>  --no-cov 不插桩
#   例: planning_ut.sh check -t planning_mcto_test -f tasks/optimizers/multi_candi_traj_optimizer
# 整个调用持有 build_ut_x86/.ut.lock，多个进程同时调用会排队，避免互删 .gcda。
set -eo pipefail

ROOT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
BUILD_DIR=${PLANNING_UT_BUILD_DIR:-${ROOT}/build_ut_x86}
TOOLS_DIR=${BUILD_DIR}/.tools
PLANNING_DIR=${ROOT}/modules/planning
COV_FLAGS="--coverage -fprofile-abs-path -fprofile-update=atomic"
# Business branch view: only branches on lines with a source decision; drops
# log-macro lines and arcs inlined from Eigen/STL onto plain statements.
BIZ_BRANCH_EXCLUDE='(?!.*\b(if|for|while|switch|case)\b|.*\?|.*&&|.*\|\|).*|.*\b(ADEBUG|AINFO|AWARN|AERROR)\b.*'

STEP=all
JOBS=8
TARGET=planning_tests
LABEL=""
CTEST_REGEX=""
FILTERS=()
WITH_COV=1
if [[ $# -gt 0 && $1 != -* ]]; then STEP=$1; shift; fi
while [[ $# -gt 0 ]]; do
    case $1 in
        -j) JOBS=$2; shift 2 ;;
        -t) TARGET=$2; shift 2 ;;
        -L) LABEL=$2; shift 2 ;;
        -R) CTEST_REGEX=$2; shift 2 ;;
        -f) FILTERS+=("$2"); shift 2 ;;
        --no-cov) WITH_COV=0; shift ;;
        -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
        *) echo "未知参数: $1" >&2; exit 1 ;;
    esac
done

# Same env as build.sh for x86_64 Debug.
export PROJECT_ROOT_DIR=${ROOT}
export PRJECT_PLATFORM_DIR=${ROOT}/modules/devops/src/build/platform
export HW_PLATFORM=acu TARGET_OS_TYPE=linux TARGET_ARCH_TYPE=x86_64
export NATIVE_SYSROOT=/ TARGET_SYSROOT=/ PROJECT_SYS_BASELIB=/
export TARGET_DESTDIR=acu-linux-x86_64 TARGET_ENV_TYPE=linux-x86_64
export PROJECT_LOCAL_THRLIB=${ROOT}/thirdparty
export PROJECT_LOCAL_DEPENDENCY=${ROOT}/dependency
export PROJECT_LOCAL_TEMP=${ROOT}/tmp PROJECT_LOCAL_OUTPUT=${ROOT}/output
export BUILD_TYPE=Debug OUTPUT_TYPE_DIR=debug
export MODULE_VERSION=$(python3 -c "import json;print(json.load(open('${ROOT}/version.json'))['version'])")
[[ ${WITH_COV} == 1 ]] && export USER_CXX_FLAGS="${COV_FLAGS}" || export USER_CXX_FLAGS=""

# Runtime libs for test binaries (thirdparty */lib).
for d in "${PROJECT_LOCAL_THRLIB}/${TARGET_DESTDIR}"/*/lib; do
    [[ -d $d ]] && LD_LIBRARY_PATH=$d${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
done
export LD_LIBRARY_PATH

mkdir -p "${BUILD_DIR}"
exec 9>"${BUILD_DIR}/.ut.lock"
if ! flock -n 9; then
    echo "等待其他 planning_ut.sh 释放锁..."
    flock 9
fi

do_configure() {
    cmake -S "${ROOT}" -B "${BUILD_DIR}" \
        -DCMAKE_TOOLCHAIN_FILE=${PRJECT_PLATFORM_DIR}/linux/cmake/toolchain/linux-x86_64.cmake \
        -DCMAKE_BUILD_TYPE=Debug -DBUILD_TEST:BOOL=ON \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DCMAKE_INSTALL_PREFIX=${BUILD_DIR}/install > "${BUILD_DIR}/configure.log" 2>&1 \
        || { tail -30 "${BUILD_DIR}/configure.log"; return 1; }
    echo "configure ok (${BUILD_DIR}, coverage=${WITH_COV})"
}

do_build() {
    [[ -f ${BUILD_DIR}/CMakeCache.txt ]] || do_configure
    cmake --build "${BUILD_DIR}" --target "${TARGET}" -- -j"${JOBS}" > "${BUILD_DIR}/build.log" 2>&1 \
        || { grep -E 'error|Error' "${BUILD_DIR}/build.log" | head -40; return 1; }
    echo "build ok (${TARGET})"
}

do_run() {
    find "${BUILD_DIR}" -name '*.gcda' -delete
    local args=(--output-on-failure -j "${JOBS}")
    args+=(-L "${LABEL:-planning}")
    [[ -n ${CTEST_REGEX} ]] && args+=(-R "${CTEST_REGEX}")
    (cd "${BUILD_DIR}/modules/planning/test" && ctest "${args[@]}")
}

ensure_gcovr() {
    if ! PYTHONPATH=${TOOLS_DIR}/gcovr python3 -m gcovr --version > /dev/null 2>&1; then
        pip3 install -q --require-hashes --no-deps --only-binary=:all: \
            -r "${ROOT}/modules/devops/src/build/gcovr-requirements.txt" \
            --target "${TOOLS_DIR}/gcovr"
    fi
}

# Drop coverage notes of deleted test sources (CMakeFiles/<t>.dir/<rel>.cc.gcno).
clean_stale_test_notes() {
    local f rel
    while IFS= read -r f; do
        rel=${f#*/CMakeFiles/*.dir/}
        [[ -f ${PLANNING_DIR}/test/${rel%.gcno} ]] || rm -f "${f}" "${f%.gcno}.gcda"
    done < <(find "${BUILD_DIR}/modules/planning/test" -name '*.gcno')
}

# gcovr pass into $1; extra args after it.
run_gcovr() {
    local out=$1; shift
    local filters=()
    if [[ ${#FILTERS[@]} -eq 0 ]]; then
        filters=(--filter "${PLANNING_DIR}/")
    else
        local f
        for f in "${FILTERS[@]}"; do filters+=(--filter "${PLANNING_DIR}/${f%/}(/|$)"); done
    fi
    mkdir -p "${out}/html"
    # Scope: planning sources only; test/ excluded like devops coverage-scope.json.
    PYTHONPATH=${TOOLS_DIR}/gcovr python3 -m gcovr \
        --root "${ROOT}" --object-directory "${BUILD_DIR}" \
        "${filters[@]}" \
        --exclude "${PLANNING_DIR}/test/" \
        --exclude ".*\.pb\.(h|cc)$" \
        --gcov-ignore-parse-errors=all \
        -j "${JOBS}" "$@" \
        --json-summary "${out}/summary.json" --json-summary-pretty \
        --json "${out}/coverage.json" \
        --html-details "${out}/html/index.html" \
        --txt "${out}/coverage.txt" --txt-summary > "${out}/gcovr.log" 2>&1 \
        || { tail -20 "${out}/gcovr.log"; return 1; }
}

apply_business_exclude() {
    local out=$1
    local excl=${PLANNING_DIR}/test/coverage_exclude.txt
    [[ -f ${excl} ]] || return 0
    mv "${out}/coverage.json" "${out}/coverage_raw.json"
    python3 "${PLANNING_DIR}/test/tools/apply_coverage_exclude.py" \
        --root "${ROOT}" --exclude-file "${excl}" \
        --input "${out}/coverage_raw.json" --output "${out}/coverage.json"
    rm -rf "${out}/html"
    mkdir -p "${out}/html"
    PYTHONPATH=${TOOLS_DIR}/gcovr python3 -m gcovr \
        --root "${ROOT}" \
        --json-add-tracefile "${out}/coverage.json" \
        --html-details "${out}/html/index.html" \
        --json-summary "${out}/summary.json" --json-summary-pretty \
        --txt "${out}/coverage.txt" --txt-summary > "${out}/gcovr.log" 2>&1 \
        || { tail -20 "${out}/gcovr.log"; return 1; }
}

do_cov() {
    ensure_gcovr
    clean_stale_test_notes
    local out=${BUILD_DIR}/coverage
    [[ ${#FILTERS[@]} -gt 0 ]] && out=${BUILD_DIR}/coverage_${TARGET}
    rm -rf "${out}"
    run_gcovr "${out}/official"
    run_gcovr "${out}/business" --exclude-throw-branches --exclude-unreachable-branches \
        --exclude-branches-by-pattern "${BIZ_BRANCH_EXCLUDE}"
    apply_business_exclude "${out}/business"
    echo "== 正式口径（全部 gcc 分支）"; tail -3 "${out}/official/gcovr.log"
    echo "== 业务口径（只算判断语句的分支）"; tail -3 "${out}/business/gcovr.log"
    echo "report: ${out}/{official,business}/html/index.html"
    echo "未覆盖行明细: ${out}/business/coverage.txt"
}

case ${STEP} in
    configure) do_configure ;;
    build) do_build ;;
    run) do_run ;;
    cov) do_cov ;;
    all)
        do_configure && do_build
        rc=0; do_run || rc=$?
        do_cov
        exit ${rc} ;;
    check)
        [[ ${TARGET} == planning_tests ]] && { echo "check 需要 -t <测试二进制名>" >&2; exit 1; }
        LABEL=${LABEL:-${TARGET}}
        do_build
        rc=0; do_run || rc=$?
        do_cov
        exit ${rc} ;;
    *) echo "未知步骤: ${STEP}" >&2; exit 1 ;;
esac
