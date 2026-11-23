#!/bin/bash
# Control unit-test local entry (container).
#   bash modules/control/test/control_ut.sh [configure|build|run|all]
#   -j N  -t <target>  -L <label>  -R <regex>
set -eo pipefail

ROOT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
BUILD_DIR=${CONTROL_UT_BUILD_DIR:-${ROOT}/build_ut_x86}
CONTROL_DIR=${ROOT}/modules/control

STEP=all
JOBS=8
TARGET=control_tests
LABEL=""
CTEST_REGEX=""
if [[ $# -gt 0 && $1 != -* ]]; then STEP=$1; shift; fi
while [[ $# -gt 0 ]]; do
  case $1 in
    -j) JOBS=$2; shift 2 ;;
    -t) TARGET=$2; shift 2 ;;
    -L) LABEL=$2; shift 2 ;;
    -R) CTEST_REGEX=$2; shift 2 ;;
    -h|--help)
      echo "用法: bash modules/control/test/control_ut.sh [configure|build|run|all] [-j N] [-t TARGET] [-L LABEL] [-R REGEX]"
      exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 1 ;;
  esac
done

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
export USER_CXX_FLAGS="-O0 -g --coverage -fprofile-abs-path -fprofile-update=atomic"

for d in "${PROJECT_LOCAL_THRLIB}/${TARGET_DESTDIR}"/*/lib; do
  [[ -d $d ]] && LD_LIBRARY_PATH=$d${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
done
export LD_LIBRARY_PATH

mkdir -p "${BUILD_DIR}"
exec 9>"${BUILD_DIR}/.ut.lock"
if ! flock -n 9; then
  echo "等待其他 control_ut.sh 释放锁..."
  flock 9
fi

do_configure() {
  cmake -S "${ROOT}" -B "${BUILD_DIR}" \
    -DCMAKE_TOOLCHAIN_FILE=${PRJECT_PLATFORM_DIR}/linux/cmake/toolchain/linux-x86_64.cmake \
    -DCMAKE_BUILD_TYPE=Debug -DBUILD_TEST=ON \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DCMAKE_INSTALL_PREFIX=${BUILD_DIR}/install > "${BUILD_DIR}/configure.log" 2>&1 \
    || { tail -30 "${BUILD_DIR}/configure.log"; return 1; }
  echo "configure ok (${BUILD_DIR})"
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
  args+=(-L "${LABEL:-control}")
  [[ -n ${CTEST_REGEX} ]] && args+=(-R "${CTEST_REGEX}")
  (cd "${BUILD_DIR}/modules/control/test" && ctest "${args[@]}")
}

case ${STEP} in
  configure) do_configure ;;
  build) do_build ;;
  run) do_run ;;
  all) do_configure && do_build && do_run ;;
  *) echo "未知步骤: ${STEP}" >&2; exit 1 ;;
esac
