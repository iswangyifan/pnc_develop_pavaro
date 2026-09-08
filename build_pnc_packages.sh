#!/bin/bash
# build_pnc_packages.sh -- 只构建/部署三个 package:
#   pnc_common_package  -> CMake target pnc_common (连带 pnc_proto, 一起部署)
#   planning_package    -> CMake target planning_component
#   pnc_configs_package -> 配置包(无编译目标), 部署 modules/configs -> conf/pnc
#
# 用法(容器内):  cd /workspace && bash build_pnc_packages.sh [-t Debug|Release]
# 用法(宿主机):  docker exec -u developer x86_dev_pnc_container bash -lc \
#                   'cd /workspace && bash build_pnc_packages.sh'
# 选项:
#   -t Debug|Release  构建类型, 须与现有 output 缓存一致(默认 Debug)
#   -h                 帮助
# 环境:
#   J  并发核数(默认 5)

set -euo pipefail

BUILD_TYPE="Debug"
while getopts ":t:h" arg; do
    case ${arg} in
        t) BUILD_TYPE="${OPTARG}" ;;
        h) sed -n '2,15p' "$0"; exit 0 ;;
        *) echo "未知选项: -${arg}" >&2; exit 1 ;;
    esac
done
case "${BUILD_TYPE}" in
    Debug|Release) ;;
    *) echo "BUILD_TYPE 须为 Debug 或 Release" >&2; exit 1 ;;
esac

BUILD_DIR="/workspace/build/pavaro_alog/build"
OUT_DIR="/workspace/output/acu-linux-x86_64/${BUILD_TYPE,,}/pnc"
CONF_DIR="${OUT_DIR}/conf/pnc"
LIB_DIR="${OUT_DIR}/lib"
J="${J:-5}"

[ -f "${BUILD_DIR}/CMakeCache.txt" ] || {
    echo "错误: ${BUILD_DIR}/CMakeCache.txt 不存在, 请先跑一次全量 ./build.sh -qpa 完成配置" >&2
    exit 1
}

echo "============================================================"
echo " build_pnc_packages  type=${BUILD_TYPE}  j=${J}"
echo "  pnc_common_package -> pnc_common"
echo "  planning_package   -> planning_component"
echo "  pnc_configs_package-> modules/configs -> ${CONF_DIR}"
echo "============================================================"

echo "==> [1/4] pnc_common_package (target: pnc_common)"
cmake --build "${BUILD_DIR}" --target pnc_common -- -j"${J}"

echo "==> [2/4] planning_package (target: planning_component)"
cmake --build "${BUILD_DIR}" --target planning_component -- -j"${J}"

echo "==> [3/4] pnc_configs_package (deploy modules/configs -> conf/pnc)"
mkdir -p "${CONF_DIR}"
cp -a /workspace/modules/configs/. "${CONF_DIR}/"

echo "==> [4/4] install .so -> ${LIB_DIR}"
# pnc_proto 是 pnc_common 的依赖, 改了 .proto 会跟着重编。不一起部署的话运行时会加载
# 旧库, 结构体布局对不上, 表现为随机踩内存(见 Obstacle::CreateObstacle 栈溢出)。
cp -a "${BUILD_DIR}/modules/common/proto/libpnc_proto.so".* "${LIB_DIR}/"
cp -a "${BUILD_DIR}/modules/common/libpnc_common.so".*   "${LIB_DIR}/"
cp -a "${BUILD_DIR}/modules/planning/libplanning_component.so".* "${LIB_DIR}/"

echo "============================================================"
echo " 完成: pnc_common + planning_component + configs"
echo "============================================================"
