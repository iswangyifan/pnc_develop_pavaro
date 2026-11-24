#!/bin/bash
# 宿主机执行。默认编 planning 三个包（build_pnc_packages.sh：pnc_common + planning + configs），成功后记下源码戳。
#   build.sh [-m control] [-m safety] [-m safety_monitor] [日志文件]   编译；-m 追加编对应组件并拷到 output/lib
#   build.sh check        output/ 是当前 modules/ 编出来的就退出 0，否则 1
# 自愈：容器没起先 docker start；CMake 要重新配置（切分支后常见，报 PROJECT_ROOT_DIR is not set）
# 先带全量构建的环境变量重试，还不行再走一次 ./build.sh -q -a（约 5-7 分钟）。
# 环境变量 PNC_ROOT（默认按本脚本位置推）、PNC_CONTAINER（默认 x86_dev_pnc_container）。
PNC=${PNC_ROOT:-$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)}
C=${PNC_CONTAINER:-x86_dev_pnc_container}
STAMP=$PNC/output/acu-linux-x86_64/debug/pnc/.modules_stamp
cur() { (git -C $PNC rev-parse HEAD:modules; git -C $PNC diff HEAD -- modules; \
         git -C $PNC ls-files -o --exclude-standard -- modules | xargs -r -I{} md5sum $PNC/{}) | md5sum | cut -c1-12; }
if [ "$1" = check ]; then
  [ -f $STAMP ] && [ "$(cat $STAMP)" = "$(cur)" ] && { echo fresh; exit 0; }
  echo stale; exit 1
fi
EXTRA=()
while [ "$1" = -m ]; do
  case "$2" in
    control|safety|safety_monitor) EXTRA+=("$2") ;;
    *) echo "-m 只支持 control / safety / safety_monitor"; exit 1 ;;
  esac
  shift 2
done
LOG=${1:-$(mktemp /tmp/pnc_build_XXXX.log)}
# Container is often down after a reboot
if [ -z "$(docker ps -q -f name=^${C}$)" ]; then
  echo "container $C not running, starting"
  docker start $C > /dev/null || { echo "docker start $C failed"; exit 1; }
  sleep 3
fi
# build symlink is switched per arch; point it back to x86 after an arm build
[ "$(readlink $PNC/build)" = build_acu-linux-x86_64 ] || ln -sfn build_acu-linux-x86_64 $PNC/build
# Same x86_64 Debug env as modules/planning/test/planning_ut.sh; must stay on one line for export
ENV='R=/workspace; export PROJECT_ROOT_DIR=$R PRJECT_PLATFORM_DIR=$R/modules/devops/src/build/platform HW_PLATFORM=acu TARGET_OS_TYPE=linux TARGET_ARCH_TYPE=x86_64 NATIVE_SYSROOT=/ TARGET_SYSROOT=/ PROJECT_SYS_BASELIB=/ TARGET_DESTDIR=acu-linux-x86_64 TARGET_ENV_TYPE=linux-x86_64 PROJECT_LOCAL_THRLIB=$R/thirdparty PROJECT_LOCAL_DEPENDENCY=$R/dependency PROJECT_LOCAL_TEMP=$R/tmp PROJECT_LOCAL_OUTPUT=$R/output BUILD_TYPE=Debug OUTPUT_TYPE_DIR=debug USER_CXX_FLAGS= MODULE_VERSION=$(python3 -c "import json;print(json.load(open(\"$R/version.json\"))[\"version\"])");'
S=$(cur)
pkgs() { docker exec -u developer $C bash -lc "cd /workspace && $1 bash build_pnc_packages.sh" >> $LOG 2>&1; }
# Extra components: cmake target + copy .so, never ./build.sh -qm (it wipes output/)
extra() {
  for m in "${EXTRA[@]}"; do
    docker exec -u developer $C bash -lc "cd /workspace/build/pavaro_alog/build && \
      cmake --build . --target ${m}_component -- -j\${J:-5} && \
      cp -a modules/$m/lib${m}_component.so* /workspace/output/acu-linux-x86_64/debug/pnc/lib/" >> $LOG 2>&1 || return 1
  done
}
: > $LOG
pkgs '' && extra
RC=$?
if [ $RC -ne 0 ] && grep -q "PROJECT_ROOT_DIR is not set" $LOG; then
  echo "cmake reconfigure needed, retry with build env"
  pkgs "$ENV" && extra
  RC=$?
  if [ $RC -ne 0 ]; then
    echo "still failing, full incremental build (./build.sh -q -a)"
    docker exec -u developer $C bash -lc 'cd /workspace && ./build.sh -q -a -t Debug' >> $LOG 2>&1 && pkgs '' && extra
    RC=$?
  fi
fi
[ $RC -eq 0 ] && echo $S > $STAMP && echo "build ok ($S${EXTRA:+ +${EXTRA[*]}})" || { echo "build failed rc=$RC (log $LOG)"; grep -m5 -E "error:|Error " $LOG; }
exit $RC
