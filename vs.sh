#!/bin/bash
# virtual_scene 独立组件一键启动（容器内运行）
# 用法:
#   ./vs.sh                 # 合成仿真提供自车状态 + 独立虚拟场景组件（验证/演示）
#   ./vs.sh -d              # 仅独立组件（自车状态需外部回放喂入）
#   ./vs.sh -s <id> -l <lib.pb.txt> -t <delay_sec>
# env: VIRTUAL_SCENE_SCENARIO_ID / VIRTUAL_SCENE_LIBRARY / VIRTUAL_SCENE_DELAY_SEC
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
R="output/acu-linux-x86_64/debug/pnc"
SRC="modules/simulator/virtual_scene_standalone"
DAG="virtual_scene_runtime_test.dag"
while getopts "ds:l:t:h" opt; do
  case $opt in
    d) DAG="virtual_scene_standalone.dag";;
    s) export VIRTUAL_SCENE_SCENARIO_ID="$OPTARG";;
    l) export VIRTUAL_SCENE_LIBRARY="$OPTARG";;
    t) export VIRTUAL_SCENE_DELAY_SEC="$OPTARG";;
    h) grep '^#' "$0" | head -8; exit 0;;
  esac
done
# 默认场景库 = 独立控制台读写的源 conf（控制台保存后重启本脚本即生效）
export VIRTUAL_SCENE_LIBRARY="${VIRTUAL_SCENE_LIBRARY:-$SCRIPT_DIR/modules/simulator/virtual_scene_standalone/conf/virtual_scene_library.pb.txt}"
[ -x "$R/bin/pavaro" ] || { echo "错误: 未找到 $R/bin/pavaro，请先 ./build.sh -q -a -t Debug"; exit 1; }
# 安装 conf/dag（build.sh 不装目录）
mkdir -p "$R/conf/pnc/virtual_scene_standalone"
cp "$SRC/conf/virtual_scene_library.pb.txt" "$R/conf/pnc/virtual_scene_standalone/"
cp "$SRC/dag/$DAG" "$R/dag/"
# 清理残留：只杀本组件的 virtual_scene 进程，不动他人任务（共享环境）
for pid in $(pgrep -x pavaro 2>/dev/null); do
  if grep -q "virtual_scene" "/proc/$pid/cmdline" 2>/dev/null; then
    kill -9 "$pid" 2>/dev/null || true
  fi
done
if pgrep -x pavaro >/dev/null 2>&1; then
  echo "提示: 检测到其他 pavaro 任务在跑（非 virtual_scene），未触碰；如需独占仿真请自行确认。"
fi
cd "$R"
source setup.bash >/dev/null 2>&1
echo "启动: ./bin/pavaro -c dag/$DAG  (scenario_id=${VIRTUAL_SCENE_SCENARIO_ID:-1} delay=${VIRTUAL_SCENE_DELAY_SEC:-2.0})"
echo "验证: grep 'virtual_scene_standalone seq=' log/pavaro.log | tail"
exec ./bin/pavaro -c "dag/$DAG"
