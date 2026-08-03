#!/bin/bash
#
# sim.sh —— 场景仿真启动脚本（区别于回放仿真 logsim.sh / logsim_web.sh）
#
# 由 pavaro 进程内的 scenario_simulator 模块合成 PNC 各模块所需的全部输入 topic
# （车道线 / 定位 / 底盘 / 预测障碍物 / 领航车 / 编队状态），与 planning、control
# 形成闭环，不依赖任何 ebag。
#
#   scenario_simulator ──proto/DDS──> planning ──> control ──┐
#         ▲                                                  │
#         └──────────────  /pnc/control  ────────────────────┘
#
# 与 logsim.sh 的区别：
#   - 不回放 ebag，不加载 pnc_play_ebag / sim_time 模块
#   - 用独立的 dag/test_sim.dag，每次启动按参数重新生成 output 下的副本，无需还原
#
# 运行环境：容器 x86_dev_pnc_container 内，仓库挂载于 /workspace。
#
# 用法：
#   ./sim.sh [-S <场景名>] [-p] [-c] [-safe] [-platoon] [-m <p|k|t>] [--trailer] [--no-viz] [-h]
#     -S <场景名>   使用 conf/pnc/simulator/scenarios/<场景名>.pb.txt，默认 oval_3lane
#     -p            启用 planning 模块
#     -c            启用 control 模块
#     -safe         启用 safety + safety_monitor 模块
#     -platoon      启动即在自车前方生成领航车（编队仿真）；不加则是单车自动驾驶仿真。
#                   任何场景都支持，网页控制台的编队面板始终可用，可随时加/删领航车。
#     -m <p|k|t>    覆盖场景里的控制模式：p=直接跟随规划轨迹(不需要 control)
#                   k=运动学自行车模型 t=轮扭矩纵向动力学（后两者需配 -c）
#     --trailer     覆盖场景，挂上挂车
#     --no-viz      不加载 debug_tool / lichtblick_bridge（纯算法跑，日志最干净）
#     -h|--help     显示帮助
#
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || { echo "无法进入脚本目录 $SCRIPT_DIR"; exit 1; }

OUTPUT_ROOT="output/acu-linux-x86_64/debug/pnc"
SRC_DAG="dag/test_sim.dag"
DST_DAG="${OUTPUT_ROOT}/dag/test_sim.dag"
SCENARIO_DIR="${OUTPUT_ROOT}/conf/pnc/simulator/scenarios"
CURRENT_SCENARIO="${OUTPUT_ROOT}/conf/pnc/simulator/current_scenario.pb.txt"
LOG_DIR="${OUTPUT_ROOT}/log"
EXEC_CMD="./${OUTPUT_ROOT}/bin/pavaro -c dag/test_sim.dag"

SCENARIO="oval_3lane"
CONTROL_MODE=""
FORCE_TRAILER=0
ENABLE_PLATOON=0
ENABLE_PLANNING=0
ENABLE_CONTROL=0
ENABLE_SAFETY=0
ENABLE_VIZ=1
PAVARO_PID=""

usage() {
    sed -n '3,30p' "$0" | sed 's/^# \{0,1\}//'
    echo
    echo "可用场景："
    if [ -d "$SCENARIO_DIR" ]; then
        for f in "$SCENARIO_DIR"/*.pb.txt; do
            [ -e "$f" ] || continue
            echo "  - $(basename "$f" .pb.txt)"
        done
    else
        echo "  (未找到 $SCENARIO_DIR，请先执行 ./build.sh -q -a -t Debug)"
    fi
}

# ========== 1. 解析参数 ==========
while [[ $# -gt 0 ]]; do
    case "$1" in
        -S)
            SCENARIO="$2"
            if [ -z "$SCENARIO" ]; then echo "错误：-S 需要场景名"; exit 1; fi
            shift 2
            ;;
        -m)
            CONTROL_MODE="$2"
            case "$CONTROL_MODE" in
                p|k|t) ;;
                *) echo "错误：-m 只能是 p / k / t"; exit 1 ;;
            esac
            shift 2
            ;;
        --trailer) FORCE_TRAILER=1; shift ;;
        -platoon|--platoon) ENABLE_PLATOON=1; shift ;;
        -p)      ENABLE_PLANNING=1; shift ;;
        -c)      ENABLE_CONTROL=1;  shift ;;
        -safe)   ENABLE_SAFETY=1;   shift ;;
        --no-viz) ENABLE_VIZ=0;     shift ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "未知参数: $1"
            usage
            exit 1
            ;;
    esac
done

# ========== 2. 环境检查 ==========
if [ ! -x "${OUTPUT_ROOT}/bin/pavaro" ]; then
    echo "错误：未找到 ${OUTPUT_ROOT}/bin/pavaro，请先在容器内执行 ./build.sh -q -a -t Debug"
    exit 1
fi

SCENARIO_FILE="${SCENARIO_DIR}/${SCENARIO}.pb.txt"
if [ ! -f "$SCENARIO_FILE" ]; then
    echo "错误：场景文件不存在 $SCENARIO_FILE"
    usage
    exit 1
fi

# ========== 3. 清理残留 ==========
# pavaro 被强杀后 /dev/shm 下的 FastDDS 段不会自动回收，残留会让下一轮匹配到
# 已死节点的读写者（表现为话题重复 / 可视化闪烁），这里在启动前后各清一次。
clean_stale_shm() {
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    rm -f /dev/shm/pavaro_inter /dev/shm/sem.pavaro_inter* 2>/dev/null
}

if pgrep -x pavaro > /dev/null 2>&1; then
    echo "发现残留 pavaro 进程，正在清理..."
    pkill -9 -x pavaro 2>/dev/null
    sleep 1
fi
pkill -9 -f "data_recorder_master" 2>/dev/null
pkill -9 -f "data_recorder_slave" 2>/dev/null
clean_stale_shm

# ========== 4. 应用场景 ==========
cp "$SCENARIO_FILE" "$CURRENT_SCENARIO" || exit 1
if [ -n "$CONTROL_MODE" ]; then
    sed -i "s|^\( *\)control_mode *: *\".*\"|\1control_mode : \"${CONTROL_MODE}\"|" "$CURRENT_SCENARIO"
fi
# with_trailer 在 ego 和 lead_vehicle 两段里都有，只能改 ego 那个
if [ $FORCE_TRAILER -eq 1 ]; then
    awk '
        /^[[:space:]]*ego[[:space:]]*\{/ { inego=1; found=1; print; print "  with_trailer : true"; next }
        inego && /^[[:space:]]*with_trailer[[:space:]]*:/ { next }
        inego && /^[[:space:]]*\}/ { inego=0 }
        { print }
    ' "$CURRENT_SCENARIO" > "${CURRENT_SCENARIO}.tmp" && mv "${CURRENT_SCENARIO}.tmp" "$CURRENT_SCENARIO"
fi

# 有无领航车只由 -platoon 决定，覆盖场景文件里的 lead_vehicle.enable。
# 场景没有 lead_vehicle 段就补一个，这样任何场景都能跑编队。
apply_platoon_flag() {
    local value="$1"
    awk -v v="$value" '
        /^[[:space:]]*lead_vehicle[[:space:]]*\{/ { inblk=1; found=1; print; print "  enable : " v; next }
        inblk && /^[[:space:]]*enable[[:space:]]*:/ { next }
        inblk && /^[[:space:]]*\}/ { inblk=0 }
        { print }
        END { if (!found) { print ""; print "lead_vehicle {"; print "  enable : " v; print "}" } }
    ' "$CURRENT_SCENARIO" > "${CURRENT_SCENARIO}.tmp" && mv "${CURRENT_SCENARIO}.tmp" "$CURRENT_SCENARIO"
}
if [ $ENABLE_PLATOON -eq 1 ]; then
    apply_platoon_flag true
else
    apply_platoon_flag false
fi
ACTIVE_MODE=$(grep -oE 'control_mode *: *"[a-z]"' "$CURRENT_SCENARIO" | grep -oE '"[a-z]"' | tr -d '"')
[ -z "$ACTIVE_MODE" ] && ACTIVE_MODE="k"   # 与 proto 默认值一致
# 只看 ego 段的 with_trailer，lead_vehicle 段也有同名字段
ACTIVE_TRAILER=$(awk '
    /^[[:space:]]*ego[[:space:]]*\{/ { inego=1; next }
    inego && /^[[:space:]]*\}/ { inego=0 }
    inego && /^[[:space:]]*with_trailer[[:space:]]*:/ { gsub(/[^a-z]/, "", $3); print $3 }
' "$CURRENT_SCENARIO" | head -1)
[ -z "$ACTIVE_TRAILER" ] && ACTIVE_TRAILER="false"
if [ $ENABLE_PLATOON -eq 1 ]; then
    ACTIVE_PLATOON="是（启动即生成领航车）"
else
    ACTIVE_PLATOON="否（单车；可在网页控制台随时添加领航车）"
fi
echo "场景: ${SCENARIO}  控制模式: ${ACTIVE_MODE}  挂车: ${ACTIVE_TRAILER}"
echo "编队: ${ACTIVE_PLATOON}"

# k/t 模式靠 /pnc/control 驱动，不开 control 模块自车会一直不动
if [ "$ACTIVE_MODE" != "p" ] && [ $ENABLE_CONTROL -eq 0 ]; then
    echo
    echo "!! 控制模式 '${ACTIVE_MODE}' 需要 control 模块提供 /pnc/control，当前没有 -c，自车不会动。"
    echo "   改用下面任一种："
    echo "     ./sim.sh -S ${SCENARIO} -p -c      # 完整闭环 planning->control->动力学"
    echo "     ./sim.sh -S ${SCENARIO} -p -m p    # perfect 模式，直接跟随规划轨迹"
    echo
fi

# ========== 5. 生成 DAG ==========
# 每次都从源模板重新生成，因此无需备份/还原，也不会残留上一次启用的模块。
cp "$SRC_DAG" "$DST_DAG" || exit 1
enable_module() {
    sed -i "s|^\( *\)# *module : \"module/$1.module\"|\1module : \"module/$1.module\"|" "$DST_DAG"
}
disable_module() {
    sed -i "s|^\( *\)module : \"module/$1.module\"|\1# module : \"module/$1.module\"|" "$DST_DAG"
}
[ $ENABLE_PLANNING -eq 1 ] && enable_module planning
[ $ENABLE_CONTROL  -eq 1 ] && enable_module control
if [ $ENABLE_SAFETY -eq 1 ]; then
    enable_module safety
    enable_module safety_monitor
fi
if [ $ENABLE_VIZ -eq 0 ]; then
    disable_module debug_tool
    disable_module lichtblick_bridge
fi
echo "启用模块: $(grep -E '^[[:space:]]*module : ' "$DST_DAG" | grep -oE '[a-z_]+\.module' | sed 's|\.module||' | tr '\n' ' ')"

# ========== 6. 清空日志 ==========
mkdir -p "$LOG_DIR"
rm -f "$LOG_DIR"/* 2>/dev/null

# speed_optimizer.cc:CreateLogFile 把调试 CSV 的落盘路径写死成整车部署的
# /deepway/log，容器里那是 root 的目录，优化器一失败就刷
# "mkdir: cannot create directory '/deepway/log': Permission denied"。
# 不影响 planning（建不了目录就跳过转储），但刷屏很碍事，这里先建好并给权限。
DEBUG_CSV_DIR="/deepway/log"
if [ ! -w "$DEBUG_CSV_DIR" ]; then
    if sudo -n true 2>/dev/null; then
        sudo mkdir -p "$DEBUG_CSV_DIR" \
            && sudo chown "$(id -u):$(id -g)" "$DEBUG_CSV_DIR"
    else
        echo "提示：无法创建 $DEBUG_CSV_DIR（需要 sudo），"
        echo "     速度优化器失败时会刷 mkdir 权限错误，可忽略。"
    fi
fi

# ========== 7. 退出处理 ==========
# pavaro 捕获 SIGINT 后偶发死锁，等它自然退出没有意义，直接按 PID 发 SIGKILL。
# 绝不能对进程组发信号，否则会把本脚本一起杀掉。
cleanup() {
    local pid="$PAVARO_PID"
    [ -z "$pid" ] && pid=$(ps --ppid $$ -o pid=,comm= | grep -E 'pavaro' | awk '{print $1}' | head -1)
    if [ -n "$pid" ]; then
        echo
        echo "正在停止 pavaro (PID $pid) ..."
        kill -9 "$pid" 2>/dev/null
    fi
    pkill -9 -f "data_recorder_master" 2>/dev/null
    pkill -9 -f "data_recorder_slave" 2>/dev/null
    sleep 0.5
    clean_stale_shm
    stty sane 2>/dev/null
    echo "日志: ${LOG_DIR}/pnc.SIM.log, pnc.planning.log"
}
trap 'cleanup; exit 130' INT TERM

# ========== 8. 启动 ==========
source "${OUTPUT_ROOT}/setup.bash"
export FASTRTPS_DEFAULT_PROFILES_FILE="${SCRIPT_DIR}/whitelist.xml"

CONSOLE_PORT=$(grep -oE 'http_port *: *[0-9]+' "$CURRENT_SCENARIO" | grep -oE '[0-9]+' | head -1)
[ -z "$CONSOLE_PORT" ] && CONSOLE_PORT=8090
echo "==================================================================="
echo "  启动 pavaro: $EXEC_CMD"
echo "  控制台: http://127.0.0.1:${CONSOLE_PORT}   （2D 俯视图 + 障碍物交互）"
if [ $ENABLE_VIZ -eq 1 ]; then
    echo "  深度调试: http://127.0.0.1:8081  （Lichtblick，需先用 logsim_web.sh 起过 nginx）"
fi
echo "  Ctrl+C 停止仿真（会自动清理共享内存）"
echo "==================================================================="

# 后台起 + wait：脚本阻塞在内建 wait 上，Ctrl+C 能立即触发 trap；
# 若前台直接跑 pavaro，它死锁时 bash 会把 SIGINT 压到命令返回后才处理。
$EXEC_CMD <&0 &
PAVARO_PID=$!
wait "$PAVARO_PID"
EXIT_CODE=$?

cleanup
if [ $EXIT_CODE -ne 0 ] && [ $EXIT_CODE -ne 130 ]; then
    echo "pavaro 异常退出 (exit code: $EXIT_CODE)，检查 ${LOG_DIR}/*.log_ERROR"
fi
exit $EXIT_CODE
