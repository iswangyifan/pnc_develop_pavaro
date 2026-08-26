#!/bin/bash

# 清除log
rm -rf output/acu-linux-x86_64/debug/pnc/log/*

# 配置文件路径
CONFIG_FILE="output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator_play_ebag.config"
BACKUP_CONFIG="${CONFIG_FILE}.bak"

# DAG 文件路径
DAG_FILE="output/acu-linux-x86_64/debug/pnc/dag/test_planning.dag"
BACKUP_DAG="${DAG_FILE}.bak"

# Message config 文件路径
MESSAGE_CONFIG="output/acu-linux-x86_64/debug/pnc/message/message_buffer.config"
BACKUP_MESSAGE="${MESSAGE_CONFIG}.bak"

# simulator.conf 文件路径（新增 -d 参数修改）
SIMULATOR_CONF="output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator.conf"
BACKUP_SIMULATOR="${SIMULATOR_CONF}.bak"

# 默认执行命令
EXEC_CMD="./output/acu-linux-x86_64/debug/pnc/bin/pavaro -c dag/test_planning.dag"

# 修改标志
CONFIG_MODIFIED=0
DAG_MODIFIED=0
MESSAGE_MODIFIED=0
SIMULATOR_MODIFIED=0

# 是否自动清理额外进程（默认0，即不自动清理；加上 --clean-extra 后为1）
CLEAN_EXTRA=0

# 临时脚本文件（在启动额外终端时创建，终端执行后自动删除）
TEMP_SCRIPT=""

# pavaro 主进程 PID（在下方启动 pavaro 后赋值，供 trap 精确清理使用）
PAVARO_PID=""

# 新增：-s 参数的值（秒数）
JUMP_FROM_START=""

# 新增：-d 参数标志
MODIFY_RVIZ_DEBUG=0

# 是否使用 gdb 启动 pavaro
USE_GDB=0

# ========== 清理残留的 DDS / 共享内存段 ==========
# 现象：反复起停仿真后，rviz 画面闪烁、像是有“重复的 topic”在发。
# 原因：ROS2 用的 FastDDS 走共享内存(/dev/shm/fastrtps_*)，进程被强杀(SIGKILL)后这些段
#       不会自动回收；尤其是固定名的“发现端口”段 fastrtps_port*，里面残留着上一轮已死
#       节点的读/写者信息，下一轮 rviz 会匹配到这些“幽灵发布者”→ 表现为话题重复/画面闪烁。
#       pavaro_inter 是 pavaro 自身的固定名共享段，残留后也可能被下次复用而出错。
# 仅在相关进程(pavaro/bridge/rviz2)都已退出后调用，避免误删正在使用的段。
clean_stale_shm() {
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    rm -f /dev/shm/pavaro_inter /dev/shm/sem.pavaro_inter* 2>/dev/null
}

# 复原终端：被 SIGKILL 的 play_ebag 交互菜单(TUI)来不及还原终端模式。
# stty sane 只管内核行规程(回显/行缓冲/信号键)，管不到鼠标上报、备用滚动(滚轮→方向键)、
# 隐藏光标这些终端私有转义模式，这里一并复原，避免退出后滚轮滚历史、光标消失。
restore_terminal() {
    stty sane 2>/dev/null
    # 关鼠标上报(1000/1002/1003/1006/1015) + 关备用滚动(1007) + 显示光标(25h) +
    # 退备用屏(1049l) + 正常键盘(>)/正常光标键(1l)
    printf '\033[?1000l\033[?1002l\033[?1003l\033[?1006l\033[?1015l\033[?1007l\033[?25h\033[?1049l\033>\033[?1l' 2>/dev/null
}

# ========== 还原函数（中断时调用）==========
restore_config() {
    # 1. 先终止 pavaro（但不立即强杀，给一点时间自然退出）
    # 注意：pavaro 与本脚本处于同一进程组，绝不能对整个进程组发信号(kill -9 -pgid)，
    # 否则会连本脚本一起杀掉，导致后续配置无法还原。这里只精确按 PID 处理。
    local pavaro_pid="$PAVARO_PID"
    [ -z "$pavaro_pid" ] && pavaro_pid=$(ps --ppid $$ -o pid=,comm= | grep -E 'pavaro' | awk '{print $1}' | head -1)
    if [ -n "$pavaro_pid" ]; then
        # pavaro 的交互式退出流程偶发死锁，而且它会捕获 SIGINT/SIGTERM 后卡住，
        # 等它“自然退出”没有意义（每次都要等超时再强杀）。这里直接对该 PID 发
        # SIGKILL（不可被捕获，一定生效）；它遗留的共享内存段随后由 clean_stale_shm 清理。
        echo "正在停止 pavaro 进程 (PID $pavaro_pid) ..."
        kill -9 "$pavaro_pid" 2>/dev/null
    fi

    # 2. 清理额外进程（bridge / rviz2 / data_recorder）
    pkill -f "pavaro_bridge" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
    pkill -9 -f "data_recorder_master" 2>/dev/null
    pkill -9 -f "data_recorder_slave" 2>/dev/null
    # 确保 bridge/rviz2 彻底退出后再清共享内存（先给 1 秒优雅退出，再强杀）
    sleep 1
    pkill -9 -f "pavaro_bridge" 2>/dev/null
    pkill -9 -f "rviz2" 2>/dev/null

    # 2.1 清理残留的 DDS / 共享内存段（避免下次仿真话题重复 / rviz 闪烁）
    clean_stale_shm

    # 3. 还原配置文件（此时进程已终止）
    if [ $CONFIG_MODIFIED -eq 1 ] && [ -f "$BACKUP_CONFIG" ]; then
        cp "$BACKUP_CONFIG" "$CONFIG_FILE"
        rm -f "$BACKUP_CONFIG"
        echo "配置文件已还原"
    fi
    if [ $DAG_MODIFIED -eq 1 ] && [ -f "$BACKUP_DAG" ]; then
        cp "$BACKUP_DAG" "$DAG_FILE"
        rm -f "$BACKUP_DAG"
        echo "DAG 文件已还原"
    fi
    if [ $MESSAGE_MODIFIED -eq 1 ] && [ -f "$BACKUP_MESSAGE" ]; then
        cp "$BACKUP_MESSAGE" "$MESSAGE_CONFIG"
        rm -f "$BACKUP_MESSAGE"
        echo "Message config 已还原"
    fi
    if [ $SIMULATOR_MODIFIED -eq 1 ] && [ -f "$BACKUP_SIMULATOR" ]; then
        cp "$BACKUP_SIMULATOR" "$SIMULATOR_CONF"
        rm -f "$BACKUP_SIMULATOR"
        echo "simulator.conf 已还原"
    fi

    # 4. 清理临时脚本和终端设置
    [ -n "$TEMP_SCRIPT" ] && rm -f "$TEMP_SCRIPT" 2>/dev/null
    restore_terminal
    exit 0
}

trap restore_config SIGINT

# ========== 解析参数 ==========
EBAG_PATH=""
MODIFY_PLANNING=0
MODIFY_CONTROL=0
MODIFY_SAFETY=0
MODIFY_GUARDIAN=0

while [ $# -gt 0 ]; do
    case $1 in
        -b)
            if [ -z "$2" ]; then
                echo "错误：-b 选项需要指定 ebag 路径"
                exit 1
            fi
            EBAG_PATH="$2"
            shift 2
            ;;
        -s)
            if [ -z "$2" ]; then
                echo "错误：-s 选项需要指定秒数"
                exit 1
            fi
            if ! [[ "$2" =~ ^[0-9]+$ ]]; then
                echo "错误：-s 参数必须是正整数（秒数）"
                exit 1
            fi
            JUMP_FROM_START="$2"
            shift 2
            ;;
        -p)
            MODIFY_PLANNING=1
            shift 1
            ;;
        -c)
            MODIFY_CONTROL=1
            shift 1
            ;;
        -safe)
            MODIFY_SAFETY=1
            shift 1
            ;;
        -guardian)
            MODIFY_GUARDIAN=1
            shift 1
            ;;
        -d)
            MODIFY_RVIZ_DEBUG=1
            shift 1
            ;;
        --gdb)
            USE_GDB=1
            shift 1
            ;;
        --clean-extra)
            CLEAN_EXTRA=1
            shift 1
            ;;
        *)
            echo "未知选项: $1"
            echo "用法: $0 [-b <ebag路径>] [-s <秒数>] [-p] [-c] [-safe] [-guardian] [-d] [--gdb] [--clean-extra]"
            exit 1
            ;;
    esac
done

source output/acu-linux-x86_64/debug/pnc/setup.bash

# ========== 1. 修改 message_buffer.config ==========
# def_qos.allow_addrs 是中间件地址白名单：不注释掉它，DDS 能发现但收不到数据，rviz 全黑。
# 不要写死 IP —— download_deps.sh 会重装此配置并可能改地址，写死会静默失配。
ALLOW_ADDRS_RE='^[[:space:]]*#[[:space:]]*allow_addrs'
if [ -f "$MESSAGE_CONFIG" ]; then
    if grep -q 'history : 1' "$MESSAGE_CONFIG" && grep -qE "$ALLOW_ADDRS_RE" "$MESSAGE_CONFIG"; then
        echo "message config 已经是目标状态，无需修改"
    else
        if [ ! -f "$BACKUP_MESSAGE" ]; then
            cp "$MESSAGE_CONFIG" "$BACKUP_MESSAGE"
            echo "已备份 message config 至 $BACKUP_MESSAGE"
        fi

        # 注释掉 allow_addrs（匹配任意地址）
        if ! grep -qE "$ALLOW_ADDRS_RE" "$MESSAGE_CONFIG"; then
            sed -i -E 's/^([[:space:]]*)(allow_addrs[[:space:]]*:.*)$/\1#\2/' "$MESSAGE_CONFIG"
            if grep -qE "$ALLOW_ADDRS_RE" "$MESSAGE_CONFIG"; then
                echo "已注释 allow_addrs 行"
            else
                echo "警告: 未能注释 allow_addrs（配置里没有该项？）——rviz 很可能收不到数据！" >&2
            fi
        fi

        # 在 #allow_addrs 之前插入 history : 1
        if ! grep -q 'history : 1' "$MESSAGE_CONFIG"; then
            sed -i -E "/$ALLOW_ADDRS_RE/i\\    history : 1" "$MESSAGE_CONFIG"
            if grep -q 'history : 1' "$MESSAGE_CONFIG"; then
                echo "已添加 history : 1"
            else
                echo "警告: 未能添加 history : 1（未找到 #allow_addrs 锚点）" >&2
            fi
        fi

        MESSAGE_MODIFIED=1
        echo "message config 已修改"
    fi
else
    echo "警告: message config 文件不存在: $MESSAGE_CONFIG，跳过修改"
fi

# ========== 2. 处理 -b 参数（修改 ebag_name）==========
if [ -n "$EBAG_PATH" ]; then
    if [ ! -f "$CONFIG_FILE" ]; then
        echo "错误: 配置文件 $CONFIG_FILE 不存在"
        exit 1
    fi
    if [ ! -f "$BACKUP_CONFIG" ]; then
        cp "$CONFIG_FILE" "$BACKUP_CONFIG"
        echo "已备份配置文件至 $BACKUP_CONFIG"
    fi
    sed -i "s|^\([[:space:]]*ebag_name[[:space:]]*:[[:space:]]*\)\".*\"|\1\"$EBAG_PATH\"|" "$CONFIG_FILE"
    if grep -q "ebag_name[[:space:]]*:[[:space:]]*\"$EBAG_PATH\"" "$CONFIG_FILE"; then
        echo "已更新 ebag_name 为: $EBAG_PATH"
        CONFIG_MODIFIED=1
    else
        echo "警告: 可能未成功替换 ebag_name，请检查配置文件格式"
        rm -f "$BACKUP_CONFIG"
    fi
fi

# ========== 3. 处理 -s 参数（修改 jump_from_start）==========
if [ -n "$JUMP_FROM_START" ]; then
    if [ ! -f "$CONFIG_FILE" ]; then
        echo "错误: 配置文件 $CONFIG_FILE 不存在"
        exit 1
    fi
    # 备份配置文件（如果尚未备份）
    if [ ! -f "$BACKUP_CONFIG" ]; then
        cp "$CONFIG_FILE" "$BACKUP_CONFIG"
        echo "已备份配置文件至 $BACKUP_CONFIG"
    fi
    # 替换 jump_from_start 的值（支持多种空格格式）
    sed -i "s/^\([[:space:]]*jump_from_start[[:space:]]*:[[:space:]]*\)[0-9]*/\1$JUMP_FROM_START/" "$CONFIG_FILE"
    if grep -q "jump_from_start[[:space:]]*:[[:space:]]*$JUMP_FROM_START" "$CONFIG_FILE"; then
        echo "已设置 jump_from_start 为: $JUMP_FROM_START"
        CONFIG_MODIFIED=1
    else
        echo "警告: 可能未成功替换 jump_from_start，请检查配置文件格式"
        # 注意：不删除备份，因为可能后续还有其它修改（如 -b）需要备份
    fi
fi

# ========== 4. 处理 -p / -c / -safe / -guardian 对 DAG 和 config 的修改 ==========
NEED_MODIFY=0
[ $MODIFY_PLANNING -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_CONTROL -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_SAFETY -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_GUARDIAN -eq 1 ] && NEED_MODIFY=1

if [ $NEED_MODIFY -eq 1 ]; then
    # 备份文件
    if [ ! -f "$BACKUP_DAG" ] && [ -f "$DAG_FILE" ]; then
        cp "$DAG_FILE" "$BACKUP_DAG"
        echo "已备份 DAG 文件至 $BACKUP_DAG"
    fi
    if [ ! -f "$BACKUP_CONFIG" ] && [ -f "$CONFIG_FILE" ]; then
        cp "$CONFIG_FILE" "$BACKUP_CONFIG"
        echo "已备份配置文件至 $BACKUP_CONFIG"
    fi

    # 修改 DAG
    if [ $MODIFY_PLANNING -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/planning\.module"\)/\1\2/' "$DAG_FILE"
        if grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -q 'module : "module/planning\.module"'; then
            echo "已取消 DAG 中 planning 模块注释"
            DAG_MODIFIED=1
        else
            echo "警告: 取消 DAG planning 模块注释失败"
        fi
    fi
    if [ $MODIFY_CONTROL -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/control\.module"\)/\1\2/' "$DAG_FILE"
        if grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -q 'module : "module/control\.module"'; then
            echo "已取消 DAG 中 control 模块注释"
            DAG_MODIFIED=1
        else
            echo "警告: 取消 DAG control 模块注释失败"
        fi
    fi
    if [ $MODIFY_SAFETY -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety\.module"\)/\1\2/' "$DAG_FILE"
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety_monitor\.module"\)/\1\2/' "$DAG_FILE"
        SAFETY_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety\.module"')
        SAFETY_MONITOR_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety_monitor\.module"')
        if [ $SAFETY_OK -gt 0 ] && [ $SAFETY_MONITOR_OK -gt 0 ]; then
            echo "已取消 DAG 中 safety 和 safety_monitor 模块注释"
            DAG_MODIFIED=1
        else
            echo "警告: 取消 DAG safety 相关模块注释失败"
        fi
    fi
    if [ $MODIFY_GUARDIAN -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety_guardian\.module"\)/\1\2/' "$DAG_FILE"
        GUARDIAN_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety_guardian\.module"')
        if [ $GUARDIAN_OK -gt 0 ]; then
            echo "已取消 DAG 中 safety_guardian 模块注释"
            DAG_MODIFIED=1
        else
            echo "警告: 取消 DAG safety_guardian 模块注释失败"
        fi
    fi

    # 修改 config filter_topics
    if [ $MODIFY_PLANNING -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/planning",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/ref_lines",\)/\1\2/' "$CONFIG_FILE"
        PLANNING_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/planning",')
        REFLINES_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/ref_lines",')
        if [ $PLANNING_OK -gt 0 ] && [ $REFLINES_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/planning 和 /pnc/ref_lines 注释"
            CONFIG_MODIFIED=1
        else
            echo "警告: 取消 config planning 相关话题注释失败"
        fi
    fi
    if [ $MODIFY_CONTROL -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/control",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/control_debug",\)/\1\2/' "$CONFIG_FILE"
        CONTROL_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/control",')
        CONTROL_DEBUG_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/control_debug",')
        if [ $CONTROL_OK -gt 0 ] && [ $CONTROL_DEBUG_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/control 和 /pnc/control_debug 注释"
            CONFIG_MODIFIED=1
        else
            echo "警告: 取消 config control 相关话题注释失败"
        fi
    fi
    if [ $MODIFY_SAFETY -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_control",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_monitor",\)/\1\2/' "$CONFIG_FILE"
        SAFETY_CTRL_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_control",')
        SAFETY_MON_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_monitor",')
        if [ $SAFETY_CTRL_OK -gt 0 ] && [ $SAFETY_MON_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/safety_control 和 /pnc/safety_monitor 注释"
            CONFIG_MODIFIED=1
        else
            echo "警告: 取消 config safety 相关话题注释失败"
        fi
    fi
    if [ $MODIFY_GUARDIAN -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_guardian",\)/\1\2/' "$CONFIG_FILE"
        GUARDIAN_TOPIC_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_guardian",')
        if [ $GUARDIAN_TOPIC_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/safety_guardian 注释"
            CONFIG_MODIFIED=1
        else
            echo "警告: 取消 config safety_guardian 话题注释失败"
        fi
    fi

    # 清理无效备份
    if [ $DAG_MODIFIED -eq 0 ] && [ -f "$BACKUP_DAG" ]; then
        rm -f "$BACKUP_DAG"
        echo "DAG 文件未实际修改，删除无效备份"
    fi
    if [ $CONFIG_MODIFIED -eq 0 ] && [ -f "$BACKUP_CONFIG" ]; then
        rm -f "$BACKUP_CONFIG"
        echo "配置文件未实际修改，删除无效备份"
    fi
fi

# ========== 5. 处理 -d 参数（修改 simulator.conf 中的 rviz planning debug） ==========
if [ $MODIFY_RVIZ_DEBUG -eq 1 ]; then
    if [ ! -f "$SIMULATOR_CONF" ]; then
        echo "警告: simulator.conf 文件不存在: $SIMULATOR_CONF，跳过修改"
    else
        # 使用 -F 固定字符串匹配，-- 防止选项解析
        if grep -qF -- '--enable_rviz_planning_debug=true' "$SIMULATOR_CONF"; then
            echo "simulator.conf 已经是目标状态 (debug=true)，无需修改"
        elif grep -qF -- '--enable_rviz_planning_debug=false' "$SIMULATOR_CONF"; then
            # 备份文件（如果尚未备份）
            if [ ! -f "$BACKUP_SIMULATOR" ]; then
                cp "$SIMULATOR_CONF" "$BACKUP_SIMULATOR"
                echo "已备份 simulator.conf 至 $BACKUP_SIMULATOR"
            fi
            # 执行替换（直接替换字符串）
            sed -i 's/--enable_rviz_planning_debug=false/--enable_rviz_planning_debug=true/' "$SIMULATOR_CONF"
            if grep -qF -- '--enable_rviz_planning_debug=true' "$SIMULATOR_CONF"; then
                echo "已设置 --enable_rviz_planning_debug=true"
                SIMULATOR_MODIFIED=1
            else
                echo "警告: 修改 simulator.conf 失败"
                rm -f "$BACKUP_SIMULATOR"
            fi
        else
            echo "警告: simulator.conf 中未找到 --enable_rviz_planning_debug 配置项，跳过修改"
        fi
    fi
fi

# ========== 6. 启动额外终端（pavaro_bridge + rviz2） ==========

# 启动前清理可能残留的 pavaro / pavaro_bridge / rviz2 进程（防止重复 topic）
echo "检查并清理残留进程..."
# 注意：不能用 pkill -f "pavaro"，因为脚本路径中也包含 "pavaro" 会误杀自身
# 用 pkill -x 按进程名精确匹配，只杀 comm 为 "pavaro" 的进程
pkill -x pavaro 2>/dev/null
pkill -f "pavaro_bridge" 2>/dev/null
pkill -f "rviz2" 2>/dev/null
pkill -9 -f "data_recorder_master" 2>/dev/null
pkill -9 -f "data_recorder_slave" 2>/dev/null
# 等待进程退出
sleep 1
# 确认已清理
if pgrep -x pavaro >/dev/null 2>&1; then
    echo "警告: 仍有残留的 pavaro 进程，强制终止..."
    pkill -9 -x pavaro 2>/dev/null
    sleep 1
fi
if pgrep -f "pavaro_bridge" >/dev/null 2>&1; then
    echo "警告: 仍有残留的 pavaro_bridge 进程，强制终止..."
    pkill -9 -f "pavaro_bridge" 2>/dev/null
    sleep 1
fi
# 强制清掉可能残留的 rviz2
pkill -9 -f "rviz2" 2>/dev/null
# 清理上一轮仿真残留的 DDS / 共享内存段，保证本次以干净的 DDS 状态启动
# （否则 fastrtps_port* 里的幽灵节点会让 rviz 出现重复 topic / 闪烁）
clean_stale_shm

# 检查可用的终端模拟器
TERM_CMD=""
if command -v gnome-terminal &>/dev/null; then
    TERM_CMD="gnome-terminal"
elif command -v terminator &>/dev/null; then
    TERM_CMD="terminator"
else
    echo "警告：未找到 gnome-terminal 或 terminator，无法启动额外终端。"
fi

if [ -n "$TERM_CMD" ]; then
    # 创建临时脚本，内容为启动 bridge 和 rviz2 并等待
    TEMP_SCRIPT=$(mktemp)
    cat > "$TEMP_SCRIPT" <<'EOF'
#!/bin/bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/whitelist.xml
export ROS_HOME=~/.ros
mkdir -p $ROS_HOME
if [ -d .ros ]; then cp -r /workspace/.ros/* $ROS_HOME/ 2>/dev/null; fi
source /workspace/debug_tool_new/setup.bash
ros2 run pavaro-ros2-bridge pavaro_bridge > /dev/null 2>&1 &
BRIDGE_PID=$!
rviz2 -d /workspace/config.rviz > /dev/null 2>&1 &
RVIZ_PID=$!
echo "pavaro_bridge (PID $BRIDGE_PID) 和 rviz2 (PID $RVIZ_PID) 已启动"
echo "等待主程序结束关闭..."
wait $BRIDGE_PID $RVIZ_PID 2>/dev/null
EOF
    chmod +x "$TEMP_SCRIPT"
    echo "正在启动额外终端（pavaro_bridge + rviz2）..."
    if [ "$TERM_CMD" = "gnome-terminal" ]; then
        gnome-terminal -- bash -c "$TEMP_SCRIPT; rm -f $TEMP_SCRIPT" &
    else
        terminator --new-tab -x bash -c "$TEMP_SCRIPT; rm -f $TEMP_SCRIPT" &
    fi
    sleep 2  # 等待终端启动
fi

# ========== 7. 启动 pavaro ==========
if [ $USE_GDB -eq 1 ]; then
    EXEC_CMD="gdb -ex 'handle SIGPIPE nostop noprint pass' -ex run --args ./output/acu-linux-x86_64/debug/pnc/bin/pavaro -c dag/test_planning.dag"
    echo "=== GDB 调试模式 ==="
    echo "提示：gdb 启动后会自动忽略 SIGPIPE 并 run，崩溃后输入 bt full 查看堆栈。"
fi

echo "启动 pavaro: $EXEC_CMD"
echo "==================================================================="
echo "  交互菜单可正常使用 (i/f/b/r/l/o/q)。"
echo "  若按 q 后卡住无响应，按 Ctrl+C 即可强制停止并自动清理/还原配置。"
echo "==================================================================="

# 用后台任务 + wait 启动 pavaro：
#  - 非交互脚本里 '&' 不会新建进程组，pavaro 仍与本脚本同处前台进程组，
#    因此它照常独占终端、交互菜单(wgetch)正常工作。
#  - 但本脚本此时阻塞在 wait(内建命令) 而非前台外部命令上，一旦收到 SIGINT，
#    trap(restore_config) 会“立即”执行；若像原来那样前台直接跑 pavaro，
#    bash 会把 SIGINT 挂起到前台命令返回后才处理，而 pavaro 死锁时永不返回，
#    于是 Ctrl+C 表现为“毫无反应”。
$EXEC_CMD <&0 &
PAVARO_PID=$!
wait "$PAVARO_PID"
EXIT_CODE=$?

# ========== 8. 处理退出后的清理与还原 ==========
cleanup_extra() {
    if [ $CLEAN_EXTRA -eq 1 ]; then
        echo "正在清理额外进程（pavaro_bridge / rviz2）..."
        pkill -f "pavaro_bridge" 2>/dev/null
        pkill -f "rviz2" 2>/dev/null
    else
        echo "注意：额外终端中的 rviz2 未关闭，请手动关闭以结束 pavaro_bridge 进程。"
    fi
    # 清理可能残留的临时脚本
    [ -n "$TEMP_SCRIPT" ] && rm -f "$TEMP_SCRIPT" 2>/dev/null
}

# 如果异常退出，还原所有修改
if [ $EXIT_CODE -ne 0 ]; then
    echo "检测到 pavaro 异常退出 (exit code: $EXIT_CODE)，正在还原所有配置..."
    if [ $CONFIG_MODIFIED -eq 1 ] && [ -f "$BACKUP_CONFIG" ]; then
        cp "$BACKUP_CONFIG" "$CONFIG_FILE"
        rm -f "$BACKUP_CONFIG"
        echo "配置文件已还原"
    fi
    if [ $DAG_MODIFIED -eq 1 ] && [ -f "$BACKUP_DAG" ]; then
        cp "$BACKUP_DAG" "$DAG_FILE"
        rm -f "$BACKUP_DAG"
        echo "DAG 文件已还原"
    fi
    if [ $MESSAGE_MODIFIED -eq 1 ] && [ -f "$BACKUP_MESSAGE" ]; then
        cp "$BACKUP_MESSAGE" "$MESSAGE_CONFIG"
        rm -f "$BACKUP_MESSAGE"
        echo "Message config 已还原"
    fi
    if [ $SIMULATOR_MODIFIED -eq 1 ] && [ -f "$BACKUP_SIMULATOR" ]; then
        cp "$BACKUP_SIMULATOR" "$SIMULATOR_CONF"
        rm -f "$BACKUP_SIMULATOR"
        echo "simulator.conf 已还原"
    fi
    cleanup_extra
    # 清理可能残留的 data_recorder 进程
    pkill -9 -f "data_recorder_master" 2>/dev/null
    pkill -9 -f "data_recorder_slave" 2>/dev/null

    # 关闭额外终端中的 bridge 和 rviz2
    echo "正在关闭额外终端（终止 pavaro_bridge 和 rviz2）..."
    pkill -f "pavaro_bridge" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null

    # 清理可能的临时脚本
    [ -n "$TEMP_SCRIPT" ] && rm -f "$TEMP_SCRIPT" 2>/dev/null

    restore_terminal
    exit $EXIT_CODE
fi

# ========== 9. 正常结束，保留修改，仅删除备份 ==========
if [ -f "$BACKUP_CONFIG" ]; then
    rm -f "$BACKUP_CONFIG"
    echo "脚本正常结束，配置文件修改已保留（备份已清理）"
fi
if [ -f "$BACKUP_DAG" ]; then
    rm -f "$BACKUP_DAG"
    echo "脚本正常结束，DAG 文件修改已保留（备份已清理）"
fi
if [ -f "$BACKUP_MESSAGE" ]; then
    rm -f "$BACKUP_MESSAGE"
    echo "脚本正常结束，Message config 修改已保留（备份已清理）"
fi
if [ -f "$BACKUP_SIMULATOR" ]; then
    rm -f "$BACKUP_SIMULATOR"
    echo "脚本正常结束，simulator.conf 修改已保留（备份已清理）"
fi

# 清理可能残留的 data_recorder 子进程
echo "正在清理可能残留的 data_recorder 进程..."
pkill -9 -f "data_recorder_master" 2>/dev/null
pkill -9 -f "data_recorder_slave" 2>/dev/null

# 关闭额外终端中的 bridge 和 rviz2
echo "正在关闭额外终端（终止 pavaro_bridge 和 rviz2）..."
pkill -f "pavaro_bridge" 2>/dev/null
pkill -f "rviz2" 2>/dev/null
sleep 1
pkill -9 -f "pavaro_bridge" 2>/dev/null
pkill -9 -f "rviz2" 2>/dev/null

# 清理残留的 DDS / 共享内存段（避免下次仿真话题重复 / rviz 闪烁）
clean_stale_shm

# 清理可能的临时脚本
[ -n "$TEMP_SCRIPT" ] && rm -f "$TEMP_SCRIPT" 2>/dev/null

cleanup_extra
restore_terminal
exit 0
