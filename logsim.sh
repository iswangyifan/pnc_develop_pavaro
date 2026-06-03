#!/bin/bash

# 清除log
rm -rf output/acu-linux-x86_64/pnc/log/*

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

# 新增：-s 参数的值（秒数）
JUMP_FROM_START=""

# 新增：-d 参数标志
MODIFY_RVIZ_DEBUG=0

# ========== 还原函数（中断时调用）==========
restore_config() {
    # 1. 先终止 pavaro 及其子进程（但不立即强杀，等待自然退出）
    local pavaro_pid=$(ps --ppid $$ -o pid=,comm= | grep -E 'pavaro' | awk '{print $1}' | head -1)
    if [ -n "$pavaro_pid" ]; then
        local pgid=$(ps -o pgid= -p "$pavaro_pid" 2>/dev/null | xargs)
        echo "正在等待 pavaro 进程 (PID $pavaro_pid) 退出..."
        # 给进程最多 5 秒自然退出（Ctrl+C 已发 SIGINT）
        local waited=0
        while kill -0 "$pavaro_pid" 2>/dev/null && [ $waited -lt 5 ]; do
            sleep 1
            ((waited++))
        done
        if kill -0 "$pavaro_pid" 2>/dev/null; then
            echo "pavaro 未响应，尝试发送 SIGTERM..."
            if [ -n "$pgid" ]; then
                kill -SIGTERM -"$pgid" 2>/dev/null
            else
                kill -SIGTERM "$pavaro_pid" 2>/dev/null
            fi
            sleep 2
            if kill -0 "$pavaro_pid" 2>/dev/null; then
                echo "强制终止 pavaro..."
                if [ -n "$pgid" ]; then
                    kill -9 -"$pgid" 2>/dev/null
                else
                    kill -9 "$pavaro_pid" 2>/dev/null
                fi
            fi
        else
            echo "pavaro 已正常退出"
        fi
    fi

    # 2. 清理额外进程（bridge / rviz2 / data_recorder）
    pkill -f "pavaro_bridge" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
    pkill -9 -f "data_recorder_master" 2>/dev/null
    pkill -9 -f "data_recorder_slave" 2>/dev/null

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
    stty sane 2>/dev/null
    exit 0
}

trap restore_config SIGINT

# ========== 解析参数 ==========
EBAG_PATH=""
MODIFY_PLANNING=0
MODIFY_CONTROL=0
MODIFY_SAFETY=0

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
        -d)
            MODIFY_RVIZ_DEBUG=1
            shift 1
            ;;
        --clean-extra)
            CLEAN_EXTRA=1
            shift 1
            ;;
        *)
            echo "未知选项: $1"
            echo "用法: $0 [-b <ebag路径>] [-s <秒数>] [-p] [-c] [-safe] [-d] [--clean-extra]"
            exit 1
            ;;
    esac
done

source output/acu-linux-x86_64/debug/pnc/setup.bash

# ========== 1. 修改 message_buffer.config ==========
if [ -f "$MESSAGE_CONFIG" ]; then
    if grep -q 'history : 1' "$MESSAGE_CONFIG" && grep -q '^[[:space:]]*#allow_addrs' "$MESSAGE_CONFIG"; then
        echo "message config 已经是目标状态，无需修改"
    else
        if [ ! -f "$BACKUP_MESSAGE" ]; then
            cp "$MESSAGE_CONFIG" "$BACKUP_MESSAGE"
            echo "已备份 message config 至 $BACKUP_MESSAGE"
        fi

        if ! grep -q '^[[:space:]]*#allow_addrs' "$MESSAGE_CONFIG"; then
            sed -i 's/^\([[:space:]]*\)allow_addrs : "172.16.4.20"/\1#allow_addrs : "172.16.4.20"/' "$MESSAGE_CONFIG"
            echo "已注释 allow_addrs 行"
        fi

        if ! grep -q 'history : 1' "$MESSAGE_CONFIG"; then
            INDENT=$(grep -o '^[[:space:]]*' "$MESSAGE_CONFIG" | head -1)
            sed -i "/^[[:space:]]*#allow_addrs : \"172.16.4.20\"/i\    history : 1" "$MESSAGE_CONFIG"
            echo "已添加 history : 1"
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

# ========== 4. 处理 -p / -c / -safe 对 DAG 和 config 的修改 ==========
NEED_MODIFY=0
[ $MODIFY_PLANNING -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_CONTROL -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_SAFETY -eq 1 ] && NEED_MODIFY=1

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
echo "启动 pavaro: $EXEC_CMD"

$EXEC_CMD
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

    stty sane 2>/dev/null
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

# 清理可能的临时脚本
[ -n "$TEMP_SCRIPT" ] && rm -f "$TEMP_SCRIPT" 2>/dev/null

cleanup_extra
stty sane 2>/dev/null
exit 0
