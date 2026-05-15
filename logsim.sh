#!/bin/bash

# 配置文件路径
CONFIG_FILE="output/acu-linux-x86_64/pnc/conf/pnc/simulator/simulator_play_ebag.config"
BACKUP_CONFIG="${CONFIG_FILE}.bak"

# DAG 文件路径
DAG_FILE="output/acu-linux-x86_64/pnc/dag/test_planning.dag"
BACKUP_DAG="${DAG_FILE}.bak"

# Message config 文件路径
MESSAGE_CONFIG="output/acu-linux-x86_64/pnc/message/message_buffer.config"
BACKUP_MESSAGE="${MESSAGE_CONFIG}.bak"

# 默认执行命令
EXEC_CMD="./output/acu-linux-x86_64/pnc/bin/pavaro -c dag/test_planning.dag"

# 修改标志
CONFIG_MODIFIED=0
DAG_MODIFIED=0
MESSAGE_MODIFIED=0

# 还原函数
restore_config() {
    if [ $CONFIG_MODIFIED -eq 1 ] && [ -f "$BACKUP_CONFIG" ]; then
        echo "检测到中断，正在还原配置文件..."
        cp "$BACKUP_CONFIG" "$CONFIG_FILE"
        rm -f "$BACKUP_CONFIG"
        echo "配置文件已还原"
    fi
    if [ $DAG_MODIFIED -eq 1 ] && [ -f "$BACKUP_DAG" ]; then
        echo "检测到中断，正在还原 DAG 文件..."
        cp "$BACKUP_DAG" "$DAG_FILE"
        rm -f "$BACKUP_DAG"
        echo "DAG 文件已还原"
    fi
    if [ $MESSAGE_MODIFIED -eq 1 ] && [ -f "$BACKUP_MESSAGE" ]; then
        echo "检测到中断，正在还原 message config 文件..."
        cp "$BACKUP_MESSAGE" "$MESSAGE_CONFIG"
        rm -f "$BACKUP_MESSAGE"
        echo "Message config 已还原"
    fi
    stty sane 2>/dev/null
    exit 0
}

trap restore_config SIGINT

# 解析参数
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
        -p)
            MODIFY_PLANNING=1
            shift 1
            ;;
        -c)
            MODIFY_CONTROL=1
            shift 1
            ;;
        -s)
            MODIFY_SAFETY=1
            shift 1
            ;;
        *)
            echo "未知选项: $1"
            exit 1
            ;;
    esac
done

source output/acu-linux-x86_64/pnc/setup.bash

# ========== 修改 message_buffer.config ==========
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

# ========== 2. 处理 -b 参数 ==========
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

# ========== 3. 处理 -p / -c / -s 对 DAG 和 config 的修改 ==========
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

# ========== 4. 启动 pavaro ==========
$EXEC_CMD
EXIT_CODE=$?

# 如果异常退出，还原所有修改并恢复终端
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
    stty sane 2>/dev/null
    exit $EXIT_CODE
fi

# ========== 5. 正常结束，保留修改，仅删除备份 ==========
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
stty sane 2>/dev/null