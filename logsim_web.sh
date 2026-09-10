#!/bin/bash
#
# logsim_web.sh —— 仿真回放（网页可视化版）
#
# 与 logsim.sh 功能一致（回放 ebag、按需启用 planning/control/safety/guardian 模块），
# 但可视化从「rviz2 + pavaro_bridge 桌面窗口」改为「浏览器网页」：
#
#   nginx(:8081) 静态托管 DViz/Foxglove 网页  ←HTTP←  浏览器
#   pavaro 进程内的 lichtblick_bridge(:8765) 通过 WebSocket 推送话题数据 ←WS← 网页
#
# 因此本脚本不再依赖 gnome-terminal / rviz2，只需：
#   1) 确保 /middleware 下的网页资源已就位（首次从 middleware.tar.gz + html.zip 解压）
#   2) 启动 nginx（若未运行）
#   3) 确保 DAG 中 lichtblick_bridge 模块已启用
#   4) 回放 ebag（复用 logsim.sh 的配置改写逻辑）
#   5) 打开浏览器 http://127.0.0.1:8081/ 即可看到回放
#
# 运行环境：容器 x86_dev_pnc_container 内，仓库挂载于 /workspace。
#           容器为 --network host，故宿主机 127.0.0.1:8081 / :8765 可直接访问。
#
# 支持选项（与 logsim.sh 对齐）：
#   -b <ebag路径>   指定回放的 ebag（改 simulator_play_ebag.config 的 ebag_name）
#   -s <秒数>       从起始跳过的秒数（改 jump_from_start）
#   -p              启用 planning 模块（DAG + config filter_topics）
#   -c              启用 control 模块
#   -safe           启用 safety + safety_monitor 模块
#   -guardian       启用 safety_guardian 模块
#   -d              打开 planning debug 数据发布（simulator.conf）
#   --loop <true|false>  是否循环播放（临时改 looping，退出后还原）
#   --slave         按「从板」角色运行（DAG board_role=BOARD_ROLE_SLAVE，IsSlave() 返回 true）
#                   回放从板 bag 时必须加，否则 /slave 前缀的话题订阅不上；不加即为主板
#   --gdb           使用 gdb 启动 pavaro（排查崩溃，进入 gdb 后输入 run 开始运行）
# 网页可视化附加选项：
#   --reinstall             强制重新解压 middleware.tar.gz / html.zip 到 /middleware
#   --no-nginx              不管理 nginx（假设已自行启动）
#   --stop-nginx-on-exit    脚本结束时一并停止 nginx（默认保持运行，便于下次直接刷新）
#   --web-port <端口>       仅用于提示信息的网页端口（默认 8081，需与 nginx.conf 一致）
#   --ws-port  <端口>       仅用于提示信息的 WebSocket 端口（默认 8765）
#   -h | --help             显示帮助
#
# ============================================================================

# 切到脚本所在目录（= pnc 根 = 容器内 /workspace），保证相对路径正确
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || { echo "无法进入脚本目录 $SCRIPT_DIR"; exit 1; }

# ========== 路径常量 ==========
# 配置文件（相对 pnc 根，与 logsim.sh 完全一致）
CONFIG_FILE="output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator_play_ebag.config"
BACKUP_CONFIG="${CONFIG_FILE}.bak"

DAG_FILE="output/acu-linux-x86_64/debug/pnc/dag/test_planning.dag"
BACKUP_DAG="${DAG_FILE}.bak"

MESSAGE_CONFIG="output/acu-linux-x86_64/debug/pnc/message/message_buffer.config"
BACKUP_MESSAGE="${MESSAGE_CONFIG}.bak"

SIMULATOR_CONF="output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator.conf"
BACKUP_SIMULATOR="${SIMULATOR_CONF}.bak"

# pavaro 启动命令（与 logsim.sh 一致）
EXEC_CMD="./output/acu-linux-x86_64/debug/pnc/bin/pavaro -c dag/test_planning.dag"

# ========== 网页可视化相关路径 / 端口 ==========
# nginx.conf 内部使用的是绝对路径 /middleware/...，故网页资源必须落在容器根的 /middleware。
MIDDLEWARE_TARBALL="middleware.tar.gz"          # 位于 pnc 根 = /workspace
HTML_ZIP="html.zip"                             # 位于 pnc 根 = /workspace
MIDDLEWARE_ROOT="/middleware"
NGINX_CONF="${MIDDLEWARE_ROOT}/nginx/nginx.conf"
FOXGLOVE_DIR="${MIDDLEWARE_ROOT}/nginx/foxglove"
DEPLOY_STAMP="${MIDDLEWARE_ROOT}/.deploy_stamp"  # 记录已部署的 html.zip/tar 指纹，用于识别更新
WEB_PORT=8081                                   # 与 nginx.conf 中 listen 一致
WS_PORT=8765                                    # lichtblick_bridge 的 WebSocket 端口

# ========== 修改标志 ==========
CONFIG_MODIFIED=0
DAG_MODIFIED=0
MESSAGE_MODIFIED=0
SIMULATOR_MODIFIED=0

# pavaro 主进程 PID（供 trap 精确清理）
PAVARO_PID=""

# 选项默认值
EBAG_PATH=""
JUMP_FROM_START=""
MODIFY_PLANNING=0
MODIFY_CONTROL=0
MODIFY_SAFETY=0
MODIFY_GUARDIAN=0
MODIFY_RVIZ_DEBUG=0
BOARD_ROLE=BOARD_ROLE_MASTER   # --slave 时改为 BOARD_ROLE_SLAVE

REINSTALL_ASSETS=0
MANAGE_NGINX=1
STOP_NGINX_ON_EXIT=0
NGINX_STARTED_BY_US=0
MW_REDEPLOYED=0            # 本次是否重新解压了 middleware.tar.gz（nginx.conf 可能变→需 reload）
USE_GDB=0                  # 是否使用 gdb 启动 pavaro
MODIFY_LOOPING=0           # --loop：临时改 looping
LOOPING_VALUE=""

# ========== 通用清理函数（复用 logsim.sh 的思路） ==========
# 反复起停后残留的 FastDDS 共享内存段会导致下一轮话题重复 / 数据错乱，进程退出后清理。
clean_stale_shm() {
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    rm -f /dev/shm/pavaro_inter /dev/shm/sem.pavaro_inter* 2>/dev/null
}

# 被 SIGKILL 的 play_ebag 交互菜单(TUI)来不及还原终端模式，这里复原。
restore_terminal() {
    stty sane 2>/dev/null
    printf '\033[?1000l\033[?1002l\033[?1003l\033[?1006l\033[?1015l\033[?1007l\033[?25h\033[?1049l\033>\033[?1l' 2>/dev/null
}

# 停止 nginx（仅在我们负责管理且需要停止时调用）
stop_nginx() {
    echo "正在停止 nginx ..."
    sudo nginx -c "$NGINX_CONF" -s quit 2>/dev/null || sudo pkill -x nginx 2>/dev/null
}

# ========== 还原函数（中断 / 退出时调用） ==========
restore_config() {
    # 1. 精确按 PID 杀 pavaro（绝不对整个进程组发信号，否则会杀掉本脚本导致无法还原）
    local pavaro_pid="$PAVARO_PID"
    [ -z "$pavaro_pid" ] && pavaro_pid=$(ps --ppid $$ -o pid=,comm= | grep -E 'pavaro' | awk '{print $1}' | head -1)
    if [ -n "$pavaro_pid" ]; then
        echo "正在停止 pavaro 进程 (PID $pavaro_pid) ..."
        kill -9 "$pavaro_pid" 2>/dev/null
    fi

    # 2. 清理 play_ebag 可能拉起的 data_recorder 子进程
    pkill -9 -f "data_recorder_master" 2>/dev/null
    pkill -9 -f "data_recorder_slave" 2>/dev/null
    sleep 1

    # 3. 清理残留 DDS 共享内存段
    clean_stale_shm

    # 4. 还原配置文件
    if [ $CONFIG_MODIFIED -eq 1 ] && [ -f "$BACKUP_CONFIG" ]; then
        cp "$BACKUP_CONFIG" "$CONFIG_FILE"; rm -f "$BACKUP_CONFIG"; echo "配置文件已还原"
    fi
    if [ $DAG_MODIFIED -eq 1 ] && [ -f "$BACKUP_DAG" ]; then
        cp "$BACKUP_DAG" "$DAG_FILE"; rm -f "$BACKUP_DAG"; echo "DAG 文件已还原"
    fi
    if [ $MESSAGE_MODIFIED -eq 1 ] && [ -f "$BACKUP_MESSAGE" ]; then
        cp "$BACKUP_MESSAGE" "$MESSAGE_CONFIG"; rm -f "$BACKUP_MESSAGE"; echo "Message config 已还原"
    fi
    if [ $SIMULATOR_MODIFIED -eq 1 ] && [ -f "$BACKUP_SIMULATOR" ]; then
        cp "$BACKUP_SIMULATOR" "$SIMULATOR_CONF"; rm -f "$BACKUP_SIMULATOR"; echo "simulator.conf 已还原"
    fi

    # 5. 按需停止 nginx（默认保留，方便下次直接刷新页面）
    if [ $MANAGE_NGINX -eq 1 ] && [ $STOP_NGINX_ON_EXIT -eq 1 ]; then
        stop_nginx
    fi

    restore_terminal
    exit 0
}

trap restore_config SIGINT

usage() {
    # 打印文件顶部（shebang 之后）连续的注释块作为帮助
    awk 'NR==1{next} /^#/{sub(/^# ?/,""); print; next} {exit}' "${BASH_SOURCE[0]}"
    exit 0
}

# ========== 解析参数 ==========
while [ $# -gt 0 ]; do
    case $1 in
        -b)
            [ -z "$2" ] && { echo "错误：-b 选项需要指定 ebag 路径"; exit 1; }
            EBAG_PATH="$2"; shift 2 ;;
        -s)
            [ -z "$2" ] && { echo "错误：-s 选项需要指定秒数"; exit 1; }
            [[ "$2" =~ ^[0-9]+$ ]] || { echo "错误：-s 参数必须是正整数（秒数）"; exit 1; }
            JUMP_FROM_START="$2"; shift 2 ;;
        -p) MODIFY_PLANNING=1; shift 1 ;;
        -c) MODIFY_CONTROL=1; shift 1 ;;
        -safe) MODIFY_SAFETY=1; shift 1 ;;
        -guardian) MODIFY_GUARDIAN=1; shift 1 ;;
        -d) MODIFY_RVIZ_DEBUG=1; shift 1 ;;
        --slave) BOARD_ROLE=BOARD_ROLE_SLAVE; shift 1 ;;
        --reinstall) REINSTALL_ASSETS=1; shift 1 ;;
        --no-nginx) MANAGE_NGINX=0; shift 1 ;;
        --stop-nginx-on-exit) STOP_NGINX_ON_EXIT=1; shift 1 ;;
        --web-port)
            [ -z "$2" ] && { echo "错误：--web-port 需要指定端口"; exit 1; }
            WEB_PORT="$2"; shift 2 ;;
        --ws-port)
            [ -z "$2" ] && { echo "错误：--ws-port 需要指定端口"; exit 1; }
            WS_PORT="$2"; shift 2 ;;
        --gdb) USE_GDB=1; shift 1 ;;
        --loop)
            [ -z "$2" ] && { echo "错误：--loop 需要指定 true 或 false"; exit 1; }
            case "$2" in
                true|false) MODIFY_LOOPING=1; LOOPING_VALUE="$2"; shift 2 ;;
                *) echo "错误：--loop 只能是 true 或 false"; exit 1 ;;
            esac ;;
        -h|--help) usage ;;
        *)
            echo "未知选项: $1"
            echo "用法: $0 [-b <ebag路径>] [-s <秒数>] [-p] [-c] [-safe] [-guardian] [-d] [--loop true|false] [--slave] [--gdb] [--reinstall] [--no-nginx] [--stop-nginx-on-exit]"
            exit 1 ;;
    esac
done

# ========== 环境自检 ==========
if [ ! -f /.dockerenv ]; then
    echo "警告：未检测到容器环境(/.dockerenv)。本脚本需在 x86_dev_pnc_container 内、仓库根(/workspace)下运行。"
fi
if [ ! -x "output/acu-linux-x86_64/debug/pnc/bin/pavaro" ]; then
    echo "错误：未找到 pavaro 可执行文件，请确认已构建，且在 pnc 仓库根目录下运行本脚本。"
    exit 1
fi

# 清除旧日志
rm -rf output/acu-linux-x86_64/debug/pnc/log/* 2>/dev/null

source output/acu-linux-x86_64/debug/pnc/setup.bash

# ============================================================================
# A. 准备网页资源（/middleware）
#    自动识别 pnc 目录下 html.zip / middleware.tar.gz 是否更新：
#    每次把压缩包的 md5 与上次部署记录($DEPLOY_STAMP)比对，变了就自动重解压替换。
#    触发重部署的条件：--reinstall、目标缺失、或压缩包 md5 与记录不一致。
# ============================================================================
ensure_web_assets() {
    # 当前压缩包指纹（用于识别更新）
    local html_md5="" mw_md5=""
    [ -f "$HTML_ZIP" ]           && html_md5=$(md5sum "$HTML_ZIP" | awk '{print $1}')
    [ -f "$MIDDLEWARE_TARBALL" ] && mw_md5=$(md5sum "$MIDDLEWARE_TARBALL" | awk '{print $1}')

    # 上次部署时记录的指纹
    local prev_html="" prev_mw=""
    if [ -f "$DEPLOY_STAMP" ]; then
        prev_html=$(sed -n 's/^html=//p' "$DEPLOY_STAMP")
        prev_mw=$(sed -n 's/^middleware=//p' "$DEPLOY_STAMP")
    fi

    # 分别判断中间件(nginx) 与 前端(foxglove) 是否需要重新部署
    local need_mw=0 need_html=0
    if [ $REINSTALL_ASSETS -eq 1 ]; then need_mw=1; need_html=1; fi
    [ ! -f "$NGINX_CONF" ]              && need_mw=1
    [ ! -f "$FOXGLOVE_DIR/index.html" ] && need_html=1
    [ "$mw_md5"   != "$prev_mw"   ]     && need_mw=1     # middleware.tar.gz 有更新
    [ "$html_md5" != "$prev_html" ]     && need_html=1   # html.zip 有更新

    if [ $need_mw -eq 0 ] && [ $need_html -eq 0 ]; then
        echo "网页资源已是最新（与 html.zip / middleware.tar.gz 一致），跳过解压。"
        return 0
    fi

    # /middleware 属于容器根、由 root 拥有 → 需要 sudo（developer 已配置 NOPASSWD）
    if ! sudo -n true 2>/dev/null; then
        echo "错误：需要免密 sudo 才能部署到 $MIDDLEWARE_ROOT，请检查容器 sudo 配置。"
        exit 1
    fi

    # 中间件（nginx 配置 + 目录结构）
    if [ $need_mw -eq 1 ]; then
        [ -f "$MIDDLEWARE_TARBALL" ] || { echo "错误：未找到 $SCRIPT_DIR/$MIDDLEWARE_TARBALL，无法部署网页中间件。"; exit 1; }
        echo "  解压 $MIDDLEWARE_TARBALL -> /（生成 $MIDDLEWARE_ROOT）..."
        sudo tar xzf "$MIDDLEWARE_TARBALL" -C / || { echo "解压 $MIDDLEWARE_TARBALL 失败"; exit 1; }
        MW_REDEPLOYED=1
    fi

    # 前端（foxglove）：先清空再解压，保证与 html.zip 完全一致、不残留旧 chunk
    if [ $need_html -eq 1 ]; then
        [ -f "$HTML_ZIP" ] || { echo "错误：未找到 $SCRIPT_DIR/$HTML_ZIP，无法部署网页前端。"; exit 1; }
        if [ -n "$prev_html" ] && [ "$html_md5" != "$prev_html" ]; then
            echo "  检测到 html.zip 已更新 → 清空并重新解压 -> $FOXGLOVE_DIR ..."
        else
            echo "  解压 $HTML_ZIP -> $FOXGLOVE_DIR ..."
        fi
        sudo rm -rf "$FOXGLOVE_DIR"
        sudo mkdir -p "$FOXGLOVE_DIR"
        sudo unzip -o -q "$HTML_ZIP" -d "$FOXGLOVE_DIR" || { echo "解压 $HTML_ZIP 失败"; exit 1; }
    fi

    # nginx 需要读写 temp/log 目录
    sudo mkdir -p "$MIDDLEWARE_ROOT/nginx/log" \
                  "$MIDDLEWARE_ROOT/nginx/temp/client_body" \
                  "$MIDDLEWARE_ROOT/nginx/temp/proxy" \
                  "$MIDDLEWARE_ROOT/nginx/temp/fastcgi" \
                  "$MIDDLEWARE_ROOT/nginx/temp/uwsgi" \
                  "$MIDDLEWARE_ROOT/nginx/temp/scgi" 2>/dev/null

    if [ ! -f "$FOXGLOVE_DIR/index.html" ] || [ ! -f "$NGINX_CONF" ]; then
        echo "错误：部署后仍缺少 $NGINX_CONF 或 $FOXGLOVE_DIR/index.html"
        exit 1
    fi

    # 记录本次部署指纹，供下次比对（写在容器根，需 sudo）
    printf 'html=%s\nmiddleware=%s\n' "$html_md5" "$mw_md5" | sudo tee "$DEPLOY_STAMP" >/dev/null
    echo "网页资源部署完成。（若网页已打开，刷新一下即可看到新前端）"
}

# ============================================================================
# B. 启动 / 复用 nginx
# ============================================================================
ensure_nginx() {
    if [ $MANAGE_NGINX -eq 0 ]; then
        echo "已指定 --no-nginx，跳过 nginx 管理（请自行确保 :$WEB_PORT 已在提供网页）。"
        return 0
    fi

    # 已在用相同配置运行？
    if pgrep -f "nginx.*$NGINX_CONF" >/dev/null 2>&1; then
        echo "nginx 已在运行（配置 $NGINX_CONF）。"
        # 前端(foxglove)内容更新无需 reload（nginx 每请求从磁盘读且禁缓存，刷新页面即可）；
        # 仅当 nginx.conf 可能变化（重新解压了 middleware.tar.gz）时才 reload。
        if [ $MW_REDEPLOYED -eq 1 ]; then
            echo "  nginx 配置可能已更新，reload nginx ..."
            sudo nginx -c "$NGINX_CONF" -s reload 2>/dev/null
        fi
        return 0
    fi

    # 校验配置
    if ! sudo nginx -t -c "$NGINX_CONF" >/dev/null 2>&1; then
        echo "错误：nginx 配置校验失败："
        sudo nginx -t -c "$NGINX_CONF"
        exit 1
    fi

    echo "启动 nginx（配置 $NGINX_CONF）..."
    sudo nginx -c "$NGINX_CONF" || { echo "nginx 启动失败"; exit 1; }
    NGINX_STARTED_BY_US=1
    sleep 1

    if ss -tln 2>/dev/null | grep -q ":$WEB_PORT "; then
        echo "nginx 已监听 :$WEB_PORT"
    else
        echo "警告：nginx 似乎未监听 :$WEB_PORT，请检查 $MIDDLEWARE_ROOT/nginx/log/error.log"
    fi
}

# ============================================================================
# C. 确保 DAG 中 lichtblick_bridge（网页数据源）已启用
# ============================================================================
ensure_bridge_in_dag() {
    if [ ! -f "$DAG_FILE" ]; then
        echo "错误：DAG 文件不存在: $DAG_FILE"; exit 1
    fi
    # 已启用（存在未被注释的 lichtblick_bridge 行）？
    if grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -q 'module : "module/lichtblick_bridge\.module"'; then
        return 0
    fi
    # 存在被注释的行 → 取消注释（需先备份）
    if grep -qE '^[[:space:]]*#[[:space:]]*module : "module/lichtblick_bridge\.module"' "$DAG_FILE"; then
        if [ ! -f "$BACKUP_DAG" ]; then cp "$DAG_FILE" "$BACKUP_DAG"; fi
        sed -i 's/^\([[:space:]]*\)#[[:space:]]*\(module : "module\/lichtblick_bridge\.module"\)/\1\2/' "$DAG_FILE"
        DAG_MODIFIED=1
        echo "已在 DAG 中启用 lichtblick_bridge（网页数据源）。"
    else
        echo "警告：DAG 中未找到 lichtblick_bridge.module，网页可能收不到数据。"
        echo "      请在 $DAG_FILE 的 modules{} 中加入：module : \"module/lichtblick_bridge.module\""
    fi
}

# ============================================================================
# D. 设置 DAG 的 board_role（决定 IsMaster() / IsSlave()）
#    board_role 是 DagConfig 的顶层字段，只来自 DAG，bag 里没有这个信息。
#    回放从板 bag 必须设成 BOARD_ROLE_SLAVE，否则 planning/control/safety 的
#    SubTopic() 不加 /slave 前缀，/slave/perception/em/prediction 等话题订阅不上。
# ============================================================================
# Enc3 DAG：容器里部分工具（cat/sed/grep）读时透明解密、sed -i 写回时重加密。
# 禁止对 Enc3 用 printf>> / 裸 open 追加明文，否则密文后粘明文，pavaro 解析失败。
# 校验请用 cat|grep（走解密），不要用 grep -a（会扫密文）。
dag_grep() {
    cat "$DAG_FILE" | grep "$@"
}

set_board_role_in_dag() {
    local role="$1"
    [ -f "$DAG_FILE" ] || { echo "错误：DAG 文件不存在: $DAG_FILE"; exit 1; }

    local target_re="^[[:space:]]*board_role[[:space:]]*:[[:space:]]*${role}[[:space:]]*$"
    if dag_grep -qE "$target_re"; then
        echo "DAG board_role 已是 $role，无需修改"
        return 0
    fi

    [ -f "$BACKUP_DAG" ] || { cp "$DAG_FILE" "$BACKUP_DAG"; echo "已备份 DAG 文件至 $BACKUP_DAG"; }
    DAG_MODIFIED=1

    if dag_grep -qE '^[[:space:]]*board_role[[:space:]]*:'; then
        sed -i -E "s|^([[:space:]]*board_role[[:space:]]*:[[:space:]]*).*|\1${role}|" "$DAG_FILE"
    else
        # 必须用 sed 追加（Enc3 会重加密）；不要 printf>>
        sed -i -e '$a\' -e "board_role : ${role}" "$DAG_FILE"
    fi

    if dag_grep -qE "$target_re"; then
        if [ "$role" = "BOARD_ROLE_SLAVE" ]; then
            echo "已设置 DAG board_role = $role（从板：预测等话题订阅 /slave 前缀名）"
        else
            echo "已设置 DAG board_role = $role（主板：话题不加前缀）"
        fi
    else
        echo "警告：设置 board_role 失败，请检查 $DAG_FILE"
    fi
}

# ============================================================================
# 主流程
# ============================================================================
ensure_web_assets
ensure_nginx

# ---------- 1. 修改 message_buffer.config（与 logsim.sh 一致，保证桥接/订阅端能收到数据） ----------
ALLOW_ADDRS_RE='^[[:space:]]*#[[:space:]]*allow_addrs'
if [ -f "$MESSAGE_CONFIG" ]; then
    if grep -q 'history : 1' "$MESSAGE_CONFIG" && grep -qE "$ALLOW_ADDRS_RE" "$MESSAGE_CONFIG"; then
        echo "message config 已经是目标状态，无需修改"
    else
        [ -f "$BACKUP_MESSAGE" ] || { cp "$MESSAGE_CONFIG" "$BACKUP_MESSAGE"; echo "已备份 message config 至 $BACKUP_MESSAGE"; }
        if ! grep -qE "$ALLOW_ADDRS_RE" "$MESSAGE_CONFIG"; then
            sed -i -E 's/^([[:space:]]*)(allow_addrs[[:space:]]*:.*)$/\1#\2/' "$MESSAGE_CONFIG"
        fi
        if ! grep -q 'history : 1' "$MESSAGE_CONFIG"; then
            sed -i -E "/$ALLOW_ADDRS_RE/i\\    history : 1" "$MESSAGE_CONFIG"
        fi
        MESSAGE_MODIFIED=1
        echo "message config 已修改"
    fi
else
    echo "警告: message config 文件不存在: $MESSAGE_CONFIG，跳过修改"
fi

# ---------- 2. -b：修改 ebag_name ----------
if [ -n "$EBAG_PATH" ]; then
    [ -f "$CONFIG_FILE" ] || { echo "错误: 配置文件 $CONFIG_FILE 不存在"; exit 1; }
    [ -f "$BACKUP_CONFIG" ] || { cp "$CONFIG_FILE" "$BACKUP_CONFIG"; echo "已备份配置文件至 $BACKUP_CONFIG"; }
    sed -i "s|^\([[:space:]]*ebag_name[[:space:]]*:[[:space:]]*\)\".*\"|\1\"$EBAG_PATH\"|" "$CONFIG_FILE"
    if grep -q "ebag_name[[:space:]]*:[[:space:]]*\"$EBAG_PATH\"" "$CONFIG_FILE"; then
        echo "已更新 ebag_name 为: $EBAG_PATH"; CONFIG_MODIFIED=1
    else
        echo "警告: 可能未成功替换 ebag_name，请检查配置文件格式"; rm -f "$BACKUP_CONFIG"
    fi
fi

# ---------- 3. -s：修改 jump_from_start ----------
if [ -n "$JUMP_FROM_START" ]; then
    [ -f "$CONFIG_FILE" ] || { echo "错误: 配置文件 $CONFIG_FILE 不存在"; exit 1; }
    [ -f "$BACKUP_CONFIG" ] || { cp "$CONFIG_FILE" "$BACKUP_CONFIG"; echo "已备份配置文件至 $BACKUP_CONFIG"; }
    sed -i "s/^\([[:space:]]*jump_from_start[[:space:]]*:[[:space:]]*\)[0-9]*/\1$JUMP_FROM_START/" "$CONFIG_FILE"
    if grep -q "jump_from_start[[:space:]]*:[[:space:]]*$JUMP_FROM_START" "$CONFIG_FILE"; then
        echo "已设置 jump_from_start 为: $JUMP_FROM_START"; CONFIG_MODIFIED=1
    else
        echo "警告: 可能未成功替换 jump_from_start，请检查配置文件格式"
    fi
fi

# ---------- 3b. --loop：修改 looping ----------
if [ $MODIFY_LOOPING -eq 1 ]; then
    [ -f "$CONFIG_FILE" ] || { echo "错误: 配置文件 $CONFIG_FILE 不存在"; exit 1; }
    [ -f "$BACKUP_CONFIG" ] || { cp "$CONFIG_FILE" "$BACKUP_CONFIG"; echo "已备份配置文件至 $BACKUP_CONFIG"; }
    sed -i -E "s/^([[:space:]]*looping[[:space:]]*:).*/\1 $LOOPING_VALUE/" "$CONFIG_FILE"
    if grep -qE "looping[[:space:]]*:[[:space:]]*$LOOPING_VALUE" "$CONFIG_FILE"; then
        echo "已设置 looping 为: $LOOPING_VALUE"; CONFIG_MODIFIED=1
    else
        echo "警告: 可能未成功替换 looping，请检查配置文件格式"
    fi
fi

# ---------- 4. -p / -c / -safe / -guardian：改 DAG 模块 + config filter_topics（与 logsim.sh 一致） ----------
NEED_MODIFY=0
[ $MODIFY_PLANNING -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_CONTROL -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_SAFETY -eq 1 ] && NEED_MODIFY=1
[ $MODIFY_GUARDIAN -eq 1 ] && NEED_MODIFY=1

if [ $NEED_MODIFY -eq 1 ]; then
    [ -f "$BACKUP_DAG" ] || { [ -f "$DAG_FILE" ] && cp "$DAG_FILE" "$BACKUP_DAG" && echo "已备份 DAG 文件至 $BACKUP_DAG"; }
    [ -f "$BACKUP_CONFIG" ] || { [ -f "$CONFIG_FILE" ] && cp "$CONFIG_FILE" "$BACKUP_CONFIG" && echo "已备份配置文件至 $BACKUP_CONFIG"; }

    if [ $MODIFY_PLANNING -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/planning\.module"\)/\1\2/' "$DAG_FILE"
        if grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -q 'module : "module/planning\.module"'; then
            echo "已取消 DAG 中 planning 模块注释"; DAG_MODIFIED=1
        else echo "警告: 取消 DAG planning 模块注释失败"; fi
    fi
    if [ $MODIFY_CONTROL -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/control\.module"\)/\1\2/' "$DAG_FILE"
        if grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -q 'module : "module/control\.module"'; then
            echo "已取消 DAG 中 control 模块注释"; DAG_MODIFIED=1
        else echo "警告: 取消 DAG control 模块注释失败"; fi
    fi
    if [ $MODIFY_SAFETY -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety\.module"\)/\1\2/' "$DAG_FILE"
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety_monitor\.module"\)/\1\2/' "$DAG_FILE"
        SAFETY_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety\.module"')
        SAFETY_MONITOR_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety_monitor\.module"')
        if [ $SAFETY_OK -gt 0 ] && [ $SAFETY_MONITOR_OK -gt 0 ]; then
            echo "已取消 DAG 中 safety 和 safety_monitor 模块注释"; DAG_MODIFIED=1
        else echo "警告: 取消 DAG safety 相关模块注释失败"; fi
    fi
    if [ $MODIFY_GUARDIAN -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \(module : "module\/safety_guardian\.module"\)/\1\2/' "$DAG_FILE"
        GUARDIAN_OK=$(grep -v '^[[:space:]]*#' "$DAG_FILE" | grep -c 'module : "module/safety_guardian\.module"')
        if [ $GUARDIAN_OK -gt 0 ]; then
            echo "已取消 DAG 中 safety_guardian 模块注释"; DAG_MODIFIED=1
        else echo "警告: 取消 DAG safety_guardian 模块注释失败"; fi
    fi

    if [ $MODIFY_PLANNING -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/planning",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/ref_lines",\)/\1\2/' "$CONFIG_FILE"
        PLANNING_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/planning",')
        REFLINES_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/ref_lines",')
        if [ $PLANNING_OK -gt 0 ] && [ $REFLINES_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/planning 和 /pnc/ref_lines 注释"; CONFIG_MODIFIED=1
        else echo "警告: 取消 config planning 相关话题注释失败"; fi
    fi
    if [ $MODIFY_CONTROL -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/control",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/control_debug",\)/\1\2/' "$CONFIG_FILE"
        CONTROL_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/control",')
        CONTROL_DEBUG_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/control_debug",')
        if [ $CONTROL_OK -gt 0 ] && [ $CONTROL_DEBUG_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/control 和 /pnc/control_debug 注释"; CONFIG_MODIFIED=1
        else echo "警告: 取消 config control 相关话题注释失败"; fi
    fi
    if [ $MODIFY_SAFETY -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_control",\)/\1\2/' "$CONFIG_FILE"
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_monitor",\)/\1\2/' "$CONFIG_FILE"
        SAFETY_CTRL_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_control",')
        SAFETY_MON_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_monitor",')
        if [ $SAFETY_CTRL_OK -gt 0 ] && [ $SAFETY_MON_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/safety_control 和 /pnc/safety_monitor 注释"; CONFIG_MODIFIED=1
        else echo "警告: 取消 config safety 相关话题注释失败"; fi
    fi
    if [ $MODIFY_GUARDIAN -eq 1 ]; then
        sed -i 's/^\([[:space:]]*\)# \([[:space:]]*"\/pnc\/safety_guardian",\)/\1\2/' "$CONFIG_FILE"
        GUARDIAN_TOPIC_OK=$(grep -v '^[[:space:]]*#' "$CONFIG_FILE" | grep -c '"/pnc/safety_guardian",')
        if [ $GUARDIAN_TOPIC_OK -gt 0 ]; then
            echo "已取消 config 中的 /pnc/safety_guardian 注释"; CONFIG_MODIFIED=1
        else echo "警告: 取消 config safety_guardian 话题注释失败"; fi
    fi

    [ $DAG_MODIFIED -eq 0 ] && [ -f "$BACKUP_DAG" ] && { rm -f "$BACKUP_DAG"; echo "DAG 文件未实际修改，删除无效备份"; }
    [ $CONFIG_MODIFIED -eq 0 ] && [ -f "$BACKUP_CONFIG" ] && { rm -f "$BACKUP_CONFIG"; echo "配置文件未实际修改，删除无效备份"; }
fi

# ---------- 5. -d：planning debug 数据发布（simulator.conf） ----------
if [ $MODIFY_RVIZ_DEBUG -eq 1 ]; then
    if [ ! -f "$SIMULATOR_CONF" ]; then
        echo "警告: simulator.conf 文件不存在: $SIMULATOR_CONF，跳过修改"
    elif grep -qF -- '--enable_rviz_planning_debug=true' "$SIMULATOR_CONF"; then
        echo "simulator.conf 已经是目标状态 (debug=true)，无需修改"
    elif grep -qF -- '--enable_rviz_planning_debug=false' "$SIMULATOR_CONF"; then
        [ -f "$BACKUP_SIMULATOR" ] || { cp "$SIMULATOR_CONF" "$BACKUP_SIMULATOR"; echo "已备份 simulator.conf 至 $BACKUP_SIMULATOR"; }
        sed -i 's/--enable_rviz_planning_debug=false/--enable_rviz_planning_debug=true/' "$SIMULATOR_CONF"
        if grep -qF -- '--enable_rviz_planning_debug=true' "$SIMULATOR_CONF"; then
            echo "已设置 --enable_rviz_planning_debug=true"; SIMULATOR_MODIFIED=1
        else echo "警告: 修改 simulator.conf 失败"; rm -f "$BACKUP_SIMULATOR"; fi
    else
        echo "警告: simulator.conf 中未找到 --enable_rviz_planning_debug 配置项，跳过修改"
    fi
fi

# ---------- 6. --slave：设置板卡角色（IsMaster() / IsSlave()） ----------
set_board_role_in_dag "$BOARD_ROLE"

# ---------- 7. 确保网页数据源模块启用 ----------
ensure_bridge_in_dag

# ---------- 8. 启动前清理残留进程 / 共享内存 ----------
echo "检查并清理残留进程..."
pkill -x pavaro 2>/dev/null
pkill -9 -f "data_recorder_master" 2>/dev/null
pkill -9 -f "data_recorder_slave" 2>/dev/null
sleep 1
if pgrep -x pavaro >/dev/null 2>&1; then
    echo "警告: 仍有残留的 pavaro 进程，强制终止..."
    pkill -9 -x pavaro 2>/dev/null; sleep 1
fi
clean_stale_shm

# ---------- 9. 启动 pavaro（回放） ----------
echo ""
echo "==================================================================="
echo "  网页可视化已就绪，请在浏览器打开："
echo "      http://127.0.0.1:${WEB_PORT}/"
echo "  网页会自动连接数据源 WebSocket： ws://127.0.0.1:${WS_PORT}"
echo "  （若显示未连接：开始回放后刷新页面，或在数据源中确认地址）"
echo "-------------------------------------------------------------------"
echo "  交互菜单可正常使用 (i/f/b/r/l/o/q)。"
echo "  若按 q 后卡住无响应，按 Ctrl+C 即可强制停止并自动清理/还原配置。"
echo "==================================================================="
if [ $USE_GDB -eq 1 ]; then
    EXEC_CMD="gdb -ex 'handle SIGPIPE nostop noprint pass' -ex run --args ./output/acu-linux-x86_64/debug/pnc/bin/pavaro -c dag/test_planning.dag"
    echo "=== GDB 调试模式 ==="
    echo "提示：gdb 启动后会自动忽略 SIGPIPE 并 run，崩溃后输入 bt full 查看堆栈。"
fi

if [ "$BOARD_ROLE" = "BOARD_ROLE_SLAVE" ]; then
    echo "板卡角色: 从板 (IsSlave()=true)"
else
    echo "板卡角色: 主板 (IsMaster()=true)，如需回放从板 bag 请加 --slave"
fi
echo "启动 pavaro: $EXEC_CMD"

# 用「后台任务 + wait」启动，确保 SIGINT 能被 trap 立即响应（pavaro 死锁时也能 Ctrl+C 退出）。
$EXEC_CMD <&0 &
PAVARO_PID=$!
wait "$PAVARO_PID"
EXIT_CODE=$?

# ---------- 10. 退出清理 ----------
# 还原所有被修改的配置（正常/异常退出都还原，与 logsim.sh -b/-p 语义保持一致的稳妥做法）
if [ $EXIT_CODE -ne 0 ]; then
    echo "检测到 pavaro 异常退出 (exit code: $EXIT_CODE)，正在还原配置..."
fi
if [ $CONFIG_MODIFIED -eq 1 ] && [ -f "$BACKUP_CONFIG" ]; then
    cp "$BACKUP_CONFIG" "$CONFIG_FILE"; rm -f "$BACKUP_CONFIG"; echo "配置文件已还原"
fi
if [ $DAG_MODIFIED -eq 1 ] && [ -f "$BACKUP_DAG" ]; then
    cp "$BACKUP_DAG" "$DAG_FILE"; rm -f "$BACKUP_DAG"; echo "DAG 文件已还原"
fi
if [ $MESSAGE_MODIFIED -eq 1 ] && [ -f "$BACKUP_MESSAGE" ]; then
    cp "$BACKUP_MESSAGE" "$MESSAGE_CONFIG"; rm -f "$BACKUP_MESSAGE"; echo "Message config 已还原"
fi
if [ $SIMULATOR_MODIFIED -eq 1 ] && [ -f "$BACKUP_SIMULATOR" ]; then
    cp "$BACKUP_SIMULATOR" "$SIMULATOR_CONF"; rm -f "$BACKUP_SIMULATOR"; echo "simulator.conf 已还原"
fi

# 清理 data_recorder 子进程与共享内存
pkill -9 -f "data_recorder_master" 2>/dev/null
pkill -9 -f "data_recorder_slave" 2>/dev/null
clean_stale_shm

# nginx：默认保留运行（下次可直接刷新页面）；仅 --stop-nginx-on-exit 时停止
if [ $MANAGE_NGINX -eq 1 ]; then
    if [ $STOP_NGINX_ON_EXIT -eq 1 ]; then
        stop_nginx
    else
        echo "注意：nginx 仍在运行（http://127.0.0.1:${WEB_PORT}/），如需停止请加 --stop-nginx-on-exit 或手动 'sudo nginx -s quit'。"
    fi
fi

restore_terminal
exit $EXIT_CODE
