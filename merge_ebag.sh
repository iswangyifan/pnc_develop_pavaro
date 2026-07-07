#!/usr/bin/env bash

# 脚本：merge_ebag.sh
# 功能：自动加载环境，将指定文件夹内所有 .ebag 文件按文件名排序合并为 merged.ebag
# 用法：./merge_ebag.sh -b <文件夹路径>

set -euo pipefail

# 默认值
BAG_DIR=""

# 显示帮助信息
usage() {
    cat <<EOF
用法: $0 -b <文件夹路径>

选项:
  -b    包含 .ebag 文件的文件夹路径（必填）
  -h    显示本帮助信息

示例:
  $0 -b bag/3382/L4-14463
  $0 -b /workspace/bag/3382/L4-14463
EOF
    exit 1
}

# 解析命令行参数
while getopts "b:h" opt; do
    case $opt in
        b)
            BAG_DIR="$OPTARG"
            ;;
        h)
            usage
            ;;
        *)
            usage
            ;;
    esac
done

# 检查 -b 参数
if [ -z "$BAG_DIR" ]; then
    echo "错误：必须使用 -b 指定文件夹路径"
    usage
fi

# 检查文件夹是否存在
if [ ! -d "$BAG_DIR" ]; then
    echo "错误：文件夹 '$BAG_DIR' 不存在"
    exit 1
fi

# 自动加载 bagmerge 所需的环境（假设当前工作目录为 /workspace 或包含 output 的目录）
SETUP_SCRIPT="output/acu-linux-x86_64/debug/pnc/setup.bash"
if [ -f "$SETUP_SCRIPT" ]; then
    echo "正在加载环境: source $SETUP_SCRIPT"
    set +u  # 临时允许未定义变量，避免 setup.bash 中引用未定义变量导致脚本退出
    # shellcheck source=/dev/null
    source "$SETUP_SCRIPT"
    set -u  # 恢复未定义变量检查
else
    echo "错误：未找到 $SETUP_SCRIPT，请确保脚本在包含 output 目录的路径下执行（例如 /workspace）"
    exit 1
fi

# 再次确认 bagmerge 命令是否可用
if ! command -v bagmerge &> /dev/null; then
    echo "错误：加载环境后仍找不到 bagmerge 命令，请检查 setup.bash 是否正确"
    exit 1
fi

# 进入目标文件夹（将路径转换为绝对路径，避免 cd 相对路径的问题）
cd "$BAG_DIR"

# 获取所有 .ebag 文件（按文件名排序）
shopt -s nullglob
ebag_files=( *.ebag )
shopt -u nullglob

if [ ${#ebag_files[@]} -eq 0 ]; then
    echo "错误：文件夹内没有找到 .ebag 文件"
    exit 1
elif [ ${#ebag_files[@]} -eq 1 ]; then
    echo "警告：只有一个 .ebag 文件，无需合并，直接复制为 merged.ebag"
    cp "${ebag_files[0]}" merged.ebag
    exit 0
fi

echo "找到 ${#ebag_files[@]} 个 .ebag 文件，准备合并..."
for f in "${ebag_files[@]}"; do
    echo "  - $f"
done

# 执行合并
# bagmerge "${ebag_files[@]}" merged.ebag

ulimit -v 5485760
ionice -c 3 nice -n 19 bagmerge "${ebag_files[@]}" merged.ebag

echo "合并完成！输出文件：$(realpath merged.ebag)"