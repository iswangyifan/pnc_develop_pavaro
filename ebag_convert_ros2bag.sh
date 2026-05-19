#!/bin/bash
source ros2bag2ebag/output/acu-linux-x86_64/ros2_ebag_converter/setup.bash

# 解析参数：只支持 -b 后跟一个文件
input_file=""
if [[ "$1" == "-b" ]]; then
    shift
    if [[ $# -ge 1 ]]; then
        input_file="$1"
    else
        echo "错误：-b 选项后缺少文件参数"
        echo "用法：$0 -b 文件.ebag"
        exit 1
    fi
else
    echo "错误：请使用 -b 选项指定输入文件"
    echo "用法：$0 -b 文件.ebag"
    exit 1
fi

# 检查输入文件是否存在
if [[ ! -f "$input_file" ]]; then
    echo "错误：文件 '$input_file' 不存在"
    exit 1
fi

# 获取输入文件所在目录
input_dir=$(dirname "$input_file")
output_dir="$input_dir/ros2bag"

# 如果输出目录已存在，给出警告（ebag2ros2bag 会覆盖）
if [[ -d "$output_dir" ]]; then
    echo "警告：输出目录 '$output_dir' 已存在，将被覆盖"
fi

echo "正在转换：$input_file -> $output_dir"
ebag2ros2bag --input="$input_file" --output="$output_dir"

if [[ $? -eq 0 ]]; then
    echo "✓ 转换成功：$input_file"
else
    echo "✗ 转换失败：$input_file" >&2
    exit 1
fi