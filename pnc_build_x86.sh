#!/bin/bash

FILE="/workspace/version.json"
BACKUP="${FILE}.bak"

# 检查文件是否存在
if [ ! -f "$FILE" ]; then
    echo "错误: 找不到 $FILE"
    exit 1
fi

# 备份原文件
cp "$FILE" "$BACKUP"
echo "已备份 $FILE 到 $BACKUP"

# 定义恢复函数
restore() {
    if [ -f "$BACKUP" ]; then
        mv "$BACKUP" "$FILE"
        echo "已恢复 $FILE"
    fi
}

# 捕获脚本退出
trap restore EXIT

# 执行替换：将 "skip_thirdparty": "true" 改为 "skip_thirdparty": "false"
sed -i 's/"skip_thirdparty"[[:space:]]*:[[:space:]]*"true"/"skip_thirdparty": "false"/g' "$FILE"
echo "已将 $FILE 中的 'skip_thirdparty': 'true' 改为 'false'"

# 运行构建命令
echo "正在运行: ./build.sh -qpa"
./build.sh -qpa
build_exit=$?

if [ $build_exit -ne 0 ]; then
    echo "警告: ./build.sh -qpa 执行失败，退出码 $build_exit"
else
    echo "./build.sh -qpa 执行成功"
fi

# 脚本结束，trap 会自动恢复