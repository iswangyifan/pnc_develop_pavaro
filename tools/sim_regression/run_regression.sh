#!/bin/bash
# 场景仿真回归测试。宿主机执行，实际在 x86_dev_pnc_container 里跑。
#
#   ./run_regression.sh                    # P0，每次改完跑这个（约 12 分钟）
#   ./run_regression.sh --tier P1          # 全量，提交前跑（约 30 分钟）
#   ./run_regression.sh --case cut_in -v   # 单个用例，带仿真输出
#   ./run_regression.sh --list             # 列出所有用例
#   ./run_regression.sh --tier P1 --save-baseline   # 更新基线
#
#   ./run_regression.sh --watch cut_in     # 单条用例跑完不关仿真，开着网页看
#   ./run_regression.sh --stop             # 停掉 --watch 留下的仿真
#
# 注意：仿真是墙钟驱动的，机器负载会影响结果。跑测试时别同时编译或跑别的仿真。

set -e
CONTAINER=x86_dev_pnc_container
WORKDIR=/workspace/tools/sim_regression

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "容器 $CONTAINER 没在跑，先执行 bash dev_into_x86.sh" >&2
    exit 1
fi

# 括号写法防自匹配：pkill -f 的模式若出现在自己的命令行里会把自己杀掉
if [ "$1" = "--stop" ]; then
    exec docker exec -u developer "$CONTAINER" bash -lc \
        'pkill -9 -f "[w]atch_case.py" || true; pkill -9 -x pavaro || true; echo 已停'
fi

if [ "$1" = "--watch" ]; then
    [ -n "$2" ] || { echo "用法：$0 --watch <用例名>" >&2; exit 1; }
    exec docker exec -u developer "$CONTAINER" bash -lc \
        "cd $WORKDIR && python3 -u watch_case.py $(printf '%q' "$2")"
fi

ARGS=("$@")
[ ${#ARGS[@]} -eq 0 ] && ARGS=(--tier P0)
exec docker exec -u developer "$CONTAINER" bash -lc \
    "cd $WORKDIR && python3 -u runner.py $(printf '%q ' "${ARGS[@]}")"
