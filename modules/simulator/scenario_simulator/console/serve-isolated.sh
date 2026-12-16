#!/usr/bin/env bash
# 复用原生独立任务服务，显式指定本机镜像，避免按 worktree 名猜开发容器。
set -eu
cd "$(dirname "$0")"
repo=$(cd ../../../.. && pwd -P)
export SIM_CONSOLE_PORT="${SIM_CONSOLE_PORT:-18290}"
if [[ $SIM_CONSOLE_PORT == 18190 ]]; then
  echo "请使用隔离端口，保留基线 18190" >&2
  exit 1
fi
: "${SIM_CASE_IMAGE:?请通过 SIM_CASE_IMAGE 指定已安装的 PNC x86 开发镜像}"
if [[ -z "${SIM_COMPARE_ROOT:-}" ]]; then
  compare_root="$(cd "$repo/../.." && pwd -P)/code/compare"
  if [[ -f "$compare_root/ebag_tool/ebag_reader.py" ]]; then
    export SIM_COMPARE_ROOT="$compare_root"
  fi
fi
export SIM_CASE_RESULTS="${SIM_CASE_RESULTS:-$repo/outputs/pnc_isolated_runs_$SIM_CONSOLE_PORT}"
exec node serve.mjs
