#!/bin/bash

set -e

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_dir=$(cd "${script_dir}/.." && pwd)
web_dir="${repo_dir}/modules/safety_guardian/tools/visualizer/web"
port="5173"
skip_install=false
build_only=false

function usage() {
  echo "Usage:"
  echo "  bash script/safety_guardian_visualizer.sh [options]"
  echo ""
  echo "The visualizer reads output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl directly."
  echo "If the file does not exist, it displays an empty timeline."
  echo ""
  echo "Options:"
  echo "  --port PORT            Dev server port. Default: 5173"
  echo "  --skip-install         Do not run npm install when node_modules is missing."
  echo "  --build-only           Build static visualizer and exit."
  echo "  -h, --help             Show this help."
}

while [ $# -gt 0 ]; do
  case $1 in
    --port)
      port=$2
      echo "port is ${2}"
      shift 2
      ;;
    --skip-install)
      skip_install=true
      shift 1
      ;;
    --build-only)
      build_only=true
      shift 1
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "unknown option: $1"
      usage
      exit 1
      ;;
  esac
done

if [ ! -d "${web_dir}" ]; then
  echo "${web_dir} no such directory !"
  exit 1
fi

if ! command -v npm >/dev/null 2>&1; then
  echo "ERROR: npm not found."
  exit 1
fi

node_major_version=$(node -v 2>/dev/null | sed "s/^v//" | cut -d. -f1)
if [ "${node_major_version}" != "" ] && [ "${node_major_version}" -lt 18 ]; then
  echo "ERROR: Node.js version is too old: $(node -v)"
  echo "SafetyGuardian visualizer needs Node.js 18+."
  exit 1
fi

cd "${web_dir}"

if [ ! -d node_modules ] && [ "${skip_install}" != true ]; then
  echo "Installing visualizer dependencies..."
  npm install
fi

if [ "${build_only}" == true ]; then
  npm run build
  echo "Build done: ${web_dir}/dist"
  exit 0
fi

echo "Starting SafetyGuardian visualizer..."
echo "  log: ${repo_dir}/output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl"
echo "  local only: http://127.0.0.1:${port}"
npm run dev -- --host 127.0.0.1 --port "${port}"
