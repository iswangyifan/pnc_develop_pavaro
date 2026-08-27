#!/bin/bash

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_dir=$(cd "${script_dir}/.." && pwd)

logsim_debug_jsonl_file="${repo_dir}/output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl"
core_debug_jsonl_file="${repo_dir}/output/acu-linux-x86_64/debug/pnc/log/safety_guardian_debug_frame.jsonl"
input_file=""
csv_prefix=""

function usage() {
  echo "Usage:"
  echo "  bash script/safety_guardian_analyze.sh [options]"
  echo ""
  echo "Options:"
  echo "  --input, -i FILE      SafetyGuardian debug_frame JSONL file."
  echo "                        Default: prefer output/.../pnc/log/safety_guardian_logsim_debug_frame.jsonl,"
  echo "                        fallback to output/.../pnc/log/safety_guardian_debug_frame.jsonl"
  echo "  --csv-prefix PREFIX   Also write CSV tables with this prefix."
  echo "                        Example: tmp/safety_guardian_stats/bag_001"
  echo "  -h, --help            Show this help."
  echo ""
  echo "Examples:"
  echo "  bash script/safety_guardian_analyze.sh"
  echo "  bash script/safety_guardian_analyze.sh -i output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl"
  echo "  bash script/safety_guardian_analyze.sh --csv-prefix tmp/safety_guardian_stats/latest"
}

while [ $# -gt 0 ]; do
  case $1 in
    --input|-i)
      input_file=$2
      echo "input file is ${2}"
      shift 2
      ;;
    --csv-prefix)
      csv_prefix=$2
      echo "csv prefix is ${2}"
      shift 2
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

if [ "${input_file}" == "" ]; then
  if [ -f "${logsim_debug_jsonl_file}" ]; then
    input_file="${logsim_debug_jsonl_file}"
  else
    input_file="${core_debug_jsonl_file}"
  fi
fi

if [ ! -f "${input_file}" ]; then
  echo "${input_file} no such file !"
  echo "Please run safety_guardian_logsim.sh or tools/tests/safety_guardian_replay.sh first."
  exit 1
fi

cmd=(python3 "${repo_dir}/modules/safety_guardian/tools/analyze_debug_jsonl.py" "--input" "${input_file}")
if [ "${csv_prefix}" != "" ]; then
  cmd+=("--csv-prefix" "${csv_prefix}")
fi

"${cmd[@]}"
