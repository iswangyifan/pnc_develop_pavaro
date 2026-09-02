#!/bin/bash

set -e

export DEEPWAY_LOG_SERVERITY=DEBUG

guardian_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
modules_dir=$(cd "${guardian_root}/.." && pwd)
workspace_dir=$(cd "${modules_dir}/.." && pwd)

input_csv="${guardian_root}/tools/examples/offline_replay_sample.csv"
config_file="${modules_dir}/configs/safety_guardian/safety_guardian.conf"
replay_bin="/tmp/safety_guardian_replay"
output_file=""
debug_jsonl_file="${workspace_dir}/output/acu-linux-x86_64/debug/pnc/log/safety_guardian_debug_frame.jsonl"
planning_horizon_m="80"
planning_step_m="2"
skip_build=false
build_only=false
write_debug_jsonl=true

function usage() {
  echo "Usage:"
  echo "  bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh [options]"
  echo ""
  echo "Options:"
  echo "  --input, -i CSV              Replay CSV path."
  echo "                               Default: tools/examples/offline_replay_sample.csv"
  echo "  --config, -c FILE            SafetyGuardian config path."
  echo "                               Default: modules/configs/safety_guardian/safety_guardian.conf"
  echo "  --output, -o FILE            Save replay output to file while printing to terminal."
  echo "  --debug-jsonl FILE           Save visualization debug frames."
  echo "                               Default: output/acu-linux-x86_64/debug/pnc/log/safety_guardian_debug_frame.jsonl"
  echo "  --no-debug-jsonl             Do not write visualization debug frames."
  echo "  --bin FILE                   Replay binary path. Default: /tmp/safety_guardian_replay"
  echo "  --planning-horizon-m VALUE   Generated straight planning horizon. Default: 80."
  echo "  --planning-step-m VALUE      Generated straight planning point step. Default: 2."
  echo "  --skip-build                 Run existing replay binary without rebuilding."
  echo "  --build-only                 Build replay binary and exit."
  echo "  -h, --help                   Show this help."
  echo ""
  echo "Examples:"
  echo "  bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh"
  echo "  bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh -i /tmp/case.csv -o /tmp/out.csv"
  echo "  bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh --debug-jsonl /tmp/debug_frame.jsonl"
}

while [ $# -gt 0 ]; do
  case $1 in
    --input|-i)
      input_csv=$2
      echo "input csv is ${2}"
      shift 2
      ;;
    --config|-c)
      config_file=$2
      echo "config file is ${2}"
      shift 2
      ;;
    --output|-o)
      output_file=$2
      echo "output file is ${2}"
      shift 2
      ;;
    --debug-jsonl)
      debug_jsonl_file=$2
      write_debug_jsonl=true
      echo "debug jsonl file is ${2}"
      shift 2
      ;;
    --no-debug-jsonl)
      write_debug_jsonl=false
      shift 1
      ;;
    --bin)
      replay_bin=$2
      echo "replay bin is ${2}"
      shift 2
      ;;
    --planning-horizon-m)
      planning_horizon_m=$2
      echo "planning horizon is ${2}"
      shift 2
      ;;
    --planning-step-m)
      planning_step_m=$2
      echo "planning step is ${2}"
      shift 2
      ;;
    --skip-build)
      skip_build=true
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

if [ ! -f "${input_csv}" ]; then
  echo "${input_csv} no such file !"
  exit 1
fi

if [ ! -f "${config_file}" ]; then
  echo "${config_file} no such file !"
  exit 1
fi

function build_replay() {
  echo "Building safety_guardian_replay..."
  g++ -std=c++14 -I"${guardian_root}" \
    "${guardian_root}/tools/offline_replay.cc" \
    "${guardian_root}/common/debug/debug_frame_jsonl_writer.cc" \
    "${guardian_root}/common/permission/control_permission.cc" \
    "${guardian_root}/common/frame/frame.cc" \
    "${guardian_root}/common/geometry/collision_query_engine.cc" \
    "${guardian_root}/common/risk/risk_ordering.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_dynamics.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_tracker.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_lane.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_path.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_scene.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_search.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_option.cc" \
    "${guardian_root}/tasks/action/lateral_escape/lateral_escape_selector.cc" \
    "${guardian_root}/common/config/safety_guardian_config_loader.cc" \
    "${guardian_root}/common/foundation/safety_internal.cc" \
    "${guardian_root}/tasks/task.cc" \
    "${guardian_root}/tasks/stages/stage_pipeline.cc" \
    "${guardian_root}/tasks/stages/context_build_task.cc" \
    "${guardian_root}/tasks/stages/risk_assessment_task.cc" \
    "${guardian_root}/tasks/stages/response_action_task.cc" \
    "${guardian_root}/tasks/builders/world_model_task.cc" \
    "${guardian_root}/tasks/builders/primary_driver_model_task.cc" \
    "${guardian_root}/tasks/builders/freespace/free_space_task.cc" \
    "${guardian_root}/tasks/builders/ego_safety_envelope_task.cc" \
    "${guardian_root}/tasks/builders/ego_capability_limits_task.cc" \
    "${guardian_root}/tasks/builders/processing/occ_process_task.cc" \
    "${guardian_root}/tasks/builders/processing/prediction_obstacle_process_task.cc" \
    "${guardian_root}/tasks/risk/health/input_health_task.cc" \
    "${guardian_root}/common/safety_codriver/min_alarm_hold.cc" \
    "${guardian_root}/tasks/risk/planning/planner_sway_check.cc" \
    "${guardian_root}/tasks/risk/planning/planner_crosslane_check.cc" \
    "${guardian_root}/tasks/risk/planning/planner_road_departure_check.cc" \
    "${guardian_root}/tasks/risk/planning/planning_risk_task.cc" \
    "${guardian_root}/tasks/risk/planning/planning_monitor_task.cc" \
    "${guardian_root}/tasks/risk/planning/planning_trajectory_sanity_task.cc" \
    "${guardian_root}/tasks/risk/dynamics/slippery_road_check.cc" \
    "${guardian_root}/tasks/risk/dynamics/vehicle_rollover_check.cc" \
    "${guardian_root}/tasks/risk/dynamics/vehicle_drifting_check.cc" \
    "${guardian_root}/tasks/risk/dynamics/insufficient_braking_check.cc" \
    "${guardian_root}/tasks/risk/dynamics/dynamics_monitor_task.cc" \
    "${guardian_root}/tasks/risk/collision/collision_risk_task.cc" \
    "${guardian_root}/tasks/risk/collision/prediction_obstacle_collision_task.cc" \
    "${guardian_root}/tasks/risk/collision/occ_collision_task.cc" \
    "${guardian_root}/tasks/risk/platoon/platoon_safety_task.cc" \
    "${guardian_root}/common/risk/risk_ledger.cc" \
    "${guardian_root}/tasks/action/search_space_task.cc" \
    "${guardian_root}/tasks/action/trajectory_search_task.cc" \
    "${guardian_root}/tasks/action/trajectory_tracking_task.cc" \
    "${guardian_root}/tasks/task_factory.cc" \
    "${guardian_root}/diagnosis/safety_diagnosis.cc" \
    "${guardian_root}/safety_guardian.cc" \
    -o "${replay_bin}"
}

if [ "${skip_build}" != true ]; then
  build_replay
fi

if [ "${build_only}" == true ]; then
  echo "Build done: ${replay_bin}"
  exit 0
fi

if [ ! -x "${replay_bin}" ]; then
  echo "${replay_bin} is not executable. Please rebuild or remove --skip-build."
  exit 1
fi

echo "Running safety_guardian replay..."
echo "  input:  ${input_csv}"
echo "  config: ${config_file}"
echo "  bin:    ${replay_bin}"
if [ "${write_debug_jsonl}" == true ]; then
  echo "  debug:  ${debug_jsonl_file}"
fi

run_cmd=("${replay_bin}"
  "--input" "${input_csv}"
  "--config" "${config_file}"
  "--planning_horizon_m" "${planning_horizon_m}"
  "--planning_step_m" "${planning_step_m}")

if [ "${write_debug_jsonl}" == true ]; then
  mkdir -p "$(dirname "${debug_jsonl_file}")"
  run_cmd+=("--debug_jsonl" "${debug_jsonl_file}")
fi

if [ "${output_file}" != "" ]; then
  "${run_cmd[@]}" | tee "${output_file}"
else
  "${run_cmd[@]}"
fi

if [ "${write_debug_jsonl}" == true ]; then
  echo "SafetyGuardian debug frames written to ${debug_jsonl_file}"
fi
