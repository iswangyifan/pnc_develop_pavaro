#include "support/planning_test_env.h"

#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/planning_gflags/planning_gflags.h"
#include "pavaro/time/time.h"
#include "planning_config.pb.h"
#include "planning_param_config.pb.h"
#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"

namespace deepway {
namespace planning {
namespace test {

namespace sim_time = ::apollo::os::computing::time;

std::string PlanningTestEnv::ConfigDir() { return PLANNING_TEST_CONFIG_DIR; }

std::string PlanningTestEnv::ConfigPath(const std::string& relative) {
  return ConfigDir() + "/" + relative;
}

std::string PlanningTestEnv::DataPath(const std::string& relative) {
  return std::string(PLANNING_TEST_DATA_DIR) + "/" + relative;
}

std::string PlanningTestEnv::PlanningConfigPath() {
  pnc::PlanningParamConf conf;
  pnc::File::GetProtoConfig(ConfigPath("common/planning_param.conf"), &conf);
  return ConfigPath(conf.proto_config_file_path());
}

bool PlanningTestEnv::DefaultTaskConfig(pnc::TaskType type,
                                        pnc::TaskConfig* config) {
  PlanningConfig planning_config;
  if (!pnc::File::GetProtoConfig(PlanningConfigPath(), &planning_config)) {
    return false;
  }
  for (const auto& task : planning_config.default_task_config()) {
    if (task.task_type() == type) {
      config->CopyFrom(task);
      return true;
    }
  }
  return false;
}

// Mirrors PlanningNode::LoadYamlConfig + ResetFilePath.
bool PlanningTestEnv::InitFlags() {
  pnc::PlanningParamConf conf;
  if (!pnc::File::GetProtoConfig(ConfigPath("common/planning_param.conf"),
                                 &conf)) {
    return false;
  }
  pnc::File::GetGflagConfig(ConfigPath(conf.gflag_config_file_path()));
  FLAGS_scenario_lane_follow_config_file =
      ConfigPath(conf.scenario_lane_follow_config_file());
  FLAGS_scenario_ramp_config_file = ConfigPath(conf.scenario_ramp_config_file());
  FLAGS_scenario_platoon_config_file =
      ConfigPath(conf.scenario_platoon_config_file());
  FLAGS_scenario_emergency_pull_over_config_file =
      ConfigPath(conf.scenario_emergency_pull_over_config_file());
  FLAGS_scenario_emergency_stop_config_file =
      ConfigPath(conf.scenario_emergency_stop_config_file());
  FLAGS_scenario_vehicle_follow_config_file =
      ConfigPath(conf.scenario_vehicle_follow_config_file());
  FLAGS_scenario_adaptive_cruise_config_file =
      ConfigPath(conf.scenario_adaptive_cruise_config_file());
  FLAGS_scenario_integrated_cruise_config_file =
      ConfigPath(conf.scenario_integrated_cruise_config_file());
  FLAGS_scenario_interactive_config_file =
      ConfigPath(conf.scenario_interactive_config_file());
  FLAGS_scenario_platoon_toll_gate_config_file =
      ConfigPath(conf.scenario_platoon_toll_gate_config_file());
  FLAGS_lane_decider_default_config_file =
      ConfigPath(conf.lane_decider_default_config_file());
  FLAGS_pnc_map_config_file = ConfigPath(conf.pnc_map_config_file());
  FLAGS_pattern_autonomy_config_file =
      ConfigPath(conf.pattern_autonomy_config_file());
  FLAGS_pattern_platoon_config_file =
      ConfigPath(conf.pattern_platoon_config_file());
  FLAGS_pattern_fsm_config_file = ConfigPath(conf.pattern_fsm_config_file());
  FLAGS_truck_config_file = ConfigPath(conf.truck_config_file());
  FLAGS_occ_config_file = ConfigPath(conf.occ_config_file());

  FLAGS_use_sim_time = true;
  sim_time::EnableSimClock(sim_time::SimTimeMode::PERIOD_SET);
  return true;
}

void PlanningTestEnv::SetSimTime(double seconds) {
  SetSimTimeNs(static_cast<uint64_t>(seconds * 1e9));
}

void PlanningTestEnv::SetSimTimeNs(uint64_t ns) { sim_time::SetSimTime(ns); }

double PlanningTestEnv::SimTime() {
  return static_cast<double>(sim_time::NowNs()) * 1e-9;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
