/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "support/control_test_env.h"

#include "common/control_gflags.h"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "pavaro/time/time.h"
#include "scenario_config.pb.h"

namespace deepway {
namespace control {
namespace test {

namespace sim_time = ::apollo::os::computing::time;

std::string ControlTestEnv::ConfigDir() { return CONTROL_TEST_CONFIG_DIR; }

std::string ControlTestEnv::ConfigPath(const std::string& relative) {
  return ConfigDir() + "/" + relative;
}

std::string ControlTestEnv::DataPath(const std::string& relative) {
  return std::string(CONTROL_TEST_DATA_DIR) + "/" + relative;
}

bool ControlTestEnv::DefaultTaskConfig(pnc::TaskType type,
                                       pnc::TaskConfig* config) {
  pnc::ScenarioConfig scenario_config;
  std::string path =
      ConfigPath("control/scenarios/lane_follow_scenario_config.pb.txt");
  if (!pnc::File::GetProtoConfig(path, &scenario_config)) {
    return false;
  }
  for (const auto& stage : scenario_config.stage_config()) {
    for (const auto& task : stage.task_config()) {
      if (task.task_type() == type) {
        config->CopyFrom(task);
        return true;
      }
    }
  }
  return false;
}

// Mirrors ControlNode flag loading.
bool ControlTestEnv::InitFlags() {
  // Load control_param_config.conf to discover paths.
  std::string param_conf_path =
      ConfigPath("common/control_param_config.conf");

  // Load gflags from control.conf.
  pnc::File::GetGflagConfig(ConfigPath("control/control.conf"));

  // Set scenario config file paths.
  FLAGS_control_scenario_lane_follow_config_file =
      ConfigPath("control/scenarios/lane_follow_scenario_config.pb.txt");

  // Set truck config file.
  FLAGS_truck_config_file = ConfigPath("common/truck_config.pb.txt");

  // Enable sim time so pnc::Time::Now* uses the sim clock.
  FLAGS_use_sim_time = true;
  sim_time::EnableSimClock(sim_time::SimTimeMode::PERIOD_SET);
  return true;
}

void ControlTestEnv::SetSimTime(double seconds) {
  SetSimTimeNs(static_cast<uint64_t>(seconds * 1e9));
}

void ControlTestEnv::SetSimTimeNs(uint64_t ns) { sim_time::SetSimTime(ns); }

double ControlTestEnv::SimTime() {
  return static_cast<double>(sim_time::NowNs()) * 1e-9;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
