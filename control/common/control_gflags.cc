/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/control_gflags.h"

namespace deepway {
namespace control {
DEFINE_double(control_period, 0.02, "control period, s");
DEFINE_string(control_scenario_lane_follow_config_file,
              "/deepway/src/pnc/configs/control/scenarios/"
              "lane_follow_scenario_config.pb.txt",
              "The lane_follow scenario configuration file");

DEFINE_string(scenario_algin_config_file,
              "/deepway/src/pnc/configs/control/scenarios/algin_config.pb.txt",
              "The algin scenario configuration file");

DEFINE_bool(enable_control_test, false, "enable control module test mode");

DEFINE_bool(enable_simulation_mode, false, "enable enable_simulation_mode");



}  // namespace control
}  // namespace deepway