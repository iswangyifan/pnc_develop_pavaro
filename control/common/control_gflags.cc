/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/common/control_gflags.h"

namespace deepway {
namespace control {
DEFINE_double(control_loop_rate, 10, "planning module loop rate, hz");
DEFINE_string(control_scenario_lane_follow_config_file,
              "/deepway/src/pnc/configs/control/scenarios/"
              "control_lane_follow_scenario_config.pb.txt",
              "The lane_follow scenario configuration file");

DEFINE_string(control_scenario_algin_config_file,
              "/deepway/src/pnc/configs/control/scenarios/algin_config.pb.txt",
              "The algin scenario configuration file");
DEFINE_string(mpc_optimizer_default_config_file,
              "configs/control/mpc_optimizer_default_config.pb.txt",
              "The task configuration file");
}  // namespace control
}  // namespace deepway