/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/common/control_gflags.h"

namespace deepway {
namespace control {
DEFINE_double(control_period, 0.02, "control period, s");
DEFINE_string(scenario_lane_follow_config_file,
              "/deepway/src/pnc/configs/control/scenarios/"
              "lane_follow_scenario_config.pb.txt",
              "The lane_follow scenario configuration file");

DEFINE_string(scenario_algin_config_file,
              "/deepway/src/pnc/configs/control/scenarios/algin_config.pb.txt",
              "The algin scenario configuration file");

DEFINE_bool(control_test_by_pseudo_trajectory, false,
            "control test by generated trajectory");

DEFINE_bool(real_vehicle_control_interface_test, false,
            "real_vehicle_control_interface_test");

}  // namespace control
}  // namespace deepway