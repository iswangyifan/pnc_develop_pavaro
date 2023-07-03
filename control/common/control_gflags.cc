/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/common/control_gflags.h"

namespace deepway {
namespace control {
DEFINE_double(control_period, 0.02, "control period, s");
DEFINE_string(control_scenario_lane_follow_config_file,
              "/deepway/src/pnc/configs/control/scenarios/"
              "control_lane_follow_scenario_config.pb.txt",
              "The lane_follow scenario configuration file");

DEFINE_string(control_scenario_algin_config_file,
              "/deepway/src/pnc/configs/control/scenarios/algin_config.pb.txt",
              "The algin scenario configuration file");
DEFINE_bool(query_forward_time_point_only, false,
            "only use the trajectory point in future");

}  // namespace control
}  // namespace deepway