/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

DEFINE_double(planning_loop_rate, 10, "planning module loop rate, hz");

// scenario config file
DEFINE_string(scenario_lane_follow_config_file, 
    "configs/planning/scenarios/lane_follow_scenario_config.pb.txt", "lane follow scenario config file.");

// lane decider default config file
DEFINE_string(lane_decider_default_config_file,
    "configs/planning/lane_decider_default_config_file.pb.txt", "lane follow scenario config file.");

DEFINE_double(longitudinal_acceleration_lower_bound, -4.5,
              "The lowest longitudinal acceleration allowed.");
DEFINE_double(longitudinal_acceleration_upper_bound, 4.0,
              "The highest longitudinal acceleration allowed.");

DEFINE_double(speed_lon_decision_horizon, 200.0,
              "Longitudinal horizon for speed decision making (meter)");
} // namespace planning
} // namesapce deepway
