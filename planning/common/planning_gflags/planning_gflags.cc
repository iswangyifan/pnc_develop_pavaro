/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

DEFINE_double(planning_loop_rate, 10, "planning module loop rate, hz");

// scenario config file
DEFINE_string(scenario_lane_follow_config_file, 
    "configs/planning/scenarios/lane_follow_scenario_config.pb.txt", 
    "lane follow scenario config file.");

// lane decider default config file
DEFINE_string(lane_decider_default_config_file,
    "configs/planning/lane_decider_default_config_file.pb.txt", 
    "lane follow scenario config file.");

DEFINE_bool(enable_trajectory_stitcher, true, "enable stitching trajectory.");
DEFINE_double(replan_longitudinal_distance_threshold, 2.0, 
    "The longitudinal distance threshold of replan.");
DEFINE_double(replan_lateral_distance_threshold, 0.5, 
    "The lateral distance threshold of replan.");
DEFINE_uint64(trajectory_stitching_preserved_length, 20,
              "preserved points number in trajectory stitching");

DEFINE_double(longitudinal_acceleration_lower_bound, -4.5,
              "The lowest longitudinal acceleration allowed.");
DEFINE_double(longitudinal_acceleration_upper_bound, 4.0,
              "The highest longitudinal acceleration allowed.");

DEFINE_double(speed_lon_decision_horizon, 200.0,
              "Longitudinal horizon for speed decision making (meter)");

DEFINE_double(
    trajectory_time_min_interval, 0.02,
    "(seconds) Trajectory time interval when publish. The is the min value.");
DEFINE_double(
    trajectory_time_max_interval, 0.1,
    "(seconds) Trajectory time interval when publish. The is the max value.");
DEFINE_double(
    trajectory_time_high_density_period, 1.0,
    "(seconds) Keep high density in the next this amount of seconds. ");
} // namespace planning
} // namesapce deepway
