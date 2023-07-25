/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/planning_gflags/planning_gflags.h"

#include <cmath>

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


DEFINE_double(speed_lon_decision_horizon, 200.0,
              "Longitudinal horizon for speed decision making (meter)");

DEFINE_double(default_cruise_speed, 5.0, "default cruise speed");
DEFINE_double(trajectory_time_length, 8.0, "Trajectory time length");
DEFINE_double(
    trajectory_time_min_interval, 0.02,
    "(seconds) Trajectory time interval when publish. The is the min value.");
DEFINE_double(
    trajectory_time_max_interval, 0.1,
    "(seconds) Trajectory time interval when publish. The is the max value.");
DEFINE_double(
    trajectory_time_high_density_period, 1.0,
    "(seconds) Keep high density in the next this amount of seconds. ");

DEFINE_double(speed_lower_bound, -0.1, "The lowest speed allowed.");
DEFINE_double(speed_upper_bound, 40.0, "The highest speed allowed.");

DEFINE_double(longitudinal_acceleration_lower_bound, -6.0,
              "The lowest longitudinal acceleration allowed.");
DEFINE_double(longitudinal_acceleration_upper_bound, 4.0,
              "The highest longitudinal acceleration allowed.");
DEFINE_double(comfortable_longitudinal_acceleration_lower_bound, -3.0,
              "The comfortable longitudinal acceleration.");
DEFINE_double(comfortable_longitudinal_acceleration_upper_bound, 2.0,
              "The comfortable longitudinal acceleration.");
DEFINE_double(lateral_acceleration_bound, 4.0,
              "Bound of lateral acceleration; symmetric for left and right");

DEFINE_double(longitudinal_jerk_lower_bound, -40.0,
              "The lower bound of longitudinal jerk.");
DEFINE_double(longitudinal_jerk_upper_bound, 20.0,
              "The upper bound of longitudinal jerk.");
DEFINE_double(comfortable_longitudinal_jerk_lower_bound, -20.0,
              "The comfortable bound of longitudinal jerk.");
DEFINE_double(comfortable_longitudinal_jerk_upper_bound, 10.0,
              "The comfortable bound of longitudinal jerk.");
DEFINE_double(lateral_jerk_bound, 4.0,
              "Bound of lateral jerk; symmetric for left and right");

DEFINE_double(kappa_bound, 0.1979, "The bound for trajectory curvature");

// parameters for path optimization
DEFINE_bool(enable_gradually_discretization, false, 
            "enable gradually discretization in path optimization");
DEFINE_double(gradually_discretization_splice, 50.0, 
            "gradually discretization splice distance");
DEFINE_double(tractor_heading_error_bound, M_PI_2, 
            "heading error between tractor and reference line");
DEFINE_double(trailer_heading_error_bound, M_PI_2,
            "heading error between trailer and tractor");

DEFINE_double(virtual_stop_wall_length, 0.5,"virtual_stop_wall_length");

DEFINE_double(max_centripetal_acceleration,20.0,"max_centripetal_acceleration");

DEFINE_double(static_obstacle_speed_threshold, 0.5,
              "The speed threshold to decide whether an obstacle is static "
              "or not.");
              
DEFINE_double(obstacle_lat_buffer, 0.4,
              "obstacle lateral buffer (meters) for deciding path boundaries");

DEFINE_double(obstacle_lon_start_buffer, 3.0,
              "obstacle longitudinal start buffer (meters) for deciding "
              "path boundaries");

DEFINE_double(obstacle_lon_end_buffer, 2.0,
              "obstacle longitudinal end buffer (meters) for deciding "
              "path boundaries");

DEFINE_double(fallback_total_time, 3.0, 
              "total time of the whole fallback event");

DEFINE_double(fallback_time_unit, 0.1, 
              "time difference bewteen each trajectory point in the whole fallback event");

DEFINE_double(location_msg_delay_threshold, 110,
              "location msg delay threshold");
DEFINE_double(chassis_msg_delay_threshold, 110, 
              "chassis msg delay threshold");
DEFINE_double(em_lanes_msg_delay_threshold, 500, 
             "em_lane msg delay threshold");
DEFINE_double(prediction_msg_delay_threshold, 200,
              "prediction msg delay threshold");
DEFINE_double(trailer_msg_delay_threshold, 200, 
              "trailer msg delay threshold");
DEFINE_double(fallback_reference_line_cost, 1000, "fallback reference line cost");
}  // namespace planning
} // namesapce deepway
