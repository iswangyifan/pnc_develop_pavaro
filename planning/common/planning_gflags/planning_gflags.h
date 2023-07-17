/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_
#define PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace planning {
DECLARE_double(planning_loop_rate);

// scenario config file
DECLARE_string(scenario_lane_follow_config_file);

// lane decider default config file
DECLARE_string(lane_decider_default_config_file);

// replan
DECLARE_bool(enable_trajectory_stitcher);
DECLARE_double(replan_longitudinal_distance_threshold);
DECLARE_double(replan_lateral_distance_threshold);
DECLARE_uint64(trajectory_stitching_preserved_length);
DECLARE_double(speed_lon_decision_horizon);

// parameters for trajectory planning
DECLARE_double(default_cruise_speed);
DECLARE_double(trajectory_time_length);
DECLARE_double(trajectory_time_min_interval);
DECLARE_double(trajectory_time_max_interval);
DECLARE_double(trajectory_time_high_density_period);

// parameters for trajectory sanity check
DECLARE_double(speed_lower_bound);
DECLARE_double(speed_upper_bound);

DECLARE_double(longitudinal_acceleration_lower_bound);
DECLARE_double(longitudinal_acceleration_upper_bound);
DECLARE_double(comfortable_longitudinal_acceleration_lower_bound);
DECLARE_double(comfortable_longitudinal_acceleration_upper_bound);
DECLARE_double(longitudinal_acceleration_upper_bound);

DECLARE_double(lateral_acceleration_bound);

DECLARE_double(longitudinal_jerk_lower_bound);
DECLARE_double(longitudinal_jerk_upper_bound);
DECLARE_double(comfortable_longitudinal_jerk_lower_bound);
DECLARE_double(comfortable_longitudinal_jerk_upper_bound);
DECLARE_double(lateral_jerk_bound);

DECLARE_double(kappa_bound);

// parameters for path optimization
DECLARE_bool(enable_gradually_discretization);
DECLARE_double(gradually_discretization_splice);
DECLARE_double(tractor_heading_error_bound);
DECLARE_double(trailer_heading_error_bound);

DECLARE_double(virtual_stop_wall_length);
DECLARE_double(static_obstacle_speed_threshold);

DECLARE_double(obstacle_lat_buffer);

DECLARE_double(obstacle_lon_start_buffer);

DECLARE_double(obstacle_lon_end_buffer);
DECLARE_double(max_centripetal_acceleration);

DECLARE_double(fallback_total_time);
DECLARE_double(fallback_time_unit);
DECLARE_double(location_msg_delay_threshold);
DECLARE_double(chassis_msg_delay_threshold);
DECLARE_double(em_lanes_msg_delay_threshold);
DECLARE_double(prediction_msg_delay_threshold);
DECLARE_double(trailer_msg_delay_threshold);
DECLARE_double(fallback_reference_line_cost);
} // namespace planning
} // namesapce deepway

#endif // PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_
