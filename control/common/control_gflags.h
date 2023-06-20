/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_CONTROL_GFLAGS_H_
#define CONTROL_COMMON_CONTROL_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace control {
DECLARE_double(control_loop_rate);
DECLARE_string(control_scenario_lane_follow_config_file);
DECLARE_string(control_scenario_algin_config_file);

DECLARE_bool(query_forward_time_point_only);

DECLARE_bool(enable_gain_scheduler);

DECLARE_bool(enable_ebs_brake);

DECLARE_bool(enable_digital_filter_brake);
DECLARE_bool(enable_digital_filter_acceleration);
DECLARE_bool(enable_digital_filter_wheel_torque);
DECLARE_bool(enable_digital_filter_pitch_angle);

DECLARE_bool(enable_mean_filter_vehicle_mass);
DECLARE_bool(enable_acceleration_preview);

DECLARE_bool(enable_leadlag_controller);
DECLARE_bool(enable_Steer_angle_digital_filter);


}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_