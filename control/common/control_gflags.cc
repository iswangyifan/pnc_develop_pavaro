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
DEFINE_bool(query_forward_time_point_only, false,
            "only use the trajectory point in future");
DEFINE_bool(enable_gain_scheduler, false,
            "enable gain scheduler for higher vehicle speed");
DEFINE_bool(enable_ebs_brake, false, "enable ebs brake");

DEFINE_bool(enable_digital_filter_brake, false, "enable brake digital filter");
DEFINE_bool(enable_digital_filter_acceleration, false,
            "enable acceleration digital filter");
DEFINE_bool(enable_digital_filter_wheel_torque, false,
            "enable wheel torque digital filter");
DEFINE_bool(enable_digital_filter_pitch_angle, false,
            "enable pitch angle digital filter");
DEFINE_bool(enable_mean_filter_vehicle_mass, false,
            "enable vehicle mass mean filter");
DEFINE_bool(enable_acceleration_preview, true, "enable_acceleration_preview");
DEFINE_bool(enable_leadlag_controller, false, "enable_leadlag_controller");
DEFINE_bool(enable_Steer_angle_digital_filter, false,
            "enable_Steer_angle_digital_filter");
}  // namespace control
}  // namespace deepway