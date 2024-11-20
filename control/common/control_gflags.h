/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_CONTROL_GFLAGS_H_
#define CONTROL_COMMON_CONTROL_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace control {
DECLARE_double(control_period);
DECLARE_string(control_scenario_lane_follow_config_file);
DECLARE_string(scenario_algin_config_file);

DECLARE_bool(enable_control_test);
DECLARE_bool(enable_simulation_mode);

DECLARE_double(ctrl_critical_acc_for_negative_torque);
DECLARE_uint32(ctrl_counter_threshold_before_using_ebs);
DECLARE_uint32(ctrl_counter_threshold_for_keeping_negative_torque);

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_