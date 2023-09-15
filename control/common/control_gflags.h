/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_CONTROL_GFLAGS_H_
#define CONTROL_COMMON_CONTROL_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace control {
DECLARE_double(control_period);
DECLARE_string(scenario_lane_follow_config_file);
DECLARE_string(scenario_algin_config_file);

DECLARE_bool(control_test_by_pseudo_trajectory);
DECLARE_bool(real_vehicle_control_interface_test);

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_