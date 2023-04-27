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
DECLARE_string(mpc_optimizer_default_config_file);

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_