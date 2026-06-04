/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_SAFETY_GFLAGS_H_
#define SAFETY_COMMON_SAFETY_GFLAGS_H_

#include "common/gflags/global_gflags.h"
#include "gflags/gflags.h"

namespace deepway {
namespace safety {

DECLARE_double(safety_loop_rate);
DECLARE_bool(ignore_obstacle_message_delay);
DECLARE_double(obstacle_msg_delay_threshold);
DECLARE_bool(test_condition_flg);
DECLARE_double(longitudinal_distance_buffer_for_test);
DECLARE_bool(allow_steering);
DECLARE_bool(locp_test);
DECLARE_double(intervention_direction_for_test);
DECLARE_bool(enable_safety_control_request);



}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_SAFETY_GFLAGS_H_
