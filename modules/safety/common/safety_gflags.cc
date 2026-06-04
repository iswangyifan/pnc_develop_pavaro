/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/safety_gflags.h"

namespace deepway {
namespace safety {

DEFINE_double(safety_loop_rate, 10, "safety module loop rate, hz");
DEFINE_bool(ignore_obstacle_message_delay, true,
            "ignore obstacle message delay.");
DEFINE_double(obstacle_msg_delay_threshold, 0.2,
              "obstacle msg delay threshold, unit: s.");
DEFINE_bool(test_condition_flg, false, "test condition or not .");
DEFINE_double(longitudinal_distance_buffer_for_test, 0.0, "lon test buffer");
DEFINE_bool(allow_steering, false, "allow_steering");
DEFINE_bool(locp_test, false, "locp test");
DEFINE_double(intervention_direction_for_test, -1, "locp state machine");
DEFINE_bool(enable_safety_control_request, true,
            "enable safety emergency brake and steering request flags");


}  // namespace safety
}  // namespace deepway
