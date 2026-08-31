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
DEFINE_double(aes_lon_distance_buffer_for_test, 0.0, "aes lon test buffer");
DEFINE_double(aes_lat_distance_buffer_for_test, 0.0, "aes lat test buffer");
DEFINE_bool(aes_active_trigger_from_aeb, true, "aes active trigger from aeb");
DEFINE_bool(aes_enable_mass_config, true, "enable eaes mass config");
DEFINE_bool(aes_allow_steering, false, "enable eaes allow steering");
DEFINE_bool(allow_steering, false, "allow_steering");
DEFINE_bool(locp_test, false, "locp test");
DEFINE_double(intervention_direction_for_test, -1, "locp state machine");
DEFINE_bool(enable_safety_control_request, true,
            "enable safety emergency brake and steering request flags");
DEFINE_bool(enable_lon_safety, true, "enable longitudinal safety process");
DEFINE_bool(enable_locp_safety, true, "enable locp safety process");
DEFINE_bool(enable_eaes_safety, true, "enable eaes safety process");
DEFINE_bool(enable_cascade_pid_debug_log, false,
            "enable verbose AINFO logs for CascadePid");
DEFINE_bool(enable_locp_curvature_calibration_debug, false,
            "use LOCP reserved debug fields for curvature calibration");
DEFINE_bool(locp_debug_mode, false,
            "enable LOCP debug topic and visualization data");
DEFINE_bool(aes_neighbor_line_debug_mode, false,
            "enable aes neighbor line debug mode");
DEFINE_bool(aes_neighbor_obj_debug_mode, false,
            "enable aes neighbor obj debug mode");
DEFINE_bool(aes_neighbor_occ_debug_mode, false,
            "enable aes neighbor occ debug mode");
DEFINE_bool(aes_trigger_debug_mode, false,
            "enable aes trigger debug mode");
DEFINE_bool(aes_fusion0_perception_debug_mode, false,
            "fill SafetyControlDebug reserved_1~5 with fusion[0] matched "
            "prediction perception_obstacle x/y/length/width/heading");
}  // namespace safety
}  // namespace deepway
