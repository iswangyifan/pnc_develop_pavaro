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
DECLARE_double(aes_lon_distance_buffer_for_test);
DECLARE_double(aes_lat_distance_buffer_for_test);
DECLARE_bool(aes_active_trigger_from_aeb);
DECLARE_bool(aes_enable_mass_config);
DECLARE_bool(aes_allow_steering);
DECLARE_bool(allow_steering);
DECLARE_bool(locp_test);
DECLARE_double(intervention_direction_for_test);
DECLARE_bool(enable_safety_control_request);
DECLARE_bool(enable_lon_safety);
DECLARE_bool(enable_locp_safety);
DECLARE_bool(enable_eaes_safety);
DECLARE_bool(enable_cascade_pid_debug_log);
DECLARE_bool(enable_locp_curvature_calibration_debug);
DECLARE_bool(locp_debug_mode);
DECLARE_bool(aes_neighbor_line_debug_mode);
DECLARE_bool(aes_neighbor_obj_debug_mode);
DECLARE_bool(aes_neighbor_occ_debug_mode);
DECLARE_bool(aes_trigger_debug_mode);
DECLARE_bool(aes_fusion0_perception_debug_mode);
}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_SAFETY_GFLAGS_H_
