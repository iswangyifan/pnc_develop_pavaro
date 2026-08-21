/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_MONITOR_COMMON_SAFETY_MONITOR_GFLAGS_H_
#define SAFETY_MONITOR_COMMON_SAFETY_MONITOR_GFLAGS_H_

#include "common/gflags/global_gflags.h"
#include "gflags/gflags.h"

namespace deepway {
namespace safety {

DECLARE_double(safety_monitor_loop_rate);
DECLARE_bool(safety_ignore_prediction_msg_delay);
DECLARE_double(safety_prediction_msg_delay_threshold);
DECLARE_bool(safety_ignore_trajectory_msg_delay);
DECLARE_double(safety_trajectory_msg_delay_threshold);
DECLARE_double(ebs_mass_for_test);
DECLARE_double(wiper_status_for_test);

DECLARE_bool(vehicle_rollover_test);
DECLARE_bool(vehicle_drifting_test);

DECLARE_bool(vehicle_in_toll_station);
DECLARE_bool(enable_planner_crosslane_follow_mode);
DECLARE_bool(trajectory_deviat_dis_exempt_debug_mode);

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_MONITOR_COMMON_SAFETY_MONITOR_GFLAGS_H_
