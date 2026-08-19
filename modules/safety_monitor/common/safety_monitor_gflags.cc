/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/safety_monitor_gflags.h"

namespace deepway {
namespace safety {

DEFINE_double(safety_monitor_loop_rate, 10, "safety module loop rate, hz");
DEFINE_bool(safety_ignore_prediction_msg_delay, true,
            "ignore prediction message delay.");
DEFINE_double(safety_prediction_msg_delay_threshold, 0.2,
              "prediction msg delay threshold, unit: s.");
DEFINE_bool(safety_ignore_trajectory_msg_delay, true,
            "ignore trajectory message delay.");
DEFINE_double(safety_trajectory_msg_delay_threshold, 0.2,
              "trajectory msg delay threshold, unit: s.");

DEFINE_double(ebs_mass_for_test, 11000.0,
              "chassis ebs mass for test, unit: kg.");

DEFINE_double(wiper_status_for_test, 10,
              "chassis ebs mass for test, unit: kg.");

DEFINE_bool(vehicle_rollover_test, false,
            "vehicle_rollover_test for debug test.");

DEFINE_bool(vehicle_drifting_test, false,
            "vehicle_drifting_test for debug test.");

DEFINE_bool(vehicle_in_toll_station, false,
            "vehicle_in_toll_station for debug test.");

DEFINE_bool(enable_planner_crosslane_follow_mode, true,
            "enable occ planning trajectory follow mode for debug test.");

DEFINE_bool(trajectory_deviat_dis_exempt_debug_mode, false,
            "enable trajectory deviation distance exemption debug mode test.");

}  // namespace safety
}  // namespace deepway
