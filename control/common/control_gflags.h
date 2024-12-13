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
DECLARE_double(control_dec_scale_zeroth);   // -0.18 ~ 0
DECLARE_double(control_dec_scale_first);    // -0.3 ~ 0.18
DECLARE_double(control_dec_scale_second);   // -0.8 ~ -0.6
DECLARE_double(control_dec_scale_third);    // -0.8 ~ -0.6
DECLARE_double(control_dec_scale_fourth);   // -1.0 ~ -0.8
DECLARE_double(control_dec_scale_fifth);    // -1.2 ~ -1.0
DECLARE_double(control_dec_scale_sixth);    // -1.4 ~ -1.2
DECLARE_double(control_dec_scale_seventh);  //      ~ -1.4

// -0.2 ~  0 for full load
DECLARE_double(control_dec_scale_zeroth_for_full_load);
// -0.6 ~ -0.2 for full load
DECLARE_double(control_dec_scale_first_for_full_load);
// -0.8 ~ -0.6 for full load
DECLARE_double(control_dec_scale_second_for_full_load);
// -1.0 ~ -0.8 for full load
DECLARE_double(control_dec_scale_third_for_full_load);
// -1.3 ~ -1.0 for full load
DECLARE_double(control_dec_scale_fourth_for_full_load);
// -1.6 ~ -1.3 for full load
DECLARE_double(control_dec_scale_fifth_for_full_load);
// -2.0 ~ -1.6 for full load
DECLARE_double(control_dec_scale_sixth_for_full_load);
// -2.5 ~ -2.0 for full load
DECLARE_double(control_dec_scale_seventh_for_full_load);
// -3.0 ~ -2.5 for full load
DECLARE_double(control_dec_scale_eighth_for_full_load);
// -3.5 ~ -3.0 for full load
DECLARE_double(control_dec_scale_ninth_for_full_load);
//      ~ -3.5 for full load
DECLARE_double(control_dec_scale_tenth_for_full_load);



}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_