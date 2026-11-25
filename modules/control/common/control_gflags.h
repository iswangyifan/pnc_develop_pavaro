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

DECLARE_double(ctrl_critical_acc_using_negative_torque_for_empty);
DECLARE_double(ctrl_critical_acc_using_negative_torque_for_full);
DECLARE_uint32(ctrl_counter_threshold_before_using_ebs);
DECLARE_uint32(ctrl_counter_threshold_for_keeping_negative_torque);
DECLARE_bool(ctrl_enable_bosch_simple_ebs_switch);   // USE BOSCH EBS SWITCH
DECLARE_bool(ctrl_enable_aeb_test);   // USE AEB TEST
DECLARE_bool(ctrl_enable_point_stop_logic);
DECLARE_bool(ctrl_enable_dec_closed_loop);          // 减速度闭环控制开关
DECLARE_double(ctrl_dec_closed_loop_actuator_delay); // 执行器延时，单位秒

DECLARE_double(ctrl_dec_scale_zeroth_for_empty);   // -0.18 ~ 0
DECLARE_double(ctrl_dec_scale_first_for_empty);    // -0.3 ~ 0.18
DECLARE_double(ctrl_dec_scale_second_for_empty);   // -0.8 ~ -0.6
DECLARE_double(ctrl_dec_scale_third_for_empty);    // -0.8 ~ -0.6
DECLARE_double(ctrl_dec_scale_fourth_for_empty);   // -1.0 ~ -0.8
DECLARE_double(ctrl_dec_scale_fifth_for_empty);    // -1.2 ~ -1.0
DECLARE_double(ctrl_dec_scale_sixth_for_empty);    // -1.4 ~ -1.2
DECLARE_double(ctrl_dec_scale_seventh_for_empty);  // -2.0 ~ -1.4
DECLARE_double(ctrl_dec_scale_eighth_for_empty);   // -2.5 ~ -2.0
DECLARE_double(ctrl_dec_scale_ninth_for_empty);    // -3.0 ~ -2.5
DECLARE_double(ctrl_dec_scale_tenth_for_empty);    // -4.0 ~ -3.0
DECLARE_double(ctrl_dec_scale_eleventh_for_empty); //      ~ -4.0

DECLARE_double(ctrl_dec_scale_zeroth_for_full);    // -0.2 ~  0  
DECLARE_double(ctrl_dec_scale_first_for_full);     // -0.6 ~ -0.2
DECLARE_double(ctrl_dec_scale_second_for_full);    // -0.8 ~ -0.6
DECLARE_double(ctrl_dec_scale_third_for_full);     // -1.0 ~ -0.8
DECLARE_double(ctrl_dec_scale_fourth_for_full);    // -1.3 ~ -1.0
DECLARE_double(ctrl_dec_scale_fifth_for_full);     // -1.6 ~ -1.3
DECLARE_double(ctrl_dec_scale_sixth_for_full);     // -2.0 ~ -1.6
DECLARE_double(ctrl_dec_scale_seventh_for_full);   // -2.5 ~ -2.0
DECLARE_double(ctrl_dec_scale_eighth_for_full);    // -3.0 ~ -2.5
DECLARE_double(ctrl_dec_scale_ninth_for_full);     // -3.5 ~ -3.0
DECLARE_double(ctrl_dec_scale_tenth_for_full);     //      ~ -3.5

DECLARE_double(emergency_stop_brake);

// zjc@20260728: Add pointy_tractor parameters switch
DECLARE_bool(use_pointy_tractor_parameters);
// zjc@20260920 Add the switch for the compensation items
DECLARE_bool(use_mpc_dead);
DECLARE_bool(use_laterr_comp);
DECLARE_bool(use_phierr_comp);
DECLARE_bool(use_yawrate_comp);
// zjc@20261125 Change csv_log switch to a configurable switch
DECLARE_bool(enable_csv_log);

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_CONTROL_GFLAGS_H_