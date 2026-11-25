/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/control_gflags.h"

namespace deepway {
namespace control {
DEFINE_double(control_period, 0.02, "control period, s");
DEFINE_string(control_scenario_lane_follow_config_file,
              "/deepway/src/pnc/configs/control/scenarios/"
              "lane_follow_scenario_config.pb.txt",
              "The lane_follow scenario configuration file");

DEFINE_string(scenario_algin_config_file,
              "/deepway/src/pnc/configs/control/scenarios/algin_config.pb.txt",
              "The algin scenario configuration file");

DEFINE_bool(enable_control_test, false, "enable control module test mode");

DEFINE_bool(enable_simulation_mode, false, "enable enable_simulation_mode");

DEFINE_double(ctrl_critical_acc_using_negative_torque_for_empty, -0.6,
              "critical acc using negative torque for empty");
DEFINE_double(ctrl_critical_acc_using_negative_torque_for_full, -0.6,
              "critical acc using negative torque for full ");
DEFINE_uint32(ctrl_counter_threshold_before_using_ebs, 5,
              "ctrl_counter_threshold_before_using_ebs");
DEFINE_uint32(ctrl_counter_threshold_for_keeping_negative_torque, 15,
              "ctrl_counter_threshold_for_keeping_negative_torque");
DEFINE_bool(ctrl_enable_bosch_simple_ebs_switch, false,
            "enable simple threshold-based EBS switch instead of original counter-based logic");
DEFINE_bool(ctrl_enable_aeb_test, false, "enable aeb test");
DEFINE_bool(ctrl_enable_point_stop_logic, true, "enable point stop");
DEFINE_bool(ctrl_enable_dec_closed_loop, true, "enable deceleration closed-loop control");
DEFINE_double(ctrl_dec_closed_loop_actuator_delay, 0.35,
              "actuator delay for deceleration closed-loop control, seconds");

DEFINE_double(ctrl_dec_scale_zeroth_for_empty, 0.0, "for dec -0.18 ~ 0");
DEFINE_double(ctrl_dec_scale_first_for_empty, 0.85, "for dec -0.3 ~ -0.18");
DEFINE_double(ctrl_dec_scale_second_for_empty, 0.85, "for dec -0.6 ~ -0.3");
DEFINE_double(ctrl_dec_scale_third_for_empty, 0.85, "for dec -0.8 ~ -0.6");
DEFINE_double(ctrl_dec_scale_fourth_for_empty, 0.8, "for dec -1.0 ~ -0.8");
DEFINE_double(ctrl_dec_scale_fifth_for_empty, 0.75, "for dec -1.2 ~ -1.0");
DEFINE_double(ctrl_dec_scale_sixth_for_empty, 0.7, "for dec -1.4 ~ -1.2");
DEFINE_double(ctrl_dec_scale_seventh_for_empty, 0.65, "for dec -2.0 ~ -1.4");
DEFINE_double(ctrl_dec_scale_eighth_for_empty, 0.65, "for dec -2.5 ~ -2.0");
DEFINE_double(ctrl_dec_scale_ninth_for_empty, 0.65, "for dec -3.0 ~ -2.5");
DEFINE_double(ctrl_dec_scale_tenth_for_empty, 0.65, "for dec -4.0 ~ -3.0");
DEFINE_double(ctrl_dec_scale_eleventh_for_empty, 0.65, "for dec      ~ -4.0");

DEFINE_double(ctrl_dec_scale_zeroth_for_full, 1.0, "for dec -0.2 ~ 0");
DEFINE_double(ctrl_dec_scale_first_for_full, 1.0, "for dec -0.6 ~ -0.2");
DEFINE_double(ctrl_dec_scale_second_for_full, 1.0, "for dec -0.8 ~ -0.6");
DEFINE_double(ctrl_dec_scale_third_for_full, 1.0, "for dec -1.0 ~ -0.8");
DEFINE_double(ctrl_dec_scale_fourth_for_full, 1.0, "for dec -1.3 ~ -1.0");
DEFINE_double(ctrl_dec_scale_fifth_for_full, 1.0, "for dec -1.6 ~ -1.3");
DEFINE_double(ctrl_dec_scale_sixth_for_full, 1.0, "for dec -2.0 ~ -1.6");
DEFINE_double(ctrl_dec_scale_seventh_for_full, 1.0, "for dec -2.5 ~ -2.0");
DEFINE_double(ctrl_dec_scale_eighth_for_full, 1.0, "for dec -3.0 ~ -2.5");
DEFINE_double(ctrl_dec_scale_ninth_for_full, 1.0, "for dec -3.5 ~ -3.0");
DEFINE_double(ctrl_dec_scale_tenth_for_full, 1.0, "for dec      ~ -3.5");

DEFINE_double(emergency_stop_brake, -3.5, "emergency stop brake");

// zjc@20260728: Add pointy_tractor parameters switch
DEFINE_bool(use_pointy_tractor_parameters, false, "enable use_pointy_tractor_parameters");
// zjc@20260920 Add the switch for the compensation items
DEFINE_bool(use_mpc_dead, false, "enable use_mpc_dead");
DEFINE_bool(use_laterr_comp, false, "enable use_laterr_comp");
DEFINE_bool(use_phierr_comp, false, "enable use_phierr_comp");
DEFINE_bool(use_yawrate_comp, false, "enable use_yawrate_comp");
// zjc@20261125 Change csv_log switch to a configurable switch
DEFINE_bool(enable_csv_log, false, "enable controller_csv_log");

}  // namespace control
}  // namespace deepway