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

DEFINE_double(ctrl_critical_acc_for_negative_torque, -0.6,
              "ctrl_critical_acc_for_negative_torque");
DEFINE_uint32(ctrl_counter_threshold_before_using_ebs, 5,
              "ctrl_counter_threshold_before_using_ebs");
DEFINE_uint32(ctrl_counter_threshold_for_keeping_negative_torque, 15,
              "ctrl_counter_threshold_for_keeping_negative_torque");

DEFINE_double(control_dec_scale_zeroth, 0.0, "for dec -0.18 ~ 0");
DEFINE_double(control_dec_scale_first, 0.85, "for dec -0.3 ~ -0.18");
DEFINE_double(control_dec_scale_second, 0.85, "for dec -0.6 ~ -0.3");
DEFINE_double(control_dec_scale_third, 0.85, "for dec -0.8 ~ -0.6");
DEFINE_double(control_dec_scale_fourth, 0.8, "for dec -1.0 ~ -0.8");
DEFINE_double(control_dec_scale_fifth, 0.75, "for dec -1.2 ~ -1.0");
DEFINE_double(control_dec_scale_sixth, 0.7, "for dec -1.4 ~ -1.2");
DEFINE_double(control_dec_scale_seventh, 0.66, "for dec      ~ -1.4");

DEFINE_double(control_dec_scale_zeroth_for_full_load, 1.0,
              "for dec -0.2 ~ 0, full load");
DEFINE_double(control_dec_scale_first_for_full_load, 1.0,
              "for dec -0.6 ~ -0.2, full load");
DEFINE_double(control_dec_scale_second_for_full_load, 1.0,
              "for dec -0.8 ~ -0.6, full load");
DEFINE_double(control_dec_scale_third_for_full_load, 1.0,
              "for dec -1.0 ~ -0.8, full load");
DEFINE_double(control_dec_scale_fourth_for_full_load, 1.0,
              "for dec -1.3 ~ -1.0, full load");
DEFINE_double(control_dec_scale_fifth_for_full_load, 1.0,
              "for dec -1.6 ~ -1.3, full load");
DEFINE_double(control_dec_scale_sixth_for_full_load, 1.0,
              "for dec -2.0 ~ -1.6, full load");
DEFINE_double(control_dec_scale_seventh_for_full_load, 1.0,
              "for dec -2.5 ~ -2.0, full load");
DEFINE_double(control_dec_scale_eighth_for_full_load, 1.0,
              "for dec -3.0 ~ -2.5, full load");
DEFINE_double(control_dec_scale_ninth_for_full_load, 1.0,
              "for dec -3.5 ~ -3.0, full load");
DEFINE_double(control_dec_scale_tenth_for_full_load, 1.0,
              "for dec      ~ -3.5, full load");

}  // namespace control
}  // namespace deepway