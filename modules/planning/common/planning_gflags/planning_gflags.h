/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_
#define PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_

#include "gflags/gflags.h"
#include "common/gflags/global_gflags.h"

namespace deepway {
namespace planning {
DECLARE_double(planning_loop_rate);
DECLARE_bool(enable_map_speed_limit);

// destination config
DECLARE_bool(enable_destination_configs);
DECLARE_double(destination_x);
DECLARE_double(destination_y);

// pattern config file
DECLARE_string(pattern_fsm_config_file);
DECLARE_string(pattern_autonomy_config_file);
DECLARE_string(pattern_platoon_config_file);
DECLARE_string(pattern_level_two_plus_config_file);

// scenario config file
DECLARE_string(scenario_lane_follow_config_file);
DECLARE_string(scenario_emergency_pull_over_config_file);
DECLARE_string(scenario_emergency_stop_config_file);
DECLARE_string(scenario_ramp_config_file);
DECLARE_string(scenario_platoon_config_file);
DECLARE_string(scenario_interactive_config_file);
DECLARE_string(scenario_vehicle_follow_config_file);
DECLARE_string(scenario_adaptive_cruise_config_file);
DECLARE_string(scenario_integrated_cruise_config_file);
DECLARE_string(scenario_platoon_toll_gate_config_file);

// scenario condition
DECLARE_double(ramp_in_distance_threshold);
DECLARE_double(ramp_out_distance_threshold);
DECLARE_double(ramp_near_distance_threshold);

// lane decider default config file
DECLARE_string(lane_decider_default_config_file);

// replan
DECLARE_bool(enable_trajectory_stitcher);
DECLARE_double(replan_longitudinal_distance_threshold);
DECLARE_double(replan_lateral_distance_threshold);
DECLARE_uint64(trajectory_stitching_preserved_length);
DECLARE_uint64(max_stitcher_trajectory_size);
DECLARE_bool(ignore_safety_request_in_stitcher);
DECLARE_double(speed_lon_decision_horizon);

// parameters for trajectory planning
DECLARE_double(default_cruise_speed);
DECLARE_double(ramp_cruise_speed);
DECLARE_double(traffic_light_cruise_speed);
DECLARE_double(trajectory_time_length);
DECLARE_double(trajectory_time_min_interval);
DECLARE_double(trajectory_time_max_interval);
DECLARE_double(trajectory_time_high_density_period);

// parameters for trajectory sanity check
DECLARE_double(speed_lower_bound);
DECLARE_double(speed_upper_bound);

DECLARE_double(longitudinal_acceleration_lower_bound);
DECLARE_double(longitudinal_acceleration_upper_bound);
DECLARE_double(comfortable_longitudinal_acceleration_lower_bound);
DECLARE_double(comfortable_longitudinal_acceleration_lower_bound_by_speed_limit);
DECLARE_double(comfortable_longitudinal_acceleration_upper_bound);
DECLARE_double(longitudinal_acceleration_upper_bound);

DECLARE_double(lateral_acceleration_bound);

DECLARE_double(longitudinal_jerk_lower_bound);
DECLARE_double(longitudinal_jerk_upper_bound);
DECLARE_double(comfortable_longitudinal_jerk_lower_bound);
DECLARE_double(comfortable_longitudinal_jerk_upper_bound);
DECLARE_double(lateral_jerk_bound);

DECLARE_double(kappa_bound);

// parameters for path optimization
DECLARE_bool(enable_gradually_discretization);
DECLARE_double(gradually_discretization_splice);
DECLARE_double(tractor_heading_error_bound);
DECLARE_double(trailer_heading_error_bound);

DECLARE_double(virtual_stop_wall_length);
DECLARE_double(static_obstacle_speed_threshold);

DECLARE_double(obstacle_lat_buffer);

DECLARE_double(obstacle_lon_start_buffer);

DECLARE_double(obstacle_lon_end_buffer);
DECLARE_double(max_centripetal_acceleration);

DECLARE_double(keep_lane_id_range);

DECLARE_bool(enable_restrict_kappa_path_optimization);

// delay of subscribe topic
DECLARE_bool(ignore_localize_message_delay);
DECLARE_double(localize_msg_delay_threshold);
DECLARE_bool(ignore_chassis_message_delay);
DECLARE_double(chassis_msg_delay_threshold);
DECLARE_bool(ignore_emlanes_message_delay);
DECLARE_double(emlanes_msg_delay_threshold);
DECLARE_bool(ignore_prediction_message_delay);
DECLARE_double(prediction_msg_delay_threshold);
DECLARE_bool(ignore_trailer_message_delay);
DECLARE_double(trailer_msg_delay_threshold);
DECLARE_bool(ignore_routing_message_delay);
DECLARE_double(routing_msg_delay_threshold);
DECLARE_double(v2v_localize_msg_delay_threshold);

DECLARE_double(fallback_counter_threshold);
DECLARE_double(longitudinal_safe_distance);
DECLARE_double(longitudinal_follow_time_gap);
DECLARE_double(longitudinal_follow_time_gap_tolerance);
DECLARE_double(temparory_stop_time_for_epb_threshold);
DECLARE_double(temparory_stop_time_for_emergency_light_threshold);
DECLARE_bool(enable_emergency_light_for_temparory_stop);

// debug
DECLARE_uint64(max_em_lanes_frames);

// trailer
DECLARE_bool(path_plan_ignore_trailer);

// routing
DECLARE_bool(use_road_level_routing);
DECLARE_bool(use_lane_level_routing);

// platooning
DECLARE_double(default_following_safe_distance);
DECLARE_double(toll_gate_following_safe_distance_extra);
DECLARE_double(min_following_time_headway);
DECLARE_double(max_following_time_headway);
DECLARE_double(v2v_lost_extra_time_headway);
DECLARE_bool(use_leader_history_data);
DECLARE_bool(use_quintic_curve_for_leader_vehicle);
DECLARE_bool(prioritize_follow_leader_reference_line_in_platoon);
DECLARE_bool(prioritize_follow_social_vehicle_in_autonomy);
DECLARE_double(leader_vehicle_center_to_tractor_back_axle_distance);

// social vehicle following
DECLARE_bool(force_follow_social_vehicle);
DECLARE_bool(use_lane_center_line_follow_social_vehicle);
DECLARE_bool(enable_trajectory_stitcher_for_vehicle_follow);
DECLARE_bool(enable_vehicle_follow_scenario);
DECLARE_bool(use_target_vehicle_history_data);

DECLARE_bool(set_current_lane_mark_invalid);

// mass
DECLARE_bool(is_fully_loaded);

// traffic light
DECLARE_bool(drive_off_must_see_green_light);

DECLARE_double(longitudinal_range_oncoming_vehicle);

// l4牌照考试
DECLARE_bool(is_l4_licence_test);

// speed decider and planning
DECLARE_uint64(speed_control_horizon);

// 急刹安全距离增加
DECLARE_double(test_emergency_brake_safe_distance);

// 速度规划开启occ
DECLARE_bool(enable_occ_in_speed_planning);
DECLARE_double(speed_using_occ_in_speed_planning);

// 直接使用v2v加速度
DECLARE_bool(enable_direct_use_v2v_acceleration);

// 障碍物按感知时刻对齐到规划时刻
DECLARE_bool(enable_obstacle_time_alignment);

// 是否要在非收费站场景下使用occ进行路径规划
DECLARE_bool(enable_use_occ_in_path_planning_in_non_toll_gate_scenario);

// 有长宽的目标是否改用融合多边形做几何
DECLARE_bool(use_polygon_for_sized_obstacle);

// Additional observed road-width constraints for path-bound generation.
DECLARE_bool(enable_observed_road_width_constraint_in_virtual_lane);

DECLARE_bool(enable_toll_gate_avm_far_right_extra_buffer);
DECLARE_double(toll_gate_avm_far_right_extra_buffer_scale);

// 是否打开eudm打印
DECLARE_bool(enable_eudm_debug_print);
DECLARE_bool(enable_mcto_debug_print);

// 制动预充压
DECLARE_bool(enable_brake_prefill);
DECLARE_double(brake_prefill_min_speed);
DECLARE_double(brake_prefill_required_decel);
DECLARE_double(brake_prefill_stop_margin);
DECLARE_double(brake_prefill_response_delay);
DECLARE_double(brake_prefill_ttc);
DECLARE_double(brake_prefill_min_closing_speed);
DECLARE_double(brake_prefill_conflict_time);
DECLARE_double(brake_prefill_hard_brake_acc);
DECLARE_double(brake_prefill_hard_brake_window);
DECLARE_double(brake_prefill_release_delay);
DECLARE_double(brake_prefill_close_gap_time);
DECLARE_double(brake_prefill_worst_lead_decel);
DECLARE_double(brake_prefill_max_hold);
DECLARE_double(brake_prefill_pause);
} // namespace planning
} // namesapce deepway

#endif // PLANNING_COMMON_PLANNING_GFLAGS_PLANNING_GFLAGS_H_
