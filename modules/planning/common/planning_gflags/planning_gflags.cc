/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/planning_gflags/planning_gflags.h"

#include <cmath>

namespace deepway {
namespace planning {

DEFINE_double(planning_loop_rate, 10, "planning module loop rate, hz");
DEFINE_bool(enable_map_speed_limit, true, "enable map speed limit");

// destination config
DEFINE_bool(enable_destination_configs, true, "enable destination configs");
DEFINE_double(destination_x, 0.0, "destination x");
DEFINE_double(destination_y, 0.0, "destination y");

// pattern config file
DEFINE_string(pattern_fsm_config_file,
    "configs/planning/patterns/pattern_fsm_config.pb.txt",
    "pattern fsm config file");
DEFINE_string(pattern_autonomy_config_file, 
    "configs/planning/patterns/autonomy_pattern_config.pb.txt", 
    "vehicle autonomy pattern config file.");
DEFINE_string(pattern_platoon_config_file, 
    "configs/planning/patterns/platoon_pattern_config.pb.txt", 
    "platoon pattern config file.");
DEFINE_string(pattern_level_two_plus_config_file, 
    "configs/planning/patterns/level_two_plus_pattern_config.pb.txt", 
    "l2 plus pattern config file.");

// scenario config file
DEFINE_string(scenario_lane_follow_config_file, 
    "configs/planning/scenarios/lane_follow_scenario_config.pb.txt", 
    "lane follow scenario config file.");
DEFINE_string(scenario_ramp_config_file, 
    "configs/planning/scenarios/ramp_scenario_config.pb.txt", 
    "ramp scenario config file.");
DEFINE_string(scenario_platoon_config_file, 
    "configs/planning/scenarios/platoon_scenario_config.pb.txt", 
    "platoon scenario config file.");
DEFINE_string(scenario_interactive_config_file, 
    "configs/planning/scenarios/interactive_scenario_config.pb.txt", 
    "interactive scenario config file.");
DEFINE_string(scenario_emergency_pull_over_config_file,
              "configs/planning/scenarios/emergency_pull_over_config.pb.txt",
              "emergency pull over scenario config file.");
DEFINE_string(scenario_emergency_stop_config_file,
              "configs/planning/scenarios/emergency_stop_config.pb.txt",
              "emergency stop scenario config file.");
DEFINE_string(
    scenario_vehicle_follow_config_file,
    "configs/planning/scenarios/vehicle_follow_scenario_config.pb.txt",
    "vehicle follow scenario config file.");
DEFINE_string(
    scenario_adaptive_cruise_config_file,
    "configs/planning/scenarios/adaptive_cruise_scenario_config.pb.txt",
    "adaptive cruise scenario config file.");
DEFINE_string(
    scenario_integrated_cruise_config_file,
    "configs/planning/scenarios/integrated_cruise_scenario_config.pb.txt",
    "integrated cruise scenario config file.");
DEFINE_string(scenario_platoon_toll_gate_config_file,
    "configs/planning/scenarios/platoon_toll_gate_scenario_config.pb.txt",
    "platoon toll gate scenario config file.");

// scenario condition
DEFINE_double(ramp_in_distance_threshold, 1500.0, 
    "Distance when change into RoadChange scenario.");
DEFINE_double(ramp_out_distance_threshold, 1700.0, 
    "Distance when out from RoadChange scenario.");
DEFINE_double(ramp_near_distance_threshold, 500.0, 
    "Distance when judge extremely close to change point in RoadChange scenario.");

// lane decider default config file
DEFINE_string(lane_decider_default_config_file,
    "configs/planning/lane_decider_default_config_file.pb.txt", 
    "lane follow scenario config file.");

DEFINE_bool(enable_trajectory_stitcher, true, "enable stitching trajectory.");
DEFINE_double(replan_longitudinal_distance_threshold, 10.0, 
    "The longitudinal distance threshold of replan.");
DEFINE_double(replan_lateral_distance_threshold, 0.5, 
    "The lateral distance threshold of replan.");
DEFINE_uint64(trajectory_stitching_preserved_length, 20,
              "preserved points number in trajectory stitching");
DEFINE_uint64(max_stitcher_trajectory_size, 50, "max stitcher trajectory size.");
DEFINE_bool(ignore_safety_request_in_stitcher, false,
    "Debug only: stitcher ignores safety/safety_guardian steering and brake "
    "requests, so safety_guardian tracking test can follow planning in closed loop.");


DEFINE_double(speed_lon_decision_horizon, 200.0,
              "Longitudinal horizon for speed decision making (meter)");

DEFINE_double(default_cruise_speed, 5.0, "default cruise speed");
DEFINE_double(ramp_cruise_speed, 11.1, "ramp cruise speed");
DEFINE_double(traffic_light_cruise_speed, 10.0, "traffic light cruise speed");
DEFINE_double(trajectory_time_length, 8.0, "Trajectory time length");
DEFINE_double(
    trajectory_time_min_interval, 0.02,
    "(seconds) Trajectory time interval when publish. The is the min value.");
DEFINE_double(
    trajectory_time_max_interval, 0.1,
    "(seconds) Trajectory time interval when publish. The is the max value.");
DEFINE_double(
    trajectory_time_high_density_period, 1.0,
    "(seconds) Keep high density in the next this amount of seconds. ");

DEFINE_double(speed_lower_bound, -0.1, "The lowest speed allowed.");
DEFINE_double(speed_upper_bound, 40.0, "The highest speed allowed.");

DEFINE_double(longitudinal_acceleration_lower_bound, -6.0,
              "The lowest longitudinal acceleration allowed.");
DEFINE_double(longitudinal_acceleration_upper_bound, 3.0,
              "The highest longitudinal acceleration allowed.");
DEFINE_double(comfortable_longitudinal_acceleration_lower_bound, -3.0,
              "The comfortable longitudinal acceleration.");
DEFINE_double(comfortable_longitudinal_acceleration_lower_bound_by_speed_limit, -1.0,
              "The comfortable longitudinal acceleration by speed limit.");
DEFINE_double(comfortable_longitudinal_acceleration_upper_bound, 1.5,
              "The comfortable longitudinal acceleration.");
DEFINE_double(lateral_acceleration_bound, 4.0,
              "Bound of lateral acceleration; symmetric for left and right");

DEFINE_double(longitudinal_jerk_lower_bound, -4.0,
              "The lower bound of longitudinal jerk.");
DEFINE_double(longitudinal_jerk_upper_bound, 2.0,
              "The upper bound of longitudinal jerk.");
DEFINE_double(comfortable_longitudinal_jerk_lower_bound, -2.0,
              "The comfortable bound of longitudinal jerk.");
DEFINE_double(comfortable_longitudinal_jerk_upper_bound, 1.0,
              "The comfortable bound of longitudinal jerk.");
DEFINE_double(lateral_jerk_bound, 4.0,
              "Bound of lateral jerk; symmetric for left and right");

DEFINE_double(kappa_bound, 0.1979, "The bound for trajectory curvature");

// parameters for path optimization
DEFINE_bool(enable_gradually_discretization, false, 
            "enable gradually discretization in path optimization");
DEFINE_double(gradually_discretization_splice, 50.0, 
            "gradually discretization splice distance");
DEFINE_double(tractor_heading_error_bound, M_PI_2, 
            "heading error between tractor and reference line");
DEFINE_double(trailer_heading_error_bound, M_PI_2,
            "heading error between trailer and tractor");

DEFINE_double(virtual_stop_wall_length, 0.5,"virtual_stop_wall_length");

DEFINE_double(max_centripetal_acceleration,20.0,"max_centripetal_acceleration");

DEFINE_double(static_obstacle_speed_threshold, 0.5,
              "The speed threshold to decide whether an obstacle is static "
              "or not.");
              
DEFINE_double(obstacle_lat_buffer, 0.4,
              "obstacle lateral buffer (meters) for deciding path boundaries");

DEFINE_double(obstacle_lon_start_buffer, 3.0,
              "obstacle longitudinal start buffer (meters) for deciding "
              "path boundaries");

DEFINE_double(obstacle_lon_end_buffer, 2.0,
              "obstacle longitudinal end buffer (meters) for deciding "
              "path boundaries");
              
DEFINE_double(keep_lane_id_range,2.7, 
              "range in ego lane between ego positon to farmost edge");

DEFINE_bool(enable_restrict_kappa_path_optimization, false, 
            "enable restrict kappa in path optimization using pp smoother.");

// delay of subscribe topic
DEFINE_bool(ignore_localize_message_delay, false, "ignore localize message delay.");
DEFINE_double(localize_msg_delay_threshold, 0.2, "location msg delay threshold, unit: s.");
DEFINE_bool(ignore_chassis_message_delay, false, "ignore chassis message delay.");
DEFINE_double(chassis_msg_delay_threshold, 0.2, "chassis msg delay threshold, unit: s.");
DEFINE_bool(ignore_emlanes_message_delay, false, "ignore emlanes message delay.");
DEFINE_double(emlanes_msg_delay_threshold, 0.5, "emlanes msg delay threshold, unit: s.");
DEFINE_bool(ignore_prediction_message_delay, false, "ignore prediction message delay.");
DEFINE_double(prediction_msg_delay_threshold, 0.3, "prediction msg delay threshold, unit: s.");
DEFINE_bool(ignore_trailer_message_delay, true, "ignore trailer angle message delay.");
DEFINE_double(trailer_msg_delay_threshold, 0.5, "trailer msg delay threshold, unit: s.");
DEFINE_bool(ignore_routing_message_delay, true, "ignore routing message delay.");
DEFINE_double(routing_msg_delay_threshold, 1.0, "trailer msg delay threshold, unit: s.");
DEFINE_double(v2v_localize_msg_delay_threshold, 0.5, "v2v localize msg delay threshold, unit: s.");

DEFINE_double(fallback_counter_threshold, 10, "fallback counter threshold");
DEFINE_double(longitudinal_safe_distance, 5,
              ", longitudinal safe distance, unit: m.");
DEFINE_double(longitudinal_follow_time_gap, 2.5,
              "longitudinal time gap between vehicles in follow, unit: s.");
DEFINE_double(longitudinal_follow_time_gap_tolerance, 0.5,
              "longitudinal time gap tolerance between vehicles in follow, unit: s.");
DEFINE_double(temparory_stop_time_for_epb_threshold, 120, 
              "temparory stop time threshold time for epb");
DEFINE_double(temparory_stop_time_for_emergency_light_threshold, 20, 
              "temparory stop time threshold time for emergency light");
DEFINE_bool(enable_emergency_light_for_temparory_stop, false, 
            "enable emergency light for temparory stop");

// debug
DEFINE_bool(enable_eudm_debug_print, false, "enable eudm debug print");
DEFINE_bool(enable_mcto_debug_print, false,
            "print mcto output controls and output penetration per obstacle");
DEFINE_uint64(max_em_lanes_frames, 5, "plot max em lanes frames.");

// trailer
DEFINE_bool(path_plan_ignore_trailer, true, "path planning ignore trailer");

//routing
DEFINE_bool(use_road_level_routing, true, "use road level routing");
DEFINE_bool(use_lane_level_routing, true, "use lane level routing");

// platooning
DEFINE_double(default_following_safe_distance, 10.0, "default following safe diatance, m");
DEFINE_double(toll_gate_following_safe_distance_extra, 6.0, "extra following safe distance in toll gate scenario, m");
DEFINE_double(min_following_time_headway, 0.6, "min following time headway, s");
DEFINE_double(max_following_time_headway, 3.0, "max following time headway, s");
DEFINE_double(v2v_lost_extra_time_headway, 1.0, "extra following time headway when V2V is lost, s");
DEFINE_bool(use_leader_history_data, true, "use leader history trajectory");
DEFINE_bool(use_quintic_curve_for_leader_vehicle, true, "use quintic curve for leader vehicle");
DEFINE_bool(prioritize_follow_leader_reference_line_in_platoon, true, "prioritize following leader vehicle reference line in platoon pattern");
DEFINE_bool(prioritize_follow_social_vehicle_in_autonomy, true, "prioritize following social vehicle in autonomy pattern");
DEFINE_double(leader_vehicle_center_to_tractor_back_axle_distance, 2.535, "leader vehicle's center to tractor back axle distance, m. Mainly depends on the length of its trailer");

// social vehicle following
DEFINE_bool(force_follow_social_vehicle, false, "force follow social vehicle");
DEFINE_bool(use_lane_center_line_follow_social_vehicle, false, "use lane center line to generate target vehicle following reference line");
DEFINE_bool(enable_trajectory_stitcher_for_vehicle_follow, true, "enable trajectory stitcher for vehicle follow");
DEFINE_bool(enable_vehicle_follow_scenario, true, "enable vehicle follow scenario");
DEFINE_bool(use_target_vehicle_history_data, false, "use target vehicle's history trajectory");

DEFINE_bool(set_current_lane_mark_invalid, false, "set current lane mark invalid");

// mass
DEFINE_bool(is_fully_loaded, false, "Is the vehicle fully loaded?");

// traffic light
DEFINE_bool(drive_off_must_see_green_light, true, "if stopped at red light, vehicle must see green light before drive off");

DEFINE_double(longitudinal_range_oncoming_vehicle, 50.0, "the longitudinal range of oncoming vehicle");

// l4牌照考试
DEFINE_bool(is_l4_licence_test, false, "Is l4 licence test?");

DEFINE_uint64(speed_control_horizon, 10, "speed control horizon");

// 急刹安全距离增加
DEFINE_double(test_emergency_brake_safe_distance, 0.0, "test the safe distance of emergency brake ");

// 速度规划开启occ
DEFINE_bool(enable_occ_in_speed_planning, false, "enable occ in speed planning");
DEFINE_double(speed_using_occ_in_speed_planning, 8.33, "speed using occ in speed planning");

// 直接使用v2v加速度
DEFINE_bool(enable_direct_use_v2v_acceleration, false, "Enable direct use of V2V acceleration flag");

// 障碍物按感知时刻对齐到规划时刻（预测零点用激光时刻、感知位置补时延）
DEFINE_bool(enable_obstacle_time_alignment, true,
            "Align obstacles from perception time to planning time");

// 是否要在非收费站场景下使用occ进行路径规划
DEFINE_bool(enable_use_occ_in_path_planning_in_non_toll_gate_scenario, false, "Enable use of OCC in path planning in non-toll gate scenario flag");

// 有长宽的目标是否改用融合多边形做几何（SL 边界、MCTO 约束和评价）
DEFINE_bool(use_polygon_for_sized_obstacle, false, "use fused polygon instead of box for obstacles with length and width");

DEFINE_bool(enable_observed_road_width_constraint_in_virtual_lane, false,
            "Enable additional observed road-width constraints in regular "
            "path bounds, including virtual lanes");

DEFINE_bool(enable_toll_gate_avm_far_right_extra_buffer, true,
            "Enable additional right-side AVM tightening in toll gates");
DEFINE_double(toll_gate_avm_far_right_extra_buffer_scale, 1.0,
              "Scale budgeted extra right-side AVM buffer, clamped to [0, 1]");

// 制动预充压
DEFINE_bool(enable_brake_prefill, true, "Request brake prefill when hard braking may come");
DEFINE_double(brake_prefill_min_speed, 1.0, "No prefill request below this ego speed, m/s");
DEFINE_double(brake_prefill_required_decel, 2.5,
              "Request when decel needed to stop behind the braking lead exceeds this, m/s^2");
DEFINE_double(brake_prefill_stop_margin, 5.0, "Gap kept behind the lead stop point, m");
DEFINE_double(brake_prefill_response_delay, 0.3,
              "Brake response delay counted into the required decel, s");
DEFINE_double(brake_prefill_ttc, 2.5, "Request when TTC to an in-path obstacle is below this, s");
DEFINE_double(brake_prefill_min_closing_speed, 1.0, "Closing speed needed for the TTC check, m/s");
DEFINE_double(brake_prefill_conflict_time, 2.0,
              "Request when MCTO yields/stops for a cut-in within this time, s");
DEFINE_double(brake_prefill_hard_brake_acc, -3.0, "Planned acc below this counts as hard braking");
DEFINE_double(brake_prefill_hard_brake_window, 2.0, "Look for planned hard braking within this time, s");
DEFINE_double(brake_prefill_release_delay, 1.0, "Keep requesting this long after risk clears, s");
DEFINE_double(brake_prefill_close_gap_time, 0.5,
              "Request when an in-path social vehicle is closer than stop_margin + v * this, s");
DEFINE_double(brake_prefill_worst_lead_decel, 6.0,
              "Assumed emergency decel of an in-path social vehicle for the worst-case check, m/s^2");
DEFINE_double(brake_prefill_max_hold, 30.0,
              "After this long of continuous request, passive reasons pause, s");
DEFINE_double(brake_prefill_pause, 5.0, "How long passive reasons pause after max hold, s");

}  // namespace planning
} // namesapce deepway
