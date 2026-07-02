/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>

#include "locp_controller.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/lookup_table_1d.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"

namespace {

const char* LocpStateName(deepway::safety::LocpState state) {
  switch (state) {
    case deepway::safety::LocpState::OFF:
      return "OFF";
    case deepway::safety::LocpState::MONITORING:
      return "MONITORING";
    case deepway::safety::LocpState::WARNING:
      return "WARNING";
    case deepway::safety::LocpState::ASSIST_READY:
      return "ASSIST_READY";
    case deepway::safety::LocpState::ACTIVE:
      return "ACTIVE";
    case deepway::safety::LocpState::HOLD:
      return "HOLD";
    case deepway::safety::LocpState::RECOVER:
      return "RECOVER";
    case deepway::safety::LocpState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}

const char* RiskLevelName(deepway::safety::RiskLevel risk) {
  switch (risk) {
    case deepway::safety::RiskLevel::NONE:
      return "NONE";
    case deepway::safety::RiskLevel::CAUTION:
      return "CAUTION";
    case deepway::safety::RiskLevel::ATTENTION:
      return "ATTENTION";
    case deepway::safety::RiskLevel::IMMINENT:
      return "IMMINENT";
    case deepway::safety::RiskLevel::CRITICAL:
      return "CRITICAL";
  }
  return "UNKNOWN";
}

}  // namespace

namespace deepway {
namespace safety {

bool LocpController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat obstacle collision prevention init error. ";
    return false;
  }

  side_attention_confirm_cycles_ = std::max<uint32_t>(
      1, config_.locp_side_attention_confirm_cycles());
  side_risk_fall_confirm_cycles_ = std::max<uint32_t>(
      1, config_.locp_side_risk_fall_confirm_cycles());
  const double steering_min_kph =
      config_.locp_steering_min_vehicle_speed();
  const double steering_max_kph =
      config_.locp_steering_max_vehicle_speed();
  steering_speed_config_valid_ =
      std::isfinite(steering_min_kph) && std::isfinite(steering_max_kph) &&
      steering_min_kph >= 0.0 && steering_max_kph > steering_min_kph;
  if (steering_speed_config_valid_) {
    const double steering_speed_range = steering_max_kph - steering_min_kph;
    steering_speed_hysteresis_kph_ = std::max(
        0.0, std::min(config_.locp_speed_hysteresis_kph(),
                      steering_speed_range * 0.5));
  } else {
    steering_speed_hysteresis_kph_ = 0.0;
    AERROR << "invalid locp steering speed window: min_kph="
           << steering_min_kph << " max_kph=" << steering_max_kph
           << "; steering intervention disabled";
  }
  steering_speed_available_ = false;
  steering_intervention_allowed_ = false;
  ResetSideRiskFilters();
  state_machine_.Init(config_);
  AINFO << "locp state machine init success. ";
  AINFO << "locp config: ego_max_acc_limit =" << config_.ego_max_acc_limit();
  AINFO << "ego_soft_brake_decel = " << config_.ego_soft_brake_decel();
  AINFO << "ego_max_brake_decel = " << config_.ego_max_brake_decel();
  AINFO << "lead_max_brake_decel = " << config_.lead_max_brake_decel();
  AINFO << "system_response_time = " << config_.system_response_time();
  AINFO << "vehicle_length = " << config_.vehicle_length();
  AINFO << "safe_distance_buffer = " << config_.safe_distance_buffer();
  AINFO << "warning_time_threshold = " << config_.warning_time_threshold();
  AINFO << "warning_ttc = " << config_.warning_ttc();
  AINFO << "occ_point_x_threshold = " << config_.occ_point_x_threshold();
  AINFO << "occ_point_y_threshold = " << config_.occ_point_y_threshold();
  AINFO << "occ_speed_threshold = " << config_.occ_speed_threshold();
  AINFO << "occ_warning_seq = " << config_.occ_warning_seq();
  AINFO << "occ_control_seq = " << config_.occ_control_seq();
  AINFO << "enable_check_obs_safety = " << config_.enable_check_obs_safety();
  AINFO << "enable_check_occ_safety = " << config_.enable_check_occ_safety();
  AINFO << "imminent_brake_cmd = " << config_.imminent_brake_cmd();
  AINFO << "decelerate_isvalid = " << config_.decelerate_isvalid();
  AINFO << "emergency_brake_required = " << config_.emergency_brake_required();
  AINFO << "enable_locp_function = " << config_.enable_locp_function();
  AINFO << "emergency_steering_required = "
        << config_.emergency_steering_required();
  AINFO << "steering = " << config_.steering();
  AINFO << "steering_isvalid = " << config_.steering_isvalid();
  AINFO << "steering_rate = " << config_.steering_rate();
  AINFO << "active_max_base_sec = " << config_.active_max_base_sec();
  AINFO << "locp_min_vehicle_speed = " << config_.locp_min_vehicle_speed();
  AINFO << "locp_max_vehicle_speed = " << config_.locp_max_vehicle_speed();
  AINFO << "locp_steering_min_vehicle_speed = "
        << config_.locp_steering_min_vehicle_speed();
  AINFO << "locp_steering_max_vehicle_speed = "
        << config_.locp_steering_max_vehicle_speed();
  AINFO << "locp_steering_speed_hysteresis_kph = "
        << steering_speed_hysteresis_kph_;
  AINFO << "locp_speed_hysteresis_kph = "
        << config_.locp_speed_hysteresis_kph();
  AINFO << "locp_enable_confirm_cycles = "
        << config_.locp_enable_confirm_cycles();
  AINFO << "locp_disable_confirm_cycles = "
        << config_.locp_disable_confirm_cycles();
  AINFO << "locp_warning_on_confirm_cycles = "
        << config_.locp_warning_on_confirm_cycles();
  AINFO << "locp_warning_off_confirm_cycles = "
        << config_.locp_warning_off_confirm_cycles();
  AINFO << "locp_side_attention_confirm_cycles = "
        << side_attention_confirm_cycles_;
  AINFO << "locp_side_risk_fall_confirm_cycles = "
        << side_risk_fall_confirm_cycles_;
  AINFO << "hold_duration_sec = " << config_.hold_duration_sec();
  AINFO << "recover_max_sec = " << config_.recover_max_sec();
  AINFO << "max_offset_with_boundary = " << config_.max_offset_with_boundary();
  AINFO << "max_offset_no_boundary = " << config_.max_offset_no_boundary();
  AINFO << "duration_base = " << config_.duration_base();
  AINFO << "duration_speed_factor = " << config_.duration_speed_factor();
  AINFO << "lat_ttc_enter_assit_ready = "
        << config_.lat_ttc_enter_assit_ready();
  AINFO << "lat_distance_enter_assit_ready = "
        << config_.lat_distance_enter_assit_ready();
  AINFO << "lat_distance_exit_hold = " << config_.lat_distance_exit_hold();
  AINFO << "attention_lat_dis = " << config_.attention_lat_dis();
  AINFO << "immient_lat_dis = " << config_.immient_lat_dis();

  const double max_offset_with_boundary = config_.max_offset_with_boundary();
  const double max_offset_no_boundary = config_.max_offset_no_boundary();
  const double duration_base = config_.duration_base();
  const double duration_speed_factor = config_.duration_speed_factor();

  quintic_polynomial_planner_ =
      TrajectoryPlanner(max_offset_with_boundary, max_offset_no_boundary,
                        duration_base, duration_speed_factor);

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  wheel_base_tractor_ = truck_config.tractor_config().wheel_base();
  if (!std::isfinite(wheel_base_tractor_) || wheel_base_tractor_ < 1.0) {
    AERROR << "wheel_base_tractor_ is invalid: " << wheel_base_tractor_
          << ", using default 5.9m";
    wheel_base_tractor_ = 5.9;
  }
  vehicle_width_ = truck_config.tractor_config().width();
  if (!std::isfinite(vehicle_width_) || vehicle_width_ < 1.0) {
    AERROR << "vehicle_width_ is invalid: " << vehicle_width_
          << ", using default 2.5m";
    vehicle_width_ = 2.5;
  }
  AINFO << "locp wheel_base_tractor_ = " << wheel_base_tractor_;
  AINFO << "locp vehicle_width_ = " << vehicle_width_;
  const double dt = 1.0 / FLAGS_safety_loop_rate;
  // constexpr double kTunedKpY = 0.85;
  // constexpr double kTunedKpPsi = 1.35;
  // constexpr double kTunedKdPsi = 0.18;
  constexpr double kTunedKpY = 0.0;
  constexpr double kTunedKpPsi = 0.0;
  constexpr double kTunedKdPsi = 0.0;
  cascade_pid_ =
      CascadePid(wheel_base_tractor_, dt, kTunedKpY, kTunedKpPsi, kTunedKdPsi);

  // Initialize lane manager
  locp_lane_manager_.Init(config_, vehicle_width_);

  AINFO << "locp init success. ";
  return true;
}

void LocpController::ResetSideRiskFilters() {
  left_risk_filter_ = RiskDebounceState{};
  right_risk_filter_ = RiskDebounceState{};
}

RiskLevel LocpController::UpdateSideRisk(
    RiskLevel raw_risk, RiskDebounceState* filter_state) {
  if (raw_risk == filter_state->stable) {
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk >= RiskLevel::IMMINENT &&
      raw_risk > filter_state->stable) {
    filter_state->stable = raw_risk;
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk != filter_state->pending) {
    filter_state->pending = raw_risk;
    filter_state->count = 1;
  } else {
    ++filter_state->count;
  }

  const uint32_t required_cycles =
      raw_risk > filter_state->stable
          ? side_attention_confirm_cycles_
          : side_risk_fall_confirm_cycles_;
  if (filter_state->count >= required_cycles) {
    filter_state->stable = raw_risk;
    filter_state->count = 0;
  }
  return filter_state->stable;
}

double LocpController::ApplySteeringReturnSaturation(
    double steer_cmd_deg, bool active_steering_control,
    double delta_timer, double trajectory_duration,
    double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
    bool* saturated) const {
  if (saturated != nullptr) {
    *saturated = false;
  }

  constexpr double kSteeringReturnSaturationEpsilon = 1e-6;
  const bool trajectory_second_half =
      delta_timer >= 0.5 * trajectory_duration;
  const bool avoid_left =
      intervention_direction > kSteeringReturnSaturationEpsilon;
  const bool avoid_right =
      intervention_direction < -kSteeringReturnSaturationEpsilon;
  const bool steer_left =
      steer_cmd_deg > kSteeringReturnSaturationEpsilon;
  const bool steer_right =
      steer_cmd_deg < -kSteeringReturnSaturationEpsilon;
  const bool right_risk_blocks_return = true; // Temporarily always block return.
      // right_risk >= RiskLevel::ATTENTION;
  const bool left_risk_blocks_return = true; // Temporarily always block return.
      // left_risk >= RiskLevel::ATTENTION;

  if (!(active_steering_control && trajectory_second_half &&
        ((avoid_left && steer_right && right_risk_blocks_return) ||
         (avoid_right && steer_left && left_risk_blocks_return)))) {
    return steer_cmd_deg;
  }

  if (saturated != nullptr) {
    *saturated = true;
  }
  const bool blocked_on_left = avoid_right && steer_left;
  const RiskLevel blocked_side_risk =
      blocked_on_left ? left_risk : right_risk;
  AINFO << "locp steering return saturation: raw_steer_cmd_deg="
        << steer_cmd_deg
        << " saturated_steer_cmd_deg=" << 0.0
        << " delta_timer=" << delta_timer
        << " duration=" << trajectory_duration
        << " intervention_direction="
        << (avoid_left ? "left" : "right")
        << " blocked_risk_side="
        << (blocked_on_left ? "left" : "right")
        << " blocked_side_risk=" << RiskLevelName(blocked_side_risk);
  return 0.0;
}

bool LocpController::UpdateSteeringSpeedAvailability(
    double vehicle_speed_kph) {
  const bool previous_available = steering_speed_available_;
  if (!steering_speed_config_valid_ || !std::isfinite(vehicle_speed_kph)) {
    steering_speed_available_ = false;
  } else {
    const double min_kph = config_.locp_steering_min_vehicle_speed();
    const double max_kph = config_.locp_steering_max_vehicle_speed();
    if (steering_speed_available_) {
      const double disable_min = min_kph - steering_speed_hysteresis_kph_;
      const double disable_max = max_kph + steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph < disable_min || vehicle_speed_kph > disable_max) {
        steering_speed_available_ = false;
      }
    } else {
      const double enable_min = min_kph + steering_speed_hysteresis_kph_;
      const double enable_max = max_kph - steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph >= enable_min && vehicle_speed_kph <= enable_max) {
        steering_speed_available_ = true;
      }
    }
  }

  if (steering_speed_available_ != previous_available) {
    AINFO << "locp steering speed availability changed: available="
          << steering_speed_available_ << " vehicle_speed_kph="
          << vehicle_speed_kph << " min_kph="
          << config_.locp_steering_min_vehicle_speed() << " max_kph="
          << config_.locp_steering_max_vehicle_speed() << " hysteresis_kph="
          << steering_speed_hysteresis_kph_;
  }
  return steering_speed_available_;
}

void LocpController::ResetTrajectoryState() {
  timer_ = 0.0;
  exe_start_time_ = 0.0;
  trajectory_generated_ = false;
  origin_localization_x_ = 0.0;
  origin_localization_y_ = 0.0;
  origin_localization_heading_ = 0.0;
  trajectory_tracking_x_local_ = 0.0;
  trajectory_tracking_y_local_ = 0.0;
  trajectory_tracking_heading_local_ = 0.0;
  trajectory_tracking_last_time_ms_ = 0.0;
  cascade_pid_.Reset();
}

bool LocpController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  if (!config_.enable_locp_function()) {
    AINFO << "skip LocpController by config.";
    return true;
  }

  local_view_ = local_view;
  AINFO << "locp_sequence number: " << safety->header().sequence_num();
  
  // Update lane manager with current sensor data
  locp_lane_manager_.Update(local_view_);
  
  auto locp_safety_level = pnc::SafetyOutput::NO_RISK;
  const auto current_localize_pose = pnc::TruckStateProvider::localize_pose();
  const double steer =
      local_view_.chassis_info->steer_info().steer_angle_actual();
  const double ego_yaw_rate = local_view_.localization->angular_velocity().z();
  const double ego_lateral_acceleration =
      local_view_.localization->linear_acceleration().y();
  const double ego_lateral_speed =
      local_view_.localization->linear_velocity().y();
  AINFO << "steer angle : " << steer * 57.3 << " degree";
  AINFO << "ego speed : " << pnc::TruckStateProvider::speed() * 3.6 << " kph";
  AINFO << "ego yaw rate : " << ego_yaw_rate;
  AINFO << "ego heading : "
        << current_localize_pose.heading << " rad, " <<  current_localize_pose.heading  * 57.3 << " degree";
  AINFO << "ego lateral acceleration : " << ego_lateral_acceleration;
  AINFO << "ego lateral speed : " << ego_lateral_speed;

  if (!local_view_.occ_detection->has_header()) {
    AERROR << "occ polygen is not ready!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    if (!FLAGS_locp_test) {
      return true;
    }
  }

  left_occ_lon_distance_ = 25.0;
  left_occ_lat_distance_ = 10.0;
  right_occ_lon_distance_ = 25.0;
  right_occ_lat_distance_ = -10.0;

  const double kLoopDelay = 1.0 / FLAGS_safety_loop_rate;
  const double kEgoSpeed = std::fabs(pnc::TruckStateProvider::speed());
  const double kSteeringActuationDelay = 0.1;
  const double kErrorToleranceTime = 0.1;
  const double kEgoDistanceInLoop = std::min(kEgoSpeed * 0.06, 1.0);
  const double kLongitudinalForwardPush =
      std::min(kEgoSpeed *
                   (kLoopDelay + kSteeringActuationDelay + kErrorToleranceTime),
               5.0);
  const double kCompensationStep = (kLongitudinalForwardPush - 0.0) / 4.0;

  const double kCycle1CenterX = 0.0;
  const double kCycle1CenterY = 0.0;
  const double kCycle1Radius = 2.5;
  const double kCycle2CenterX = 1.5 + kCompensationStep;
  const double kCycle2CenterY = 0.0;
  const double kCycle2Radius = 2.6;
  const double kCycle3CenterX = 3.0 + 2 * kCompensationStep;
  const double kCycle3CenterY = 0.0;
  const double kCycle3Radius = 2.7;
  const double kCycle4CenterX = 4.5 + 3 * kCompensationStep;
  const double kCycle4CenterY = 0.0;
  const double kCycle4Radius = 2.8;
  const double kCycle5CenterY = 0.0;
  const double kCycle5Radius = 3.0;
  const double kCycle5CenterX = 6.0 + kLongitudinalForwardPush;

  const double kCycle1RadiusSquared = (kCycle1Radius + kEgoDistanceInLoop) *
                                      (kCycle1Radius + kEgoDistanceInLoop);
  const double kCycle2RadiusSquared = (kCycle2Radius + kEgoDistanceInLoop) *
                                      (kCycle2Radius + kEgoDistanceInLoop);
  const double kCycle3RadiusSquared = (kCycle3Radius + kEgoDistanceInLoop) *
                                      (kCycle3Radius + kEgoDistanceInLoop);
  const double kCycle4RadiusSquared = (kCycle4Radius + kEgoDistanceInLoop) *
                                      (kCycle4Radius + kEgoDistanceInLoop);
  const double kCycle5RadiusSquared = (kCycle5Radius + kEgoDistanceInLoop) *
                                      (kCycle5Radius + kEgoDistanceInLoop);

  const auto is_colliding_with_cycle1 =
      [kCycle1CenterX, kCycle1CenterY, kCycle1RadiusSquared](double point_x,
                                                             double point_y) {
        const double dx = point_x - kCycle1CenterX;
        const double dy = point_y - kCycle1CenterY;
        return dx * dx + dy * dy <= kCycle1RadiusSquared;
      };
  const auto is_colliding_with_cycle2 =
      [kCycle2CenterX, kCycle2CenterY, kCycle2RadiusSquared](double point_x,
                                                             double point_y) {
        const double dx = point_x - kCycle2CenterX;
        const double dy = point_y - kCycle2CenterY;
        return dx * dx + dy * dy <= kCycle2RadiusSquared;
      };
  const auto is_colliding_with_cycle3 =
      [kCycle3CenterX, kCycle3CenterY, kCycle3RadiusSquared](double point_x,
                                                             double point_y) {
        const double dx = point_x - kCycle3CenterX;
        const double dy = point_y - kCycle3CenterY;
        return dx * dx + dy * dy <= kCycle3RadiusSquared;
      };
  const auto is_colliding_with_cycle4 =
      [kCycle4CenterX, kCycle4CenterY, kCycle4RadiusSquared](double point_x,
                                                             double point_y) {
        const double dx = point_x - kCycle4CenterX;
        const double dy = point_y - kCycle4CenterY;
        return dx * dx + dy * dy <= kCycle4RadiusSquared;
      };
  const auto is_colliding_with_cycle5 =
      [kCycle5CenterX, kCycle5CenterY, kCycle5RadiusSquared](double point_x,
                                                             double point_y) {
        const double dx = point_x - kCycle5CenterX;
        const double dy = point_y - kCycle5CenterY;
        return dx * dx + dy * dy <= kCycle5RadiusSquared;
      };
  const auto is_colliding_with_front =
      [is_colliding_with_cycle4, is_colliding_with_cycle5](double point_x,
                                                           double point_y) {
        return is_colliding_with_cycle4(point_x, point_y) ||
               is_colliding_with_cycle5(point_x, point_y);
      };

  const double kLateralBoundary = 4.0;
  auto occ_polygons = local_view_.occ_detection->polygons();
  if (occ_polygons.empty()) {
    AINFO << "No OCC detection in road.";
  } else {
    for (const auto& occ_polygon : occ_polygons) {
      for (const auto& occ_point : occ_polygon.points()) {
        const double point_x = occ_point.x();
        const double point_y = occ_point.y();

        if (point_x > 10.0 || point_x < 0.0 ||
            std::fabs(point_y) > kLateralBoundary) {
          continue;
        }
        if (!is_colliding_with_front(point_x, point_y)) {
          continue;
        }

        if (point_y > vehicle_width_ / 2.0) {
          if (point_y < left_occ_lat_distance_) {
            left_occ_lat_distance_ = point_y;
            left_occ_lon_distance_ = point_x;
          }
        } else if (point_y < -1 * vehicle_width_ / 2.0) {
          if (point_y > right_occ_lat_distance_) {
            right_occ_lat_distance_ = point_y;
            right_occ_lon_distance_ = point_x;
          }
        }

        AINFO << "cycle4 collision point x: " << point_x << " y: " << point_y;
      }
    }
  }

  AINFO << "occ summary: left(lat=" << left_occ_lat_distance_
         << ", lon=" << left_occ_lon_distance_ << ") right(lat="
         << right_occ_lat_distance_ << ", lon=" << right_occ_lon_distance_
         << ")";

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "ego_speed_mps: " << ego_speed;

  input_.risk = safety::RiskLevel::NONE;
  input_.v_kph = ego_speed * 3.6;
  input_.turn_signal = false;
  input_.brake_pedal = false;
  input_.lane_boundary_valid = true;
  input_.system_health = true;
  input_.lat_ttc = 5.0;
  input_.right_lat_ttc = 5.0;
  input_.right_lat_dist = right_occ_lat_distance_;

  const auto evaluate_lat_risk = [this](double lateral_clearance) {
    if (lateral_clearance < config_.immient_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < imminent_lat_dis=" << config_.immient_lat_dis();
      return safety::RiskLevel::IMMINENT;
    }
    if (lateral_clearance < config_.attention_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < attention_lat_dis=" << config_.attention_lat_dis();
      return safety::RiskLevel::ATTENTION;
    }
    return safety::RiskLevel::NONE;
  };

  const double left_lateral_clearance =
      left_occ_lat_distance_ - vehicle_width_ / 2.0;
  const double right_lateral_clearance =
      -right_occ_lat_distance_ - vehicle_width_ / 2.0;

  const auto left_raw_risk = evaluate_lat_risk(left_lateral_clearance);
  const auto right_raw_risk = evaluate_lat_risk(right_lateral_clearance);
  const auto left_risk = UpdateSideRisk(left_raw_risk, &left_risk_filter_);
  const auto right_risk = UpdateSideRisk(right_raw_risk, &right_risk_filter_);

  bool dominant_left_side = false;
  if (left_risk != right_risk) {
    dominant_left_side = left_risk > right_risk;
  } else {
    dominant_left_side = left_lateral_clearance <= right_lateral_clearance;
  }

  // Keep obstacle position and intervention direction aligned with the
  // debounced side risk.
  input_.lat_dist = dominant_left_side ? left_occ_lat_distance_
                                       : right_occ_lat_distance_;
  input_.ego_half_width_m = vehicle_width_ * 0.5;

  const double target_obstacle_x =
      dominant_left_side ? left_occ_lon_distance_ : right_occ_lon_distance_;
  const double target_obstacle_y =
      dominant_left_side ? left_occ_lat_distance_ : right_occ_lat_distance_;

  if (left_risk == safety::RiskLevel::IMMINENT &&
      right_risk == safety::RiskLevel::IMMINENT) {
    input_.risk = safety::RiskLevel::ATTENTION;
    AWARN << "bilateral imminent lateral risk detected after debounce; "
             "downgrading controller input to ATTENTION";
  } else {
    input_.risk = (left_risk > right_risk) ? left_risk : right_risk;
  }

  AINFO << "locp lateral summary: ego_speed_kph=" << input_.v_kph
        << " left_clearance=" << left_lateral_clearance
        << " right_clearance=" << right_lateral_clearance
        << " dominant_side=" << (dominant_left_side ? "left" : "right")
        << " lat_dist_to_obstacle=" << input_.lat_dist
        << " left_risk=" << RiskLevelName(left_risk)
        << " right_risk=" << RiskLevelName(right_risk)
        << " input_risk=" << RiskLevelName(input_.risk);

  AINFO << " left_pending=" << RiskLevelName(left_risk_filter_.pending)
        << " left_count=" << left_risk_filter_.count
        << " left_raw_risk=" << RiskLevelName(left_raw_risk)
        << " right_raw_risk=" << RiskLevelName(right_raw_risk)
        << " right_pending=" << RiskLevelName(right_risk_filter_.pending)
        << " right_count=" << right_risk_filter_.count;

  state_machine_.Update(input_, output_);

  // Run LTCP (rear lateral obstacle) manager and log its output for future use.
  ltcp_manager_.Update(*local_view_.safety_related_obstacles);
  ltcp_output_ = ltcp_manager_.output();
  const bool ltcp_bilateral_suppress =
      (ltcp_output_.state == LtcpState::BILATERAL_ACTIVE) ||
      ltcp_output_.both_sides_active;
  const bool ltcp_steering_suppress =
      ltcp_bilateral_suppress || ltcp_output_.ttc_based_suppression;
  if (ltcp_steering_suppress) {
    AWARN << "locp steering suppressed by ltcp rear threat"
          << " ltcp_state=" << static_cast<int>(ltcp_output_.state)
          << " bilateral_suppress=" << ltcp_bilateral_suppress
          << " ttc_based_suppression=" << ltcp_output_.ttc_based_suppression
          << " min_rear_ttc_sec=" << ltcp_output_.min_rear_ttc_sec;
  }
  AINFO << "ltcp output: state=" << static_cast<int>(ltcp_output_.state)
        << " allow_steering=" << ltcp_output_.allow_steering
        << " intervention_direction=" << ltcp_output_.intervention_direction
        << " hmi_alert_type=" << ltcp_output_.hmi_alert_type
        << " both_sides_active=" << ltcp_output_.both_sides_active
        << " ttc_based_suppression=" << ltcp_output_.ttc_based_suppression
        << " min_rear_ttc_sec=" << ltcp_output_.min_rear_ttc_sec
        << " dominant_obs_id=" << ltcp_output_.dominant_obstacle.id
        << " dominant_obs_x=" << ltcp_output_.dominant_obstacle.x_m
        << " dominant_obs_y=" << ltcp_output_.dominant_obstacle.y_m;

  // Negative lat_dist means obstacle on right side; positive means left side.
  const bool obstacle_on_right = (input_.lat_dist < 0.0);
  const double expected_intervention_direction = obstacle_on_right ? 1.0 : -1.0;

  if (output_.state == LocpState::ACTIVE) {
    if (std::fabs(output_.intervention_direction -
                  expected_intervention_direction) > 1e-6) {
      AWARN << "intervention_direction mismatch: state=ACTIVE"
            // input_.lat_dist is signed obstacle y from ego centerline.
            << " lat_dist=" << input_.lat_dist
            << " expected_direction=" << expected_intervention_direction
            << " actual_direction=" << output_.intervention_direction;
    } else {
      AINFO << "intervention_direction check passed: state=ACTIVE"
             << " obstacle_side=" << (obstacle_on_right ? "right" : "left")
             << " direction=" << output_.intervention_direction;
    }
  } else if (std::fabs(output_.intervention_direction) > 1e-6) {
    AWARN << "unexpected nonzero intervention_direction outside ACTIVE"
          << " state=" << static_cast<int>(output_.state)
          // input_.lat_dist is signed obstacle y from ego centerline.
          << " lat_dist=" << input_.lat_dist
          << " direction=" << output_.intervention_direction;
  }

  const bool steering_speed_available =
      UpdateSteeringSpeedAvailability(input_.v_kph);
  const bool entering_active =
      last_state_ != LocpState::ACTIVE && output_.state == LocpState::ACTIVE;
  if (entering_active) {
    steering_intervention_allowed_ = steering_speed_available;
    AINFO << "locp steering speed gate at ACTIVE entry: allowed="
          << steering_intervention_allowed_ << " vehicle_speed_kph="
          << input_.v_kph;
  } else if (output_.state == LocpState::ACTIVE &&
             steering_intervention_allowed_ &&
             !steering_speed_available) {
    steering_intervention_allowed_ = false;
    AWARN << "locp steering disabled for current ACTIVE episode by speed "
             "window: vehicle_speed_kph="
          << input_.v_kph;
    ResetTrajectoryState();
  } else if (output_.state != LocpState::ACTIVE) {
    steering_intervention_allowed_ = false;
  }
  if (output_.state != last_state_) {
    AINFO << "locp state transition: " << LocpStateName(last_state_) << " -> "
          << LocpStateName(output_.state);
    if (last_state_ == LocpState::ACTIVE &&
        output_.state != LocpState::ACTIVE) {
      AINFO << "locp leaving ACTIVE: resetting trajectory state";
      ResetTrajectoryState();
    }
    last_state_ = output_.state;
  }

  AINFO << "locp output state: " << LocpStateName(output_.state)
        << " allow_steering=" << output_.allow_steering
        << " allow_braking=" << output_.allow_braking
        << " intervention_direction=" << output_.intervention_direction;

  const bool turn_light =
      local_view_.chassis_info->vehicle_body_info().left_turn_signal();
  AINFO << "turn_light=" << turn_light;

  const auto desired_d_calibration_points =
      std::vector<std::pair<double, double>>{{10.0, 0.45},
                                             {20.0, 0.38},
                                             {30.0, 0.30},
                                             {40.0, 0.27},
                                             {50.0, 0.25}};
  const auto desired_d_calibration_LUT = LookupTable1D(
      desired_d_calibration_points, LookupTable1D::ExtrapolationMode::kClamp);
  const bool active_locp_control = output_.state == LocpState::ACTIVE;
  const bool active_steering_control =
      active_locp_control && steering_intervention_allowed_;
  double debug_desired_d = 0.0;
  double debug_delta_timer = 0.0;
  double debug_duration = 0.0;
  double debug_y_ref = 0.0;
  double debug_ay_ref = 0.0;
  double debug_y_local = 0.0;
  double debug_heading_local = 0.0;
  double debug_pre_clamp_deg = 0.0;
  double debug_post_clamp_deg = 0.0;
  int zero_reason_code = 9;

  if (active_locp_control || (turn_light && FLAGS_locp_test)) {
    const double y0 = 0.0;
    const double vy0 = 0.0;
    const double ay0 = 0.0;
    double desired_d = desired_d_calibration_LUT.Lookup(input_.v_kph);

    if (output_.intervention_direction < 0) {
      desired_d = -desired_d;
    }
    debug_desired_d = desired_d;
    AINFO << "locp trajectory request: desired_direction="
          << (output_.intervention_direction > 0 ? "left" : "right")
          << " desired_d=" << desired_d;
    const auto& v_kph = input_.v_kph;
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    const bool boundary_valid = lane_bounds.valid && !lane_bounds.disable_limit;
    const double max_left_allowed =
      boundary_valid ? lane_bounds.max_left_allowed_m : 0.35;
    const double max_right_allowed =
      boundary_valid ? lane_bounds.max_right_allowed_m : 0.35;
    if (lane_bounds.disable_limit) {
      AINFO << "locp trajectory bounds disabled: all lane center c0 are far from ego";
    }
    AINFO << "locp planner bounds: boundary_valid=" << boundary_valid
        << " max_left_allowed=" << max_left_allowed
        << " max_right_allowed=" << max_right_allowed;
    const bool should_generate_trajectory =
        (active_steering_control && entering_active) ||
        (turn_light && FLAGS_locp_test && !trajectory_generated_);
    if (should_generate_trajectory) {
      if (!quintic_polynomial_planner_.GenerateTrajectory(
              y0, vy0, ay0, desired_d, v_kph, boundary_valid, max_left_allowed,
              max_right_allowed)) {
        AERROR << "quintic_polynomial_planner failed ! ";
        return false;
      }

      AINFO << "locp trajectory generated: duration="
            << quintic_polynomial_planner_.GetDuration() << " target_offset="
            << quintic_polynomial_planner_.GetTargetOffset();
      AINFO << "planned trajectory follows below";
      quintic_polynomial_planner_.TrajectoryDebug();
      trajectory_generated_ = true;
      exe_start_time_ = pnc::Time::NowInMilliSeconds();

      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      origin_localization_x_ = localize_pose.x;
      origin_localization_y_ = localize_pose.y;
      origin_localization_heading_ = localize_pose.heading;
      trajectory_tracking_x_local_ = 0.0;
      trajectory_tracking_y_local_ = 0.0;
      trajectory_tracking_heading_local_ = 0.0;
      trajectory_tracking_last_time_ms_ = exe_start_time_;
      AINFO << "locp trajectory origin localization: x=" << origin_localization_x_
             << " y=" << origin_localization_y_ << " heading="
             << origin_localization_heading_ * 57.3 << " degree";

    }

    double steer_cmd_deg = 0.0;
    bool steer_cmd_degraded = false;
    if (!trajectory_generated_) {
      if (active_locp_control && !active_steering_control) {
        AINFO << "locp ACTIVE steering inhibited by speed window: "
                 "publishing invalid zero steering";
        zero_reason_code = 7;
      } else if (active_steering_control) {
        AINFO << "locp ACTIVE without a fresh trajectory: publishing zero "
                 "steering until next ACTIVE entry";
        zero_reason_code = 2;
      } else if (turn_light && FLAGS_locp_test) {
        AINFO << "locp test mode without trajectory: publishing zero steering";
        zero_reason_code = 2;
      }
      steer_cmd_degraded = true;
    }

    double delta_timer = 0.0;
    if (trajectory_generated_) {
      const double now = pnc::Time::NowInMilliSeconds();
      delta_timer = (now - exe_start_time_) / 1000.0;
      debug_delta_timer = delta_timer;
      debug_duration = quintic_polynomial_planner_.GetDuration();
      AINFO << "locp trajectory timer: " << delta_timer << " s";
    }
    if (delta_timer > quintic_polynomial_planner_.GetDuration()) {
      AWARN << "locp trajectory expired after " << delta_timer
            << " s; publishing zero steering for the rest of this ACTIVE "
               "episode";
      ResetTrajectoryState();
      steer_cmd_degraded = true;
      zero_reason_code = 3;
    }

    double y_ref = 0.0;
    double ay_ref = 0.0;
    double vy_ref = 0.0;
    if (!steer_cmd_degraded && trajectory_generated_ &&
        !quintic_polynomial_planner_.GetReference(delta_timer, y_ref, vy_ref,
                                                  ay_ref)) {
      AWARN << "locp failed to get trajectory reference at t=" << delta_timer
            << "; publishing zero steering for the rest of this ACTIVE episode";
      ResetTrajectoryState();
      steer_cmd_degraded = true;
      zero_reason_code = 4;
    }

    if (!steer_cmd_degraded && trajectory_generated_) {
      debug_y_ref = y_ref;
      debug_ay_ref = ay_ref;
      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      double x_local = localize_pose.x;
      double y_local = localize_pose.y;
      AINFO << "current localization: x=" << localize_pose.x << " y=" << localize_pose.y
             << " heading=" << localize_pose.heading * 57.3 << " degree";
      const double heading_local = pnc::NormalizeAngle(
          localize_pose.heading - origin_localization_heading_);
      const double tracking_now_ms = pnc::Time::NowInMilliSeconds();
      double tracking_dt =
          (tracking_now_ms - trajectory_tracking_last_time_ms_) / 1000.0;
      if (tracking_dt <= 0.0 || tracking_dt > 1.0) {
        tracking_dt = 1.0 / static_cast<double>(FLAGS_safety_loop_rate);
      }
      const double heading_delta = pnc::NormalizeAngle(
          heading_local - trajectory_tracking_heading_local_);
      const double heading_mid = pnc::NormalizeAngle(
          trajectory_tracking_heading_local_ + 0.5 * heading_delta);
      trajectory_tracking_x_local_ +=
          ego_speed * tracking_dt * std::cos(heading_mid);
      trajectory_tracking_y_local_ +=
          ego_speed * tracking_dt * std::sin(heading_mid);
      trajectory_tracking_heading_local_ = heading_local;
      trajectory_tracking_last_time_ms_ = tracking_now_ms;
      x_local = trajectory_tracking_x_local_;
      y_local = trajectory_tracking_y_local_;
      AINFO << "locp integrated tracking state: x_local=" << x_local
             << " y_local=" << y_local
             << " heading_local=" << heading_local
             << " dt=" << tracking_dt
             << " ego_speed=" << ego_speed;
      AINFO << "trajectory tracking state: y_local=" << y_local
             << " heading_local=" << heading_local;
      debug_y_local = y_local;
      debug_heading_local = heading_local;

      const double steer_cmd = cascade_pid_.Compute(y_ref, ay_ref, y_local,
                                                    heading_local, ego_speed);

      timer_ += (1.0 / static_cast<double>(FLAGS_safety_loop_rate));
      AINFO << "trajectory ref: timer=" << timer_ << " y_ref=" << y_ref
             << " ay_ref=" << ay_ref;

      steer_cmd_deg = steer_cmd * 1424.5;
      debug_pre_clamp_deg = steer_cmd_deg;
      bool steering_return_saturated = false;
      steer_cmd_deg = ApplySteeringReturnSaturation(
          steer_cmd_deg, active_steering_control, delta_timer,
          quintic_polynomial_planner_.GetDuration(),
          output_.intervention_direction, left_risk, right_risk,
          &steering_return_saturated);
      steer_cmd_deg = pnc::Clamp(steer_cmd_deg,
                                 -config_.steering_rate() * 0.5,
                                 config_.steering_rate() * 0.5);
      debug_post_clamp_deg = steer_cmd_deg;
      if (std::fabs(steer_cmd_deg) > 1e-6) {
        zero_reason_code = 0;
      } else if (steering_return_saturated) {
        zero_reason_code = 6;
      } else if (std::fabs(debug_pre_clamp_deg) > 1e-6) {
        zero_reason_code = 5;
      }
    }

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    locp_safety_level = pnc::SafetyOutput::IMMINENT_BRAKE;

    if (FLAGS_locp_test == false) {
      if (active_steering_control) {
        safety->set_emergency_steering_required(true);
        safety->set_steering(steer_cmd_deg);
        safety->set_steering_rate(config_.steering_rate());
        safety->set_steering_isvalid(true);
      } else {
        safety->set_emergency_steering_required(false);
        safety->set_steering(0.0);
        safety->set_steering_rate(0.0);
        safety->set_steering_isvalid(false);
      }
    } else {
      safety->set_emergency_steering_required(true);
      safety->set_steering(config_.steering());
      safety->set_steering_rate(config_.steering_rate());
      safety->set_steering_isvalid(true);
    }

    if (output_.allow_braking) {
      locp_safety_level = pnc::SafetyOutput::CRITICAL;
      safety->set_risk_level(pnc::SafetyOutput::CRITICAL);
      safety->set_emergency_brake_required(config_.emergency_brake_required());
      safety->set_decelerate(config_.imminent_brake_cmd());
      safety->set_decelerate_isvalid(config_.decelerate_isvalid());
      AINFO << "locp combined command: steering plus braking enabled";
    }

  } else if (output_.warning_active) {
    AWARN << "locp lateral warning: steering inhibited, holding warning output";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    locp_safety_level = pnc::SafetyOutput::WARNING;
    ResetTrajectoryState();
    zero_reason_code = 1;
  } else {
    AINFO << "locp no lateral risk";
    locp_safety_level = pnc::SafetyOutput::NO_RISK;
    ResetTrajectoryState();
    zero_reason_code = 1;
  }
  // reset to WARNING if currently in RECOVER and risk is IMMINENT_BRAKE and speed is above threshold.
  constexpr double kRecoverImminentBrakeSpeedThresholdKph = 5.0;
  if ((output_.state == LocpState::RECOVER) &&
      (input_.v_kph > kRecoverImminentBrakeSpeedThresholdKph)) {
    AINFO << "locp RECOVER override: publishing warning with steering "
             "request disabled";
    if (safety->risk_level() > pnc::SafetyOutput::WARNING) {
      AINFO << "locp RECOVER override: overriding risk level "
            << safety->risk_level() << " -> WARNING";
      safety->set_risk_level(pnc::SafetyOutput::WARNING);
    }
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }

  debug_post_clamp_deg = safety->steering();

  auto* locp_debug = safety->mutable_safety_control_debug();
  // reserved_10 decode (three-stage):
  // Highest digits (lat_bucket): value / 100000000
  //   latBucket (1..1999 for valid inputs: range [-9.99, +9.99] with 0.01m precision)
  //   lat_dist = latBucket / 100.0 - 10.0
  // Middle 3 digits (v_kph_bucket): (value / 100000) % 1000
  //   v_kph bucket in 0.1kph: range [0, 990] from clamp(v_kph, 0.0, 99.0)
  //   v_kph = v_kph_bucket / 10.0
  // Low 5 digits (legacy5): value % 100000
  //   reason = legacy5 / 10000
  //   state = (legacy5 % 10000) / 1000
  //   level = (legacy5 % 1000) / 10
  //   dirCode = legacy5 % 10 (0=neutral, 1=left, 2=right)
  int planner_dir_code = 0;
  if (output_.intervention_direction > 0.0) {
    planner_dir_code = 1;
  } else if (output_.intervention_direction < 0.0) {
    planner_dir_code = 2;
  }
  const int locp_state_code = static_cast<int>(output_.state);

  locp_debug->set_reserved_1(debug_y_ref);
  locp_debug->set_reserved_2(debug_delta_timer);
  locp_debug->set_reserved_3(debug_y_local);
  locp_debug->set_reserved_4(steer * 57.3);
  locp_debug->set_reserved_5(ego_yaw_rate);
  locp_debug->set_reserved_6(debug_ay_ref);
  locp_debug->set_reserved_7(ego_lateral_acceleration);
  locp_debug->set_reserved_8(target_obstacle_x);
  locp_debug->set_reserved_9(target_obstacle_y);

  // Pack legacy fields (reason, state, level, direction)
  const int legacy5 = zero_reason_code * 10000 + locp_state_code * 1000 +
                      static_cast<int>(locp_safety_level) * 10 +
                      planner_dir_code;

  // Encode lat_dist in high digits: clamp to [-9.99, 9.99] with 0.01m precision
  const double clamped_lat_dist =
      std::max(-9.99, std::min(9.99, input_.lat_dist));
  const int lat_bucket = static_cast<int>(
      std::round((clamped_lat_dist + 10.0) * 100.0));
    const double clamped_v_kph = std::max(0.0, std::min(99.0, input_.v_kph));
    const int v_kph_bucket =
      static_cast<int>(std::round(clamped_v_kph * 10.0));
    const long long packed_reserved_10 =
      static_cast<long long>(lat_bucket) * 100000000LL +
      static_cast<long long>(v_kph_bucket) * 100000LL + legacy5;

  locp_debug->set_reserved_10(static_cast<double>(packed_reserved_10));

  // ADEBUG << "locp reserved_10 packing: lat_dist=" << input_.lat_dist
  //        << " clamped=" << clamped_lat_dist
    //        << " v_kph=" << input_.v_kph
    //        << " v_kph_clamped=" << clamped_v_kph
  //        << " lat_bucket=" << lat_bucket
    //        << " v_kph_bucket=" << v_kph_bucket
  //        << " legacy5=" << legacy5
  //        << " packed=" << packed_reserved_10;

  AINFO << "locp steering command: steer_cmd_deg=" << safety->steering();
  AINFO << "locp risk_level: " << locp_safety_level
        << " ,emergency_steering_required: "
        << safety->emergency_steering_required();
  // ltcp_steering_suppress == true 
  safety->set_emergency_steering_required(
      safety->emergency_steering_required() && !ltcp_steering_suppress);
   AINFO << "locp final emergency_steering_required after ltcp check: "
         << safety->emergency_steering_required();
  safety->set_steering(
      ltcp_steering_suppress ? 0.0 : safety->steering());
  safety->set_steering_isvalid(safety->steering_isvalid() && !ltcp_steering_suppress);
   AINFO << "locp final emergency_steering_required after ltcp check: "
         << safety->emergency_steering_required();       
  if (FLAGS_allow_steering == false) {
    safety->set_steering(0.0);
    safety->set_steering_isvalid(false);
  }
  return true;
}

pnc::SafetyOutput::RiskLevel LocpController::ComputeRisk() {
  return pnc::SafetyOutput::NO_RISK;
}

void LocpController::GenerateTrajectory() {}

void LocpController::Reset() {
  state_machine_.Reset();
  ResetSideRiskFilters();
  steering_speed_available_ = false;
  steering_intervention_allowed_ = false;
  last_state_ = LocpState::OFF;
  ResetTrajectoryState();
}

}  // namespace safety
}  // namespace deepway
