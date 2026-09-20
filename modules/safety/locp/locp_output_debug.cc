/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "../locp_controller.h"

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety {

// =============================================================================
// Stage 7: Post-process — overlay blend, frame rate limit,
// allow-steering gate and persistent obstacle-side clamp.
// =============================================================================

void LocpController::PostProcessOutput(const LocpRiskAssessment& risk,
                                       const LocpSteeringResult& steering,
                                       pnc::SafetyOutput* safety) {
  const bool active_locp_control = steering.active_locp_control;
  const RiskLevel left_risk = risk.left;
  const RiskLevel right_risk = risk.right;

  // Non-ACTIVE branches: reset and clear steering output.
  if (!active_locp_control) {
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }

  // ---- Frame-to-frame steering rate limit ----
  // Enforce steering_rate (180°/s) as a per-frame delta cap (18°/frame @ 10Hz).
  // Skip the limit when emergency_steering_required transitions from true
  // to false (ACTIVE exit) — allow direct drop to zero.
  const bool current_emergency_valid =
      safety->emergency_steering_required() && safety->steering_isvalid();
  const bool emergency_just_dropped =
      last_emergency_steering_valid_ && !current_emergency_valid;

  if (!emergency_just_dropped && current_emergency_valid) {
    // Normal LOCP output rate limit: 25°/frame.
    // The rapid pull-back (100°/frame) on entering_active is handled
    // in GenerateSteeringCommand before this point.
    constexpr double kMaxSteerDeltaDeg = 25.0;
    const double clamped = pnc::Clamp(
        safety->steering(),
        last_output_steer_cmd_deg_ - kMaxSteerDeltaDeg,
        last_output_steer_cmd_deg_ + kMaxSteerDeltaDeg);
    if (std::fabs(clamped - safety->steering()) > 1e-6) {
      AINFO << "locp steering rate limit: clamped " << safety->steering()
            << " -> " << clamped << " (max_delta=" << kMaxSteerDeltaDeg
            << "deg, last_output=" << last_output_steer_cmd_deg_ << "deg)";
      safety->set_steering(clamped);
    }
  }
  last_emergency_steering_valid_ = current_emergency_valid;
  last_output_steer_cmd_deg_ = safety->steering();

  AINFO << "locp steering command: steer_cmd_deg=" << safety->steering();
  AINFO << "locp risk_level: " << debug_data_.safety_level
        << " ,emergency_steering_required: "
        << safety->emergency_steering_required();
  AINFO << "locp final steering: steer_cmd_deg="
        << safety->steering() << " steering_isvalid="
        << safety->steering_isvalid();
  if (FLAGS_allow_steering == false) {
    ResetSteeringReturnState();
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }

  // Persistent obstacle-side safety clamp: prevent the final steering
  // from turning toward the obstacle side while the risk is still IMMINENT.
  {
    constexpr double kPersistentClampEpsilon = 1e-6;
    const double current_steer = safety->steering();
    if (right_risk >= RiskLevel::IMMINENT &&
        current_steer < -kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp: blocking steer=" << current_steer
            << " toward right obstacle (right_risk=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    } else if (left_risk >= RiskLevel::IMMINENT &&
               current_steer > kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp: blocking steer=" << current_steer
            << " toward left obstacle (left_risk=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    }
    // Also check LTCP brake risk.  The OCC risk (right_risk/left_risk)
    // can report NONE while LTCP says IMMINENT during close-quarters
    // following (occ grid prediction vs 5-circle distances diverge).
    // In this case the persistent clamp based on OCC alone misses the
    // obstacle, so we additionally check the LTCP brake risk and block
    // steering toward the obstacle side as determined by
    // intervention_direction.
    if (risk.ltcp_brake >= RiskLevel::IMMINENT &&
        output_.intervention_direction > kPersistentClampEpsilon &&
        current_steer < -kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp (LTCP): blocking steer="
            << current_steer
            << " toward right obstacle (ltcp_brake=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    } else if (risk.ltcp_brake >= RiskLevel::IMMINENT &&
               output_.intervention_direction < -kPersistentClampEpsilon &&
               current_steer > kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp (LTCP): blocking steer="
            << current_steer
            << " toward left obstacle (ltcp_brake=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    }
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    if (lane_bounds.valid && !lane_bounds.disable_limit) {
      const double clamp_m =
          config_.locp_hard_boundary_steering_clamp_clearance_m();
      if (lane_bounds.max_left_allowed_m < clamp_m &&
          current_steer > kPersistentClampEpsilon) {
        AWARN << "locp hard boundary clamp: blocking steer="
              << current_steer
              << " toward left hard boundary (max_left_allowed="
              << lane_bounds.max_left_allowed_m << "m, state="
              << LocpStateName(output_.state) << ")";
        safety->set_steering(0.0);
      } else if (lane_bounds.max_right_allowed_m < clamp_m &&
                 current_steer < -kPersistentClampEpsilon) {
        AWARN << "locp hard boundary clamp: blocking steer="
              << current_steer
              << " toward right hard boundary (max_right_allowed="
              << lane_bounds.max_right_allowed_m << "m, state="
              << LocpStateName(output_.state) << ")";
        safety->set_steering(0.0);
      }
    }
  }
}

// =============================================================================
// Stage 8: Write debug output.
// =============================================================================

void LocpController::WriteDebugOutput(pnc::SafetyOutput* safety) {
  debug_data_.vehicle_speed_kph = input_.v_kph;
  debug_data_.lat_dist = input_.lat_dist;
  WriteLocpDebug(safety, debug_data_);
}

void LocpController::WriteLocpEnvelopeDebug(
    pnc::SafetyOutput* safety,
    const std::vector<EgoPredictedState>& predicted_states) const {
  if (safety == nullptr || predicted_states.empty()) {
    return;
  }

  auto* locp_debug = safety->mutable_locp_debug();
  locp_debug->clear_left_swath_points();
  locp_debug->clear_right_swath_points();
  locp_debug->clear_fill_left_swath_points();
  locp_debug->clear_fill_right_swath_points();
  locp_debug->clear_overlap_points();
  locp_debug->clear_collision_circle5_points();

  const double lateral_offset =
      0.5 * vehicle_width_ + config_.locp_envelope_lateral_margin_m();
  const double half_vehicle_length = 0.5 * vehicle_length_;
  constexpr double kMinimumFrontExtensionM = 1.0;
  const auto& first_state = predicted_states.front();
  const double first_cosine = std::cos(first_state.heading_rad);
  const double first_sine = std::sin(first_state.heading_rad);
  const double first_center_x =
      first_state.rear_axle_x + rear_axle_to_center_ * first_cosine;
  const double first_center_y =
      first_state.rear_axle_y + rear_axle_to_center_ * first_sine;
  const double start_rear_center_x =
      first_center_x - half_vehicle_length * first_cosine;
  const double start_rear_center_y =
      first_center_y - half_vehicle_length * first_sine;

  auto add_swath_points = [lateral_offset](
      double center_x, double center_y, double sine, double cosine,
      auto* left_points, auto* right_points) {
    auto* left_point = left_points->Add();
    left_point->set_x(center_x - lateral_offset * sine);
    left_point->set_y(center_y + lateral_offset * cosine);

    auto* right_point = right_points->Add();
    right_point->set_x(center_x + lateral_offset * sine);
    right_point->set_y(center_y - lateral_offset * cosine);
  };

  auto add_full_front_points = [&](const EgoPredictedState& state) {
    const double cosine = std::cos(state.heading_rad);
    const double sine = std::sin(state.heading_rad);
    const double center_x =
        state.rear_axle_x + rear_axle_to_center_ * cosine;
    const double center_y =
        state.rear_axle_y + rear_axle_to_center_ * sine;
    const double front_center_x = center_x + half_vehicle_length * cosine;
    const double front_center_y = center_y + half_vehicle_length * sine;
    add_swath_points(front_center_x, front_center_y, sine, cosine,
                     locp_debug->mutable_left_swath_points(),
                     locp_debug->mutable_right_swath_points());
    return std::pair<double, double>(front_center_x, front_center_y);
  };

  auto add_fill_front_points = [&](const EgoPredictedState& state) {
    const double cosine = std::cos(state.heading_rad);
    const double sine = std::sin(state.heading_rad);
    const double center_x =
        state.rear_axle_x + rear_axle_to_center_ * cosine;
    const double center_y =
        state.rear_axle_y + rear_axle_to_center_ * sine;
    const double front_center_x = center_x + half_vehicle_length * cosine;
    const double front_center_y = center_y + half_vehicle_length * sine;
    add_swath_points(front_center_x, front_center_y, sine, cosine,
                     locp_debug->mutable_fill_left_swath_points(),
                     locp_debug->mutable_fill_right_swath_points());
    return std::pair<double, double>(front_center_x, front_center_y);
  };

  add_swath_points(start_rear_center_x, start_rear_center_y,
                   first_sine, first_cosine,
                   locp_debug->mutable_left_swath_points(),
                   locp_debug->mutable_right_swath_points());

  double last_full_front_center_x = start_rear_center_x;
  double last_full_front_center_y = start_rear_center_y;
  for (const auto& state : predicted_states) {
    const auto front_center = add_full_front_points(state);
    last_full_front_center_x = front_center.first;
    last_full_front_center_y = front_center.second;
  }

  const double minimum_swath_length_m =
      vehicle_length_ + kMinimumFrontExtensionM;
  const double current_full_swath_length_m =
      (last_full_front_center_x - start_rear_center_x) * first_cosine +
      (last_full_front_center_y - start_rear_center_y) * first_sine;
  if (current_full_swath_length_m < minimum_swath_length_m) {
    const double extended_front_center_x =
        start_rear_center_x + minimum_swath_length_m * first_cosine;
    const double extended_front_center_y =
        start_rear_center_y + minimum_swath_length_m * first_sine;
    add_swath_points(extended_front_center_x, extended_front_center_y,
                     first_sine, first_cosine,
                     locp_debug->mutable_left_swath_points(),
                     locp_debug->mutable_right_swath_points());
  }

  const double ttc_threshold_sec = collision_ttc_threshold_sec_;
  add_fill_front_points(first_state);
  bool added_ttc_terminal = first_state.relative_time_sec >= ttc_threshold_sec;
  for (size_t index = 1; index < predicted_states.size(); ++index) {
    const auto& previous = predicted_states[index - 1];
    const auto& current = predicted_states[index];
    if (current.relative_time_sec < ttc_threshold_sec) {
      add_fill_front_points(current);
      continue;
    }

    EgoPredictedState terminal_state = current;
    const double time_span = current.relative_time_sec - previous.relative_time_sec;
    if (time_span > 1e-6 && previous.relative_time_sec < ttc_threshold_sec) {
      const double ratio =
          (ttc_threshold_sec - previous.relative_time_sec) / time_span;
      terminal_state.relative_time_sec = ttc_threshold_sec;
      terminal_state.rear_axle_x =
          previous.rear_axle_x + ratio * (current.rear_axle_x - previous.rear_axle_x);
      terminal_state.rear_axle_y =
          previous.rear_axle_y + ratio * (current.rear_axle_y - previous.rear_axle_y);
      terminal_state.heading_rad = pnc::NormalizeAngle(
          previous.heading_rad + ratio * pnc::NormalizeAngle(
              current.heading_rad - previous.heading_rad));
    }
    add_fill_front_points(terminal_state);
    added_ttc_terminal = true;
    break;
  }
  if (!added_ttc_terminal && predicted_states.size() > 1U) {
    add_fill_front_points(predicted_states.back());
  }

  const auto& fill_left_points = locp_debug->fill_left_swath_points();
  const double fill_end_x = fill_left_points.empty()
                                ? start_rear_center_x
                                : fill_left_points.Get(fill_left_points.size() - 1).x();
  const double fill_end_y = fill_left_points.empty()
                                ? start_rear_center_y
                                : fill_left_points.Get(fill_left_points.size() - 1).y();
  const double minimum_fill_front_x =
      first_center_x + (half_vehicle_length + kMinimumFrontExtensionM) * first_cosine;
  const double minimum_fill_front_y =
      first_center_y + (half_vehicle_length + kMinimumFrontExtensionM) * first_sine;
  const double fill_length_from_rear_m =
      (fill_end_x - start_rear_center_x) * first_cosine +
      (fill_end_y - start_rear_center_y) * first_sine;
  if (fill_length_from_rear_m < minimum_swath_length_m) {
    add_swath_points(minimum_fill_front_x, minimum_fill_front_y,
                     first_sine, first_cosine,
                     locp_debug->mutable_fill_left_swath_points(),
                     locp_debug->mutable_fill_right_swath_points());
  }

  locp_debug->set_envelope_valid(
      locp_debug->left_swath_points_size() >= 2 &&
      locp_debug->right_swath_points_size() >= 2);
  locp_debug->set_fill_valid(
      locp_debug->fill_left_swath_points_size() >= 2 &&
      locp_debug->fill_right_swath_points_size() >= 2);
}

void LocpController::WriteLocpDebug(
    pnc::SafetyOutput* safety, const LocpDebugData& data) const {
  auto* debug = safety->mutable_safety_control_debug();
  int direction_code = 0;
  if (output_.intervention_direction > 0.0) {
    direction_code = 1;
  } else if (output_.intervention_direction < 0.0) {
    direction_code = 2;
  }
  const int legacy5 =
      data.zero_reason_code * 10000 + static_cast<int>(output_.state) * 1000 +
      static_cast<int>(data.safety_level) * 10 + direction_code;
  const int lat_bucket = static_cast<int>(std::round(
      (pnc::Clamp(data.lat_dist, -9.99, 9.99) + 10.0) * 100.0));
  const int speed_bucket = static_cast<int>(
      std::round(pnc::Clamp(data.vehicle_speed_kph, 0.0, 99.0) * 10.0));
  const long long packed_reserved_10 =
      static_cast<long long>(lat_bucket) * 100000000LL +
      static_cast<long long>(speed_bucket) * 100000LL + legacy5;

  // Keep delta timer readable to legacy tools while encoding curvature in
  // lower decimal digits: 1 ms timer and 1e-6 1/m curvature resolution.
  const long long delta_ms = static_cast<long long>(std::llround(
      pnc::Clamp(data.delta_timer, 0.0, 3.0) * 1000.0));
  const long long curvature_code = static_cast<long long>(std::llround(
      pnc::Clamp(data.curvature_output.curvature_1pm, -1.0, 1.0) *
      1000000.0)) + 1000000LL;
  const double encoded_timer_curvature =
      static_cast<double>(delta_ms) / 1000.0 +
      static_cast<double>(curvature_code) / 10000000000.0;

  if (FLAGS_enable_locp_curvature_calibration_debug) {
    debug->set_reserved_1(data.predicted_ttc_sec);
    debug->set_reserved_2(data.curvature_output.curvature_1pm);
    debug->set_reserved_3(data.ego_speed_mps);
    debug->set_reserved_4(data.localization_x);
    debug->set_reserved_5(data.localization_y);
    debug->set_reserved_6(data.localization_heading);
    debug->set_reserved_7(data.steering_angle_deg);
    debug->set_reserved_8(data.yaw_rate_rad_per_s);
    debug->set_reserved_9(data.curvature_output.steering_curvature_1pm);
    debug->set_reserved_10(
        data.curvature_output.filtered_yaw_rate_curvature_1pm);
    return;
  }

  debug->set_reserved_1(data.predicted_ttc_sec);
  debug->set_reserved_2(encoded_timer_curvature);
  debug->set_reserved_3(data.y_local);
  debug->set_reserved_4(data.steering_angle_deg);
  debug->set_reserved_5(data.yaw_rate_rad_per_s);
  debug->set_reserved_6(data.ay_ref);
  debug->set_reserved_7(data.ego_lateral_acceleration);
  debug->set_reserved_8(data.target_obstacle_x);
  debug->set_reserved_9(data.target_obstacle_y);
  debug->set_reserved_10(static_cast<double>(packed_reserved_10));
}

}  // namespace safety
}  // namespace deepway
