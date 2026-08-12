/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/path_optimizer/target_lane_convergence_decider.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {
namespace {

constexpr double kMinLateralSpeed = 0.2;
constexpr double kRapidMaxTlc = 1.0;
constexpr double kRapidMaxAbsL = 1.5;
constexpr double kRapidMaxAbsTheta = 0.45;
constexpr double kMinEffectiveCurvature = 0.02;
constexpr double kMaxEffectiveCurvature = 0.1;
constexpr double kRapidModeHoldTime = 1.0;

bool IsFiniteInput(const TargetLaneConvergenceDecider::Input& input) {
  return std::isfinite(input.projected_l) &&
         std::isfinite(input.stitching_frenet_l) &&
         std::isfinite(input.theta_error) &&
         std::isfinite(input.kappa) &&
         std::isfinite(input.speed);
}

}  // namespace

TargetLaneConvergenceDecider::TargetLaneConvergenceDecider()
    : rapid_replan_scale_floor_lut_({{0.0, 1.0}, {1.0, 1.0}}),
      rapid_l_convergence_rate_lut_({{0.0, 200.0}, {1.0, 200.0}}),
      guided_replan_scale_floor_lut_({{0.0, 0.0}, {1.0, 0.0}}),
      guided_l_convergence_rate_lut_({{0.0, 0.0}, {1.0, 0.0}}) {}

TargetLaneConvergenceDecider::Result TargetLaneConvergenceDecider::Update(
    const Input& input) {
  Result result;
  result.reference_line_switched =
      IsReferenceLineSwitched(input.current_reference_line_id);
  if (!result.reference_line_switched &&
      GetActiveRapidResult(&result)) {
    UpdateReferenceLineId(input.current_reference_line_id);
    return result;
  }

  if (!IsFiniteInput(input)) {
    ADEBUG << "Target lane convergence invalid input. current_id="
           << input.current_reference_line_id;
    UpdateReferenceLineId(input.current_reference_line_id);
    return result;
  }

  result.lateral_offset =
      input.has_stitching_frenet_l ? input.stitching_frenet_l
                                   : input.projected_l;
  result.theta_error = input.theta_error;
  result.kappa = input.kappa;
  result.lateral_speed = input.speed * std::sin(input.theta_error);
  result.closing = result.lateral_offset * result.lateral_speed < 0.0;
  result.tlc = std::fabs(result.lateral_offset) /
      std::max(std::fabs(result.lateral_speed), kMinLateralSpeed);
  result.curvature_direction_match =
      IsCurvatureDirectionMatched(result.lateral_offset, result.kappa);

  if (result.reference_line_switched) {
    if (IsRapidConvergence(result)) {
      result.mode = TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE;
    } else if (IsGuidedConvergence(result)) {
      result.mode = TargetLaneConvergenceMode::GUIDED_CONVERGENCE_MODE;
    } else {
      result.mode = TargetLaneConvergenceMode::DAMPED_CONVERGENCE_MODE;
    }
    result.active = true;
    FillCompensation(&result);
    if (result.mode == TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE) {
      active_rapid_result_ = result;
      active_rapid_mode_end_time_ =
          pnc::Time::NowInSeconds() + kRapidModeHoldTime;
    }
    ADEBUG << "Target lane convergence mode. last_id="
           << last_reference_line_id_
           << ", current_id=" << input.current_reference_line_id
           << ", mode=" << static_cast<int>(result.mode)
           << ", l=" << result.lateral_offset
           << ", theta_error=" << result.theta_error
           << ", kappa=" << result.kappa
           << ", lateral_speed=" << result.lateral_speed
           << ", tlc=" << result.tlc
           << ", closing=" << result.closing
           << ", curvature_direction_match="
           << result.curvature_direction_match
           << ", replan_scale_floor=" << result.replan_scale_floor
           << ", l_convergence_rate=" << result.l_convergence_rate;
  }

  UpdateReferenceLineId(input.current_reference_line_id);
  return result;
}

bool TargetLaneConvergenceDecider::GetActiveRapidResult(
    Result* const result) const {
  if (result == nullptr ||
      active_rapid_result_.mode !=
          TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE ||
      pnc::Time::NowInSeconds() > active_rapid_mode_end_time_) {
    return false;
  }
  *result = active_rapid_result_;
  result->active = true;
  result->reference_line_switched = false;
  ADEBUG << "Keep target lane rapid convergence mode. l="
         << result->lateral_offset
         << ", theta_error=" << result->theta_error
         << ", kappa=" << result->kappa
         << ", tlc=" << result->tlc
         << ", end_time=" << active_rapid_mode_end_time_;
  return true;
}

bool TargetLaneConvergenceDecider::IsReferenceLineSwitched(
    const std::string& current_reference_line_id) const {
  return has_last_reference_line_id_ && !last_reference_line_id_.empty() &&
      !current_reference_line_id.empty() &&
      current_reference_line_id != last_reference_line_id_;
}

bool TargetLaneConvergenceDecider::IsRapidConvergence(
    const Result& result) const {
  return result.closing && result.tlc < kRapidMaxTlc &&
      std::fabs(result.lateral_offset) < kRapidMaxAbsL &&
      std::fabs(result.theta_error) < kRapidMaxAbsTheta &&
      result.curvature_direction_match;
}

bool TargetLaneConvergenceDecider::IsGuidedConvergence(
    const Result& result) const {
  return result.closing;
}

bool TargetLaneConvergenceDecider::IsCurvatureDirectionMatched(
    const double lateral_offset, const double kappa) const {
  if (lateral_offset < 0.0) {
    return kappa > -kMaxEffectiveCurvature &&
        kappa < -kMinEffectiveCurvature;
  }
  if (lateral_offset > 0.0) {
    return kappa > kMinEffectiveCurvature &&
        kappa < kMaxEffectiveCurvature;
  }
  return false;
}

void TargetLaneConvergenceDecider::FillCompensation(Result* const result) const {
  if (result == nullptr) {
    return;
  }
  if (result->mode == TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE) {
    result->replan_scale_floor =
        rapid_replan_scale_floor_lut_.Lookup(result->tlc);
    result->l_convergence_rate =
        rapid_l_convergence_rate_lut_.Lookup(result->tlc);
    return;
  }
  if (result->mode == TargetLaneConvergenceMode::GUIDED_CONVERGENCE_MODE) {
    result->replan_scale_floor =
        guided_replan_scale_floor_lut_.Lookup(result->tlc);
    result->l_convergence_rate =
        guided_l_convergence_rate_lut_.Lookup(result->tlc);
  }
}

void TargetLaneConvergenceDecider::UpdateReferenceLineId(
    const std::string& current_reference_line_id) {
  if (!current_reference_line_id.empty()) {
    last_reference_line_id_ = current_reference_line_id;
    has_last_reference_line_id_ = true;
  }
}

}  // namespace planning
}  // namespace deepway
