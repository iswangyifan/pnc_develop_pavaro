/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_post_optimizer.h"

#include <cmath>

#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {

void PathSpeedPostOptimizer::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const MultiCandiTrajOptimizerConfig& config,
    const pnc::TruckConfig& truck_config) {
  internal_ = internal;
  config_ = config;
  truck_config_ = truck_config;
  adapter_.Init(config_, truck_config_);
}

void PathSpeedPostOptimizer::Reset() {
  lane_shift_gate_active_ = false;
}

bool PathSpeedPostOptimizer::Optimize(
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
    Frame* const frame, const pnc::TrajectoryPoint& planning_start_point,
    const State& init_state, std::vector<State>* const optimized_states,
    std::vector<Control>* const optimized_controls) {
  const double scto_start_time_sec = pnc::Time::WallNowInSeconds();
  if (reference_line_info == nullptr || frame == nullptr ||
      optimized_states == nullptr || optimized_controls == nullptr) {
    RecordDebug(scto_start_time_sec, false);
    return false;
  }
  optimized_states->clear();
  optimized_controls->clear();

  if (!ShouldRunPostOptimization(reference_line_info, planning_start_point)) {
    ADEBUG << "[PathSpeedPostOpt] lane shift gate inactive, keep original "
              "path-speed.";
    RecordDebug(scto_start_time_sec, false);
    return false;
  }

  CandidateTrajectory candidate;
  if (!adapter_.BuildCandidate(reference_line_info, planning_start_point,
                               &candidate)) {
    ADEBUG << "[PathSpeedPostOpt] failed to build path-speed candidate.";
    RecordDebug(scto_start_time_sec, true);
    return false;
  }

  Control u_prev_init;
  u_prev_init << planning_start_point.a(),
      std::atan(planning_start_point.path_point().kappa() *
                truck_config_.tractor_config().wheel_base());

  AdmmIlqrSolver solver;
  solver.Init(internal_, config_);
  solver.SetEudmDecision(nullptr, true);
  if (!solver.Solve(init_state, u_prev_init, candidate.controls,
                    candidate.reference, frame, reference_line_info,
                    optimized_states, optimized_controls)) {
    ADEBUG << "[PathSpeedPostOpt] solver failed, keep original path-speed.";
    optimized_states->clear();
    optimized_controls->clear();
    RecordDebug(scto_start_time_sec, true);
    return false;
  }
  ADEBUG << "[PathSpeedPostOpt] solver succeeded, states="
         << optimized_states->size()
         << ", controls=" << optimized_controls->size();
  RecordDebug(scto_start_time_sec, true);
  return true;
}

bool PathSpeedPostOptimizer::ShouldRunPostOptimization(
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
    const pnc::TrajectoryPoint& planning_start_point) {
  const bool lateral_shift_triggered = IsLateralShiftTriggered();
  const bool ego_recentered =
      IsEgoRecenteredToReferenceLine(reference_line_info, planning_start_point);

  if (lateral_shift_triggered) {
    if (!lane_shift_gate_active_) {
      ADEBUG << "[PathSpeedPostOpt] lane shift gate opened.";
    }
    lane_shift_gate_active_ = true;
    ADEBUG << "[PathSpeedPostOpt] lane shift gate active by trigger, "
           << "ego_recentered=" << ego_recentered;
    return true;
  }

  if (!lane_shift_gate_active_) {
    ADEBUG << "[PathSpeedPostOpt] lane shift gate closed, no trigger.";
    return false;
  }

  if (ego_recentered) {
    lane_shift_gate_active_ = false;
    ADEBUG << "[PathSpeedPostOpt] lane shift gate closed by recenter.";
    return false;
  }

  ADEBUG << "[PathSpeedPostOpt] lane shift gate remains active until recenter.";
  return true;
}

bool PathSpeedPostOptimizer::IsLateralShiftTriggered() const {
  if (internal_ == nullptr ||
      !internal_->planning_status().has_lateral_shift_status()) {
    return false;
  }
  const auto& lateral_shift_status =
      internal_->planning_status().lateral_shift_status();
  return lateral_shift_status.type() != LateralShiftStatus::NONE &&
         std::isfinite(lateral_shift_status.distance_m()) &&
         lateral_shift_status.distance_m() > 0.01;
}

bool PathSpeedPostOptimizer::IsEgoRecenteredToReferenceLine(
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
    const pnc::TrajectoryPoint& planning_start_point) const {
  if (reference_line_info == nullptr) {
    return false;
  }

  pnc::SLPoint sl_point;
  const auto& path_point = planning_start_point.path_point();
  const bool projected =
      reference_line_info->reference_line().XYToSL(
          pnc::Vec2d(path_point.x(), path_point.y()), &sl_point);
  if (!projected || !std::isfinite(sl_point.l())) {
    ADEBUG << "[PathSpeedPostOpt] failed to project ego to reference line for "
              "lane shift gate recenter check.";
    return false;
  }

  constexpr double kRecenterLThreshold = 0.1;
  ADEBUG << "[PathSpeedPostOpt] lane shift gate ego_l=" << sl_point.l()
         << ", recenter_threshold=" << kRecenterLThreshold;
  return std::fabs(sl_point.l()) < kRecenterLThreshold;
}

void PathSpeedPostOptimizer::RecordDebug(
    const double start_time_sec, const bool active) const {
  if (internal_ == nullptr) {
    return;
  }

  auto* const name_value1 =
      internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["scto.calculation_time_ms"] =
      (pnc::Time::WallNowInSeconds() - start_time_sec) * 1000.0;
  (*name_value1)["scto.active"] = active ? 1.0 : 0.0;
}

}  // namespace planning
}  // namespace deepway
