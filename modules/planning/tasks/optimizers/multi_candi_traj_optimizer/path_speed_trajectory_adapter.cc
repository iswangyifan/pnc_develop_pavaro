/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_trajectory_adapter.h"

#include <algorithm>
#include <cmath>

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

void PathSpeedTrajectoryAdapter::Init(
    const MultiCandiTrajOptimizerConfig& config,
    const pnc::TruckConfig& truck_config) {
  config_ = config;
  truck_config_ = truck_config;
}

bool PathSpeedTrajectoryAdapter::BuildCandidate(
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
    const pnc::TrajectoryPoint& planning_start_point,
    CandidateTrajectory* const candidate) const {
  if (reference_line_info == nullptr || candidate == nullptr) {
    return false;
  }
  const int horizon = config_.horizon();
  const double dt = config_.time_step();
  if (horizon <= 0 || dt <= 0.0) {
    ADEBUG << "[PathSpeedAdapter] invalid horizon/dt, horizon=" << horizon
           << ", dt=" << dt;
    return false;
  }

  const PathData& path_data = reference_line_info->path_data();
  const SpeedData& speed_data = reference_line_info->speed_data();
  if (path_data.planned_path().size() < 2 || speed_data.size() < 2) {
    ADEBUG << "[PathSpeedAdapter] insufficient path/speed input, path_size="
           << path_data.planned_path().size()
           << ", speed_size=" << speed_data.size();
    return false;
  }

  candidate->reference.clear();
  candidate->controls.clear();
  candidate->reference.reserve(horizon + 1);
  candidate->controls.reserve(horizon);

  const double wheel_base = truck_config_.tractor_config().wheel_base();
  bool has_prev_sample = false;
  double prev_kappa = 0.0;
  double prev_velocity = 0.0;
  double prev_acceleration = 0.0;
  for (int i = 0; i <= horizon; ++i) {
    pnc::SpeedPoint speed_point;
    if (!SampleSpeedPoint(speed_data, i * dt, &speed_point)) {
      ADEBUG << "[PathSpeedAdapter] failed to sample speed at t=" << i * dt;
      return false;
    }

    pnc::PathPoint path_point;
    if (!path_data.GetPathPointByS(speed_point.s(), &path_point)) {
      ADEBUG << "[PathSpeedAdapter] failed to sample path at s="
             << speed_point.s();
      return false;
    }

    if (i == 0) {
      path_point = planning_start_point.path_point();
      speed_point.set_v(planning_start_point.v());
      speed_point.set_a(planning_start_point.a());
    }

    State state;
    state << path_point.x(), path_point.y(), path_point.theta(),
        std::max(0.0, speed_point.v());
    if (!IsValidState(state)) {
      ADEBUG << "[PathSpeedAdapter] invalid reference state at index=" << i
             << ", state=" << state.transpose();
      return false;
    }
    candidate->reference.push_back(state);

    if (has_prev_sample) {
      double acc = prev_acceleration;
      if (!std::isfinite(acc)) {
        acc = (speed_point.v() - prev_velocity) / dt;
      }
      const double steer = std::atan(prev_kappa * wheel_base);
      if (!std::isfinite(acc) || !std::isfinite(steer)) {
        ADEBUG << "[PathSpeedAdapter] invalid control at index=" << i - 1
               << ", acc=" << acc << ", steer=" << steer;
        return false;
      }
      Control control;
      control << acc, steer;
      candidate->controls.push_back(control);
    }

    has_prev_sample = true;
    prev_kappa = path_point.kappa();
    prev_velocity = speed_point.v();
    prev_acceleration = speed_point.a();
  }

  candidate->ref_line_info = reference_line_info;
  candidate->lane_id = reference_line_info->path_id();
  candidate->label = "path_speed_post_opt";
  candidate->eudm_scenario = nullptr;
  candidate->eudm_allow_cross_lane = true;
  candidate->eudm_cost = 0.0;
  ADEBUG << "[PathSpeedAdapter] built candidate, lane_id="
         << candidate->lane_id << ", horizon=" << horizon
         << ", path_size=" << path_data.planned_path().size()
         << ", speed_size=" << speed_data.size();
  return true;
}

bool PathSpeedTrajectoryAdapter::SampleSpeedPoint(
    const SpeedData& speed_data, const double t,
    pnc::SpeedPoint* const speed_point) const {
  if (speed_point == nullptr || speed_data.empty()) {
    return false;
  }
  if (t <= speed_data.front().t()) {
    *speed_point = speed_data.front();
    speed_point->set_t(t);
    return true;
  }
  if (t >= speed_data.back().t()) {
    *speed_point = speed_data.back();
    speed_point->set_t(t);
    return true;
  }
  return speed_data.EvaluateByTime(t, speed_point);
}

bool PathSpeedTrajectoryAdapter::IsValidState(const State& state) const {
  for (int i = 0; i < state.size(); ++i) {
    if (!std::isfinite(state(i))) {
      return false;
    }
  }
  return true;
}

}  // namespace planning
}  // namespace deepway
