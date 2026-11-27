/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_curve_suppress.h"

#include <cmath>

#include "common/geometry/geometry2d.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace deepway {
namespace safety_guardian {

const std::vector<WorldModelTrajectoryPoint>* SelectSwayPlanningPath(
    const PrimaryDriverModel& primary) {
  if (primary.HasPlanningBehavior() && !primary.Planning().trajectory.empty()) {
    return &primary.Planning().trajectory;
  }
  if (primary.HasPlanningTrajectory()) {
    return &primary.QueryPlanningTrajectory();
  }
  return nullptr;
}

bool ResolveSwayPeakPathKappa(
    const std::vector<WorldModelTrajectoryPoint>* path,
    const EgoState* ego_state, double look_ahead_sec, double* kappa) {
  if (kappa == nullptr) {
    return false;
  }
  *kappa = 0.0;
  double peak_abs = 0.0;
  bool any = false;
  constexpr double kMinDs = 0.05;
  if (path != nullptr && !path->empty()) {
    const double horizon = std::max(0.0, look_ahead_sec);
    const WorldModelTrajectoryPoint* prev = nullptr;
    for (const auto& point : *path) {
      if (!std::isfinite(point.relative_time) ||
          point.relative_time + 1.0e-3 < 0.0) {
        continue;
      }
      if (point.relative_time > horizon + 1.0e-3) {
        break;
      }
      if (std::isfinite(point.kappa)) {
        const double abs_k = std::fabs(point.kappa);
        if (abs_k > peak_abs) {
          peak_abs = abs_k;
          *kappa = point.kappa;
        }
        any = true;
      }
      if (prev != nullptr && std::isfinite(prev->x) && std::isfinite(prev->y) &&
          std::isfinite(prev->theta) && std::isfinite(point.x) &&
          std::isfinite(point.y) && std::isfinite(point.theta)) {
        const double ds = std::hypot(point.x - prev->x, point.y - prev->y);
        if (ds > kMinDs) {
          // Normalize each operand first so their difference cannot overflow.
          const double heading = geometry::NormalizeAngle(point.theta);
          const double previous_heading = geometry::NormalizeAngle(prev->theta);
          const double dtheta =
              geometry::NormalizeAngle(heading - previous_heading);
          const double geom_k = dtheta / ds;
          if (std::isfinite(geom_k)) {
            const double abs_k = std::fabs(geom_k);
            if (abs_k > peak_abs) {
              peak_abs = abs_k;
              *kappa = geom_k;
            }
            any = true;
          }
        }
      }
      prev = &point;
    }
  }
  if (ego_state != nullptr && ego_state->valid &&
      std::isfinite(ego_state->yaw_rate) &&
      std::isfinite(ego_state->speed_mps) && ego_state->speed_mps > 1.0) {
    const double motion_k = ego_state->yaw_rate / ego_state->speed_mps;
    if (std::isfinite(motion_k)) {
      const double abs_k = std::fabs(motion_k);
      if (abs_k > peak_abs) {
        peak_abs = abs_k;
        *kappa = motion_k;
      }
      any = true;
    }
  }
  return any;
}

void PlanningCurveSuppressGate::Reset() {
  suppress_until_sec_ = 0.0;
  has_suppress_until_ = false;
}

CurveSuppressEval PlanningCurveSuppressGate::Update(
    double timestamp_sec, bool path_kappa_valid, double path_kappa,
    double kappa_on, double hold_sec) {
  constexpr double kEps = 1.0e-9;
  CurveSuppressEval eval;
  const bool curve_gate_enabled = kappa_on > 0.0;
  const bool curve_instant =
      curve_gate_enabled && path_kappa_valid &&
      std::isfinite(path_kappa) && std::fabs(path_kappa) > kappa_on;
  if (curve_instant && hold_sec > 0.0) {
    suppress_until_sec_ = timestamp_sec + hold_sec;
    has_suppress_until_ = true;
  }
  const bool curve_hold_active =
      has_suppress_until_ && timestamp_sec + kEps < suppress_until_sec_;
  if (!curve_hold_active && !curve_instant) {
    has_suppress_until_ = false;
    suppress_until_sec_ = 0.0;
  }
  eval.blocked = curve_gate_enabled && (curve_instant || curve_hold_active);
  eval.hold_active = curve_hold_active && !curve_instant;
  return eval;
}

}  // namespace safety_guardian
}  // namespace deepway
