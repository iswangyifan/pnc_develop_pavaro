/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_TARGET_L_SLEW_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_TARGET_L_SLEW_H_

#include <cmath>

#include "common/action/trajectory_response.h"
#include "common/geometry/geometry2d.h"
#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

inline bool TargetLInLatSearchSpace(double target_l,
                                    const LateralFreeLSpace& free_l) {
  if (!free_l.valid || !std::isfinite(target_l)) {
    return false;
  }
  for (const auto& interval : free_l.lat_search_space) {
    if (target_l + geometry::kEpsilon >= interval.l_min &&
        target_l - geometry::kEpsilon <= interval.l_max) {
      return true;
    }
  }
  return false;
}

inline double TargetLSlewDtSec(double now_sec, double last_sec, bool has_last) {
  constexpr double kDefaultDtSec = 0.1;
  constexpr double kMinDtSec = 0.05;
  constexpr double kMaxDtSec = 0.2;
  if (!has_last || !std::isfinite(now_sec) || !std::isfinite(last_sec) ||
      now_sec <= last_sec) {
    return kDefaultDtSec;
  }
  return geometry::Clamp(now_sec - last_sec, kMinDtSec, kMaxDtSec);
}

inline bool UseEscapeTargetLSlewMps(RiskSeverity severity) {
  return severity == RiskSeverity::CRITICAL;
}

inline double SelectTargetLSlewMps(double slew_mps, double escape_mps,
                                   bool critical_risk) {
  if (critical_risk && escape_mps > geometry::kEpsilon) {
    return escape_mps;
  }
  return slew_mps;
}

// Rate-limit current_target_l toward searched sticky target_l. Only v_l*dt
// and target_l; does not clamp into lat_search.
inline double SlewCurrentTargetL(double target_l, double prev_current_l,
                                 bool prev_valid, double ego_l, double dt_sec,
                                 double slew_mps, bool critical_risk,
                                 double escape_mps) {
  const double v_l =
      SelectTargetLSlewMps(slew_mps, escape_mps, critical_risk);
  const double start = prev_valid && std::isfinite(prev_current_l)
                           ? prev_current_l
                           : ego_l;
  if (!std::isfinite(target_l)) {
    return start;
  }
  if (!(v_l > geometry::kEpsilon)) {
    return target_l;
  }

  const double dt = std::isfinite(dt_sec) && dt_sec > geometry::kEpsilon
                        ? dt_sec
                        : 0.1;
  const double max_step = v_l * dt;
  const double delta = geometry::Clamp(target_l - start, -max_step, max_step);
  return start + delta;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_TARGET_L_SLEW_H_
