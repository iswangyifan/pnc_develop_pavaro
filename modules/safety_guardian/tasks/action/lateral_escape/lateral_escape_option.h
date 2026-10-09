/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_OPTION_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_OPTION_H_

#include <limits>
#include <string>
#include <vector>

#include "common/debug/lateral_escape_debug.h"

namespace deepway {
namespace safety_guardian {

struct LateralEscapeOption {
  bool valid = false;
  int direction = 0;  // left: +1, right: -1
  double lateral_shift_m = 0.0;
  double target_l_m = 0.0;
  double clearance_m = std::numeric_limits<double>::infinity();
  double restricted_line_clearance_m = std::numeric_limits<double>::infinity();
  bool drivable = false;
  bool dynamics_valid = false;
  bool trailer_trajectory_valid = false;
  double max_abs_curvature = 0.0;
  double max_lateral_acceleration_mps2 = 0.0;
  double max_abs_steering_feedforward_deg = 0.0;
  double max_abs_steering_rate_degps = 0.0;
  double max_abs_articulation_angle_deg = 0.0;
  double max_abs_articulation_rate_degps = 0.0;
  double trailer_obstacle_clearance_m =
      std::numeric_limits<double>::infinity();
  double trailer_restricted_line_clearance_m =
      std::numeric_limits<double>::infinity();
  std::string blocked_reason;
  std::vector<LateralEscapePathPoint> avoidance_path;
};

std::string LateralEscapeDirectionName(int direction_sign);

// "LEFT:0.35" / "RIGHT:-1.20": signed Frenet l on the lead, not ego-relative
// shift. Matches lat_search_space [l_min, l_max].
std::string LateralEscapeCandidateId(int direction_sign, double target_l_m);

// True when this candidate was rejected for lateral acceleration (LTCP
// analytic ay or dynamics rollout). Search stops the rest of that side.
inline bool OptionRejectedForLateralAcceleration(
    const LateralEscapeOption& option) {
  if (option.valid) {
    return false;
  }
  const std::string& reason = option.blocked_reason;
  return reason.find("ltcp excessive lateral acceleration") !=
             std::string::npos ||
         reason.find("lateral acceleration exceeds capability limit") !=
             std::string::npos;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_OPTION_H_

