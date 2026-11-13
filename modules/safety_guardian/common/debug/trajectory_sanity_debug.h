/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_TRAJECTORY_SANITY_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_TRAJECTORY_SANITY_DEBUG_H_

#include <cstddef>
#include <string>

namespace deepway {
namespace safety_guardian {

// Per-channel snapshot for trajectory_sanity jsonl (A input / B geometry / C
// lead-follow).
struct TrajectorySanityChannelDebug {
  bool enabled = false;
  bool evaluated = false;
  bool triggered = false;
  std::string code;
  std::string reason;
  std::string info;
};

struct TrajectorySanityInputDebug {
  TrajectorySanityChannelDebug channel;
  bool hnp_control = false;
  bool grace_active = false;
  double grace_remain_sec = 0.0;
  bool planning_fresh = false;
  bool has_message = false;
  bool has_behavior = false;
  std::size_t miss_streak = 0;
  std::size_t miss_required = 0;
};

struct TrajectorySanityGeometryDebug {
  TrajectorySanityChannelDebug channel;
  std::size_t point_count = 0;
  bool non_finite = false;
  bool time_not_monotonic = false;
  bool s_not_monotonic = false;
  double horizon_time_sec = 0.0;
  double max_time_gap_sec = 0.0;
  double max_distance_gap_m = 0.0;
  double max_speed_mps = 0.0;
  double min_speed_mps = 0.0;
  double max_abs_accel_mps2 = 0.0;
  double max_abs_kappa = 0.0;
};

struct TrajectorySanityLeadFollowDebug {
  TrajectorySanityChannelDebug channel;
  bool platoon_follow_mode = false;
  bool follow_id_ok = false;
  bool has_lead_ref = false;
  bool suppress_deviation_side = false;
  std::string deviation_source = "none";
  bool suppress_safety_steering = false;
  double max_abs_l_m = 0.0;
  double l_thresh_m = 0.0;
  std::size_t streak = 0;
  std::size_t required = 0;
};

struct TrajectorySanityDebug {
  bool enabled = false;
  bool warn_active = false;
  TrajectorySanityInputDebug input;
  TrajectorySanityGeometryDebug geometry;
  TrajectorySanityLeadFollowDebug lead_follow;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_TRAJECTORY_SANITY_DEBUG_H_
