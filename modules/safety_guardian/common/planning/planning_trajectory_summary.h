/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_PLANNING_TRAJECTORY_SUMMARY_H_
#define SAFETY_GUARDIAN_INTERFACES_PLANNING_TRAJECTORY_SUMMARY_H_

#include <cstddef>
#include <string>

namespace deepway {
namespace safety_guardian {

struct PlanningTrajectorySummary {
  bool checked = false;
  bool valid = true;
  std::size_t point_count = 0;
  double horizon_time_sec = 0.0;
  double horizon_distance_m = 0.0;
  double max_time_gap_sec = 0.0;
  double max_distance_gap_m = 0.0;
  double max_speed_mps = 0.0;
  double min_speed_mps = 0.0;
  double max_abs_accel_mps2 = 0.0;
  double max_abs_kappa = 0.0;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_PLANNING_TRAJECTORY_SUMMARY_H_
