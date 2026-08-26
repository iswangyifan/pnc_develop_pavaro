/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_FREESPACE_FREE_SPACE_H_
#define SAFETY_GUARDIAN_COMMON_FREESPACE_FREE_SPACE_H_

#include <limits>
#include <string>
#include <vector>

namespace deepway {
namespace safety_guardian {

struct FreeSpaceLateralInterval {
  double l_min = 0.0;
  double l_max = 0.0;
};

struct FreeSpaceBlockedInterval {
  double l_min = 0.0;
  double l_max = 0.0;
  std::string source_type;
  std::string source_id;
};

struct FreeSpaceSample {
  bool valid = false;
  std::string invalid_reason;
  double s = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  bool has_road_boundary = false;
  double road_right_l = 0.0;
  double road_left_l = 0.0;
  std::vector<FreeSpaceBlockedInterval> blocked_intervals;
  std::vector<FreeSpaceLateralInterval> free_intervals;
  bool center_blocked = false;
  double center_clearance_m = std::numeric_limits<double>::infinity();
  double widest_interval_width_m = 0.0;
  FreeSpaceLateralInterval widest_interval;
};

struct FreeSpace {
  bool valid = false;
  std::string invalid_reason;
  bool used_default_road_boundary = false;
  double sample_step_m = 0.0;
  double max_s_m = 0.0;
  std::size_t static_obstacle_count = 0;
  bool center_corridor_blocked = false;
  double nearest_center_blocked_s = std::numeric_limits<double>::infinity();
  std::vector<FreeSpaceSample> samples;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_FREESPACE_FREE_SPACE_H_
