/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_OCC_COLLISION_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_OCC_COLLISION_DEBUG_H_

#include <cstdint>

namespace deepway {
namespace safety_guardian {

struct OccCollisionDebug {
  bool evaluated = false;
  uint64_t raw_occ_polygon_count = 0;
  uint64_t valid_occ_polygon_count = 0;
  uint64_t dynamic_occ_polygon_count = 0;
  uint64_t trajectory_point_count = 0;
  uint64_t checked_segment_count = 0;
  uint64_t checked_pair_count = 0;
  uint64_t buffered_precise_distance_count = 0;
  uint64_t body_precise_distance_count = 0;
  uint64_t stop_corridor_segment_check_count = 0;
  uint64_t stop_corridor_precise_distance_count = 0;
  uint64_t candidate_update_count = 0;
  double build_occ_polygons_ms = 0.0;
  double collect_trajectory_ms = 0.0;
  double swept_polygon_build_ms = 0.0;
  double occ_projection_ms = 0.0;
  double buffered_distance_ms = 0.0;
  double body_distance_ms = 0.0;
  double stop_corridor_distance_ms = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_OCC_COLLISION_DEBUG_H_
