/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_PATH_COLLISION_TARGET_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_PATH_COLLISION_TARGET_H_

#include <cstddef>
#include <cstdint>
#include <limits>

#include "common/geometry/collision_query_engine.h"

namespace deepway {
namespace safety_guardian {

enum class PathCollisionTargetSource { PREDICTION, OCC };

// Identity and contact from the original collision query, without another
// geometry pass. OCC indices refer to the current frame's queried OCC list.
struct PathCollisionTarget {
  PathCollisionTargetSource source = PathCollisionTargetSource::PREDICTION;
  uint32_t obstacle_id = 0;
  std::size_t object_index = 0;
  double time_sec = std::numeric_limits<double>::infinity();
  double path_s = std::numeric_limits<double>::infinity();
  CollisionContactDetail contact_detail;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_PATH_COLLISION_TARGET_H_
