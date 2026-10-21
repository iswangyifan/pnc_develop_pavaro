/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_RESULT_H_
#define SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_RESULT_H_

#include <cstdint>
#include <vector>

#include "common/geometry/path_collision_target.h"

namespace deepway {
namespace safety_guardian {

// Shared planning-clear result. Inputs and collision config must be finalized
// before evaluation and remain unchanged for the rest of this frame.
struct PlanningPathCollisionResult {
  bool evaluated = false;
  uint64_t frame_sequence_num = 0;
  bool trajectory_available = false;
  bool has_imminent_collision = false;
  std::vector<PathCollisionTarget> targets;

  bool IsClear() const {
    return evaluated && trajectory_available && !has_imminent_collision;
  }
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_RESULT_H_
