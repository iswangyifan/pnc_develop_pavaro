/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_FRAME_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_FRAME_H_

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"
#include "common/types/ego_state.h"

namespace deepway {
namespace safety_guardian {

// Planning / prediction geometry is often vehicle-frame (origin at the
// tractor, heading 0) while localization stays in local ENU / UTM. Use the
// localization pose as-is when both frames coincide or the reference already
// sits near ego; otherwise treat ego geometry as the vehicle origin.
inline bool ShouldUseVehicleFrameOrigin(const EgoState& ego, bool has_reference,
                                        double reference_x,
                                        double reference_y) {
  if (!has_reference) {
    return false;
  }
  if (!ego.valid || !geometry::IsFinite(ego.x) || !geometry::IsFinite(ego.y)) {
    return true;
  }
  const double dist_to_ref =
      std::hypot(ego.x - reference_x, ego.y - reference_y);
  const double ref_mag = std::hypot(reference_x, reference_y);
  const double ego_mag = std::hypot(ego.x, ego.y);
  return ref_mag < 500.0 && dist_to_ref > std::max(5.0, ego_mag * 0.5) &&
         dist_to_ref > ref_mag + 5.0;
}

// Copy localization kinematics, then place x/y/heading into the planning
// frame. Does not mutate EgoModel::state.
inline EgoState MakePlanningFrameEgoState(const EgoState& state,
                                          bool has_reference,
                                          double reference_x,
                                          double reference_y) {
  EgoState planning_frame = state;
  if (ShouldUseVehicleFrameOrigin(state, has_reference, reference_x,
                                  reference_y)) {
    planning_frame.x = 0.0;
    planning_frame.y = 0.0;
    planning_frame.heading = 0.0;
  }
  return planning_frame;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_FRAME_H_
