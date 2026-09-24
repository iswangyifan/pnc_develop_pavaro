/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_

#include "common/action/trajectory_response.h"
#include "common/ego/ego_model.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Project moving-obstacle corners and downsampled road boundaries onto the
// /pnc/ref_lines LEAD_VEHICLE reference, then return the complement of the
// occupied l union.
// ego_front_x_m / ego_rear_x_m are vehicle-frame longitudinal bumper positions
// at t = 0 (+x forward; rear is typically negative). At each sample
// t = 0..horizon, obstacle poses are converted to the current ego frame
// (subtract v * t from prediction x), then tested against the fixed window
// [rear - 5m, front + max(5m, v * 0.5s)]. Occupied l is the union over t.
LateralFreeLSpace BuildLateralFreeLSpace(const WorldModel& world_model,
                                         const EgoModel& ego_model,
                                         double ego_front_x_m = 6.521,
                                         double ego_rear_x_m = -1.454,
                                         double ego_half_width_m = 1.3,
                                         double lat_search_buffer_m = 0.2,
                                         double lat_search_min_width_m = 0.2);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_
