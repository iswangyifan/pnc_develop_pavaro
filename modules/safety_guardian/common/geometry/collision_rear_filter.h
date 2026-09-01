/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_REAR_FILTER_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_REAR_FILTER_H_

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace collision_rear_filter {

namespace geom = ::deepway::safety_guardian::geometry;

// Longitudinal x of the active rear bumper in ego frame (tractor rear-axle
// origin, +x forward). Uses the straight-hitch trailer model when jointed.
inline double ActiveRearLongitudinalX(
    bool trailer_jointed, const TrailerCollisionConfig& trailer_config,
    double ego_rear_offset_m) {
  if (trailer_jointed && trailer_config.enabled) {
    return -(std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m) +
             std::max(0.0, trailer_config.hitch_to_trailer_axle_m) +
             std::max(0.0, trailer_config.trailer_rear_offset_m));
  }
  return -std::max(0.0, ego_rear_offset_m);
}

inline double MaxPolygonX(const geom::Polygon2D& polygon) {
  double max_x = -std::numeric_limits<double>::infinity();
  for (const auto& point : polygon) {
    if (!geom::IsFinite(point.x)) {
      continue;
    }
    max_x = std::max(max_x, point.x);
  }
  return max_x;
}

// True when the object's forward-most point is more than ignore_behind_m
// behind the active rear bumper.
inline bool IsEntirelyBehindIgnoreZone(double max_object_x, double rear_x,
                                       double ignore_behind_m) {
  if (!(ignore_behind_m > 0.0) || !geom::IsFinite(max_object_x) ||
      !geom::IsFinite(rear_x)) {
    return false;
  }
  return max_object_x < rear_x - ignore_behind_m;
}

}  // namespace collision_rear_filter
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_REAR_FILTER_H_
