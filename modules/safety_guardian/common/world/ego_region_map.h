/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_

#include <string>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {

// Ego-centric spatial region map used to classify nearby obstacles.
// Polygons are in the same world / localization frame as EgoState.
// Overlaps between regions are intentional.
struct EgoRegionMap {
  bool HasBody() const {
    return !tractor_polygon.empty() || !trailer_polygon.empty();
  }

  bool valid = false;
  std::string invalid_reason;

  // Exact ego body: tractor always; trailer when hitch/trailer data is fresh.
  geometry::Polygon2D tractor_polygon;
  geometry::Polygon2D trailer_polygon;
  bool has_trailer = false;
  double articulation_angle_rad = 0.0;
  bool articulation_angle_valid = false;

  geometry::Polygon2D front_blind_area;
  geometry::Polygon2D front_driving_area;
  geometry::Polygon2D ego_rear_area;
  geometry::Polygon2D ego_left_area;
  geometry::Polygon2D ego_right_area;
  geometry::Polygon2D ego_left_high_risk_area;
  geometry::Polygon2D ego_right_high_risk_area;
  geometry::Polygon2D left_crossing_area;
  geometry::Polygon2D right_crossing_area;
  geometry::Polygon2D left_front_cut_in_area;
  geometry::Polygon2D right_front_cut_in_area;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_EGO_REGION_MAP_H_
