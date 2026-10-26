/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_DEBUG_H_

#include <string>
#include <vector>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

enum class CollisionEventSource {
  NONE = 0,
  PREDICTION = 1,
  OCC = 2,
};

struct CollisionEventDebug {
  bool valid = false;
  CollisionEventSource source = CollisionEventSource::NONE;
  RiskSeverity severity = RiskSeverity::NONE;
  std::string trajectory_source = "UNKNOWN";
  std::string target_id;
  // First body-overlap TTC relative to the current processing frame.
  double ttc_sec = 1.0e9;
  // Consecutive presence of this source+target collision event.
  double track_duration_sec = 0.0;
  bool contact_valid = false;
  double contact_x = 0.0;
  double contact_y = 0.0;
  std::string contact_region = "UNKNOWN";
  std::string contact_body = "TRACTOR";
  double articulation_angle_rad = 0.0;
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  double ego_s = 0.0;
  double path_s_begin = 1.0e9;
  double path_s_end = 1.0e9;
  double obstacle_x = 0.0;
  double obstacle_y = 0.0;
  double obstacle_heading = 0.0;
  double risk_distance_m = 1.0e9;
  bool overlap = false;
  std::string trigger_type;
  double contour_distance_m = 1.0e9;
  double buffered_contour_distance_m = 1.0e9;
  double stop_corridor_distance_m = 1.0e9;
  double probability = 0.0;
  uint32_t maneuver_type = 0;
  std::string reason;
};

struct CollisionEventDebugList {
  std::vector<CollisionEventDebug> events;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_DEBUG_H_
