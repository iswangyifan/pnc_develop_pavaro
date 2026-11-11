/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_TRAILER_SIGNAL_RESOLVER_H_
#define SAFETY_GUARDIAN_COMMON_EGO_TRAILER_SIGNAL_RESOLVER_H_

#include <limits>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/input/input_snapshot.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Cross-frame sticky state for trailer articulation stabilization.
struct TrailerAngleStickyState {
  bool valid = false;
  double articulation_rad = 0.0;
  double timestamp_sec = 0.0;
};

struct TrailerPresentResult {
  bool present = false;
  // "hmi" | "detection_fallback" | "off"
  std::string source = "off";
};

struct TrailerLengthResult {
  TrailerCollisionConfig geometry;
  double effective_total_length_m = 0.0;
  bool mapped_from_hmi = false;
};

struct TrailerAngleResult {
  bool has_articulation = false;
  bool has_heading = false;
  double articulation_rad = 0.0;
  double trailer_heading = 0.0;
  double detection_angle_rad =
      std::numeric_limits<double>::quiet_NaN();
  bool detection_valid = false;
  // Resolved path: "detection" | "sticky" | "history" | "go_straight" | "none"
  // Selected by TrailerCollisionConfig::angle_source (auto|detection|history).
  std::string source = "none";
};

TrailerPresentResult ResolveTrailerPresent(
    const InputSnapshot& input, const TrailerCollisionConfig& trailer_conf,
    double now_sec, double topic_timeout_sec);

TrailerLengthResult ResolveTrailerLength(
    const InputSnapshot& input, const EgoGeometryConfig& ego_geometry,
    bool trailer_present);

TrailerAngleResult ResolveTrailerAngle(
    const InputSnapshot& input, const EgoModel& ego_model,
    const TrailerCollisionConfig& trailer_geometry, bool trailer_present,
    double now_sec, double topic_timeout_sec,
    const WorldModelHistoryTrajectory& ego_history,
    TrailerAngleStickyState* sticky);

inline const TrailerCollisionConfig& EffectiveTrailerConfig(
    const EgoModel& ego_model, const TrailerCollisionConfig& fallback) {
  return ego_model.has_trailer_geometry ? ego_model.trailer_geometry : fallback;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_TRAILER_SIGNAL_RESOLVER_H_
