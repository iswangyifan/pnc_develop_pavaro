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

// Incremental frame-by-frame single-axle trailer kinematics state.
// Decoupled from ego_history_tracker_ so a frozen history buffer cannot
// corrupt trailer articulation, and avoids seeding a past history start
// with a current-frame lidar measurement.
struct TrailerKinematicsState {
  bool initialized = false;
  bool tracking = false;
  double last_timestamp_sec = 0.0;
  double last_hitch_x = 0.0;
  double last_hitch_y = 0.0;
  double trailer_heading = 0.0;  // world/localize frame
  double converge_dist_m = 0.0;  // forward distance accumulated without seed
  uint32_t reset_count = 0;
};

// Cross-frame state for trailer articulation stabilization and kinematics.
struct TrailerAngleStickyState {
  bool valid = false;
  double articulation_rad = 0.0;
  double timestamp_sec = 0.0;
  TrailerKinematicsState kinematics;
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
  // Resolved path: "detection" | "sticky" | "history" | "detection_fallback"
  // | "none". Selected by TrailerCollisionConfig::angle_source
  // (auto|detection|history). When neither kinematics nor detection is
  // available, source is "none" and downstream treats the ego as having no
  // trailer geometry.
  std::string source = "none";
  // Kinematics propagation was attempted and could not be used this frame.
  bool history_rejected = false;
  // Last kinematics step dt and hitch displacement; NaN when uninitialized.
  double history_end_age_sec = std::numeric_limits<double>::quiet_NaN();
  double history_end_gap_m = std::numeric_limits<double>::quiet_NaN();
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
    TrailerAngleStickyState* sticky);

inline const TrailerCollisionConfig& EffectiveTrailerConfig(
    const EgoModel& ego_model, const TrailerCollisionConfig& fallback) {
  return ego_model.has_trailer_geometry ? ego_model.trailer_geometry : fallback;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_TRAILER_SIGNAL_RESOLVER_H_
