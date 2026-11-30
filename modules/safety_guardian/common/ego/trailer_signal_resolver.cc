/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/trailer_signal_resolver.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"
#include "common/geometry/trailer_kinematics.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kHoldSec = 0.8;
constexpr double kJumpZeroAbsDeg = 0.5;
constexpr double kStickyMinAbsDeg = 3.0;
constexpr double kMaxRateDegps = 50.0;
constexpr double kMinTrailerSpanM = 2.0;
constexpr double kMinTrailerRearM = 0.5;
constexpr double kMaxTrailerRearM = 15.0;
// Incremental trailer kinematics guards.
constexpr double kKinematicsMaxGapSec = 1.0;
constexpr double kKinematicsMaxRollbackSec = 1.0;
constexpr double kKinematicsMinStepM = 0.02;
constexpr double kKinematicsJumpStepFactor = 3.0;
constexpr double kKinematicsJumpMarginM = 5.0;
// Detection seed is only trusted for plausible articulation.
constexpr double kMaxSeedArticulationDeg = 60.0;
constexpr uint32_t kHmiTowingPresent = 1U;

bool IsFresh(const TopicState& topic, double now_sec, double timeout_sec) {
  return topic.received && now_sec - topic.last_receive_time_sec <= timeout_sec;
}

double TractorLengthM(const EgoGeometryConfig& ego_geometry) {
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (tractor.has_length() && tractor.length() > 1.0e-3) {
    return tractor.length();
  }
  return ego_geometry.ego_front_offset_m + ego_geometry.ego_rear_offset_m;
}

bool SuspiciousJumpToZero(double sticky_art_rad, double detection_rad) {
  const double sticky_abs_deg = std::fabs(sticky_art_rad) * kRadToDeg;
  const double det_abs_deg = std::fabs(detection_rad) * kRadToDeg;
  if (sticky_abs_deg < kStickyMinAbsDeg) {
    return false;
  }
  if (det_abs_deg > kJumpZeroAbsDeg) {
    return false;
  }
  return true;
}

double RateLimitArticulation(double previous_rad, double candidate_rad,
                             double dt_sec) {
  if (!(dt_sec > 1.0e-6) || !std::isfinite(previous_rad) ||
      !std::isfinite(candidate_rad)) {
    return candidate_rad;
  }
  const double max_step = kMaxRateDegps * kDegToRad * dt_sec;
  const double delta =
      geometry::NormalizeAngle(candidate_rad - previous_rad);
  if (std::fabs(delta) <= max_step) {
    return candidate_rad;
  }
  return geometry::NormalizeAngle(previous_rad +
                                  std::copysign(max_step, delta));
}

// Step dt and hitch displacement of the incremental kinematics tracker.
struct KinematicsStepMeasure {
  double dt_sec = std::numeric_limits<double>::quiet_NaN();
  double step_m = std::numeric_limits<double>::quiet_NaN();
};

void ResetKinematics(TrailerKinematicsState* state) {
  if (state == nullptr) {
    return;
  }
  if (state->initialized || state->tracking) {
    ++state->reset_count;
  }
  state->initialized = false;
  state->tracking = false;
  state->last_timestamp_sec = 0.0;
  state->last_hitch_x = 0.0;
  state->last_hitch_y = 0.0;
  state->trailer_heading = 0.0;
  state->converge_dist_m = 0.0;
}

// Advances trailer heading incrementally from the previous hitch pose to the
// current hitch pose. Decoupled from ego_history_tracker_:
// - Reversing, timeout/rollback, or a localization jump resets the tracker.
// - Cold start with a plausible same-frame lidar detection initializes
//   immediately on frame 1 (no time-mismatch and no 2L blind spot).
// - Cold start without detection accumulates forward motion silently and
//   becomes valid once forward distance >= 2L (unknown initial angle decayed);
//   before convergence it returns false so downstream treats ego as no-trailer.
bool StepTrailerKinematics(const EgoModel& ego_model,
                           const TrailerCollisionConfig& trailer_geometry,
                           bool has_seed, double seed_art_rad, double now_sec,
                           TrailerKinematicsState* state,
                           KinematicsStepMeasure* step_measure,
                           double* articulation_rad, double* trailer_heading) {
  if (state == nullptr || articulation_rad == nullptr ||
      trailer_heading == nullptr) {
    return false;
  }
  if (!ego_model.HasState()) {
    ResetKinematics(state);
    return false;
  }
  const auto& ego = ego_model.State();
  if (!geometry::IsFinite(ego.world_x) || !geometry::IsFinite(ego.world_y) ||
      !geometry::IsFinite(ego.world_heading) || !geometry::IsFinite(now_sec)) {
    ResetKinematics(state);
    return false;
  }
  const double L = trailer_geometry.hitch_to_trailer_axle_m;
  const double hitch_m = trailer_geometry.tractor_rear_axle_to_hitch_m;
  if (!(L > geometry::kEpsilon)) {
    ResetKinematics(state);
    return false;
  }
  if (IsEgoReversing(ego_model)) {
    ResetKinematics(state);
    return false;
  }

  const geometry::Point2D curr_hitch = geometry::HitchFromTractorRearAxle(
      ego.world_x, ego.world_y, ego.world_heading, hitch_m);

  if (state->initialized || state->tracking) {
    const double dt = now_sec - state->last_timestamp_sec;
    const double dx = curr_hitch.x - state->last_hitch_x;
    const double dy = curr_hitch.y - state->last_hitch_y;
    const double step_dist = std::hypot(dx, dy);
    if (step_measure != nullptr) {
      step_measure->dt_sec = std::fabs(dt);
      step_measure->step_m = step_dist;
    }
    const double speed_mps = std::max(0.0, ego_model.SpeedMpsOr(ego.speed_mps));
    const double max_step =
        std::max(speed_mps * std::max(dt, 0.0) * kKinematicsJumpStepFactor +
                     kKinematicsJumpMarginM,
                 kKinematicsJumpMarginM);
    if (dt > kKinematicsMaxGapSec || dt < -kKinematicsMaxRollbackSec ||
        step_dist > max_step) {
      ResetKinematics(state);
    }
  }

  if (!state->initialized) {
    if (has_seed) {
      state->trailer_heading =
          geometry::NormalizeAngle(ego.world_heading + seed_art_rad);
      state->last_hitch_x = curr_hitch.x;
      state->last_hitch_y = curr_hitch.y;
      state->last_timestamp_sec = now_sec;
      state->converge_dist_m = 0.0;
      state->initialized = true;
      state->tracking = true;
    } else if (!state->tracking) {
      state->trailer_heading = ego.world_heading;
      state->last_hitch_x = curr_hitch.x;
      state->last_hitch_y = curr_hitch.y;
      state->last_timestamp_sec = now_sec;
      state->converge_dist_m = 0.0;
      state->tracking = true;
      return false;
    } else {
      const double dx = curr_hitch.x - state->last_hitch_x;
      const double dy = curr_hitch.y - state->last_hitch_y;
      const double step_dist = std::hypot(dx, dy);
      const double lon_move = dx * std::cos(ego.world_heading) +
                              dy * std::sin(ego.world_heading);
      if (step_dist > kKinematicsMinStepM && lon_move > 0.0) {
        geometry::IntegrateTrailerHeading(
            {state->last_hitch_x, state->last_hitch_y}, curr_hitch, L,
            &state->trailer_heading);
        state->last_hitch_x = curr_hitch.x;
        state->last_hitch_y = curr_hitch.y;
        state->converge_dist_m += step_dist;
        if (state->converge_dist_m >= 2.0 * L) {
          state->initialized = true;
        }
      }
      state->last_timestamp_sec = now_sec;
      if (!state->initialized) {
        return false;
      }
    }
  } else {
    const double dx = curr_hitch.x - state->last_hitch_x;
    const double dy = curr_hitch.y - state->last_hitch_y;
    const double step_dist = std::hypot(dx, dy);
    const double lon_move = dx * std::cos(ego.world_heading) +
                            dy * std::sin(ego.world_heading);
    if (step_dist > kKinematicsMinStepM && lon_move > 0.0) {
      geometry::IntegrateTrailerHeading(
          {state->last_hitch_x, state->last_hitch_y}, curr_hitch, L,
          &state->trailer_heading);
      state->last_hitch_x = curr_hitch.x;
      state->last_hitch_y = curr_hitch.y;
    }
    state->last_timestamp_sec = now_sec;
  }

  *trailer_heading = state->trailer_heading;
  // Kinematics runs in world/localize frame. Articulation is body-frame:
  // trailer_heading - tractor world heading.
  *articulation_rad =
      geometry::NormalizeAngle(state->trailer_heading - ego.world_heading);
  return geometry::IsFinite(*articulation_rad);
}

}  // namespace

TrailerPresentResult ResolveTrailerPresent(
    const InputSnapshot& input, const TrailerCollisionConfig& trailer_conf,
    double now_sec, double topic_timeout_sec) {
  TrailerPresentResult result;
  if (!trailer_conf.enabled) {
    result.source = "off";
    return result;
  }

  const auto& hmi = input.hmi_vehicle_config_snapshot;
  if (input.hmi_vehicle_config.received && hmi.has_towing) {
    result.present = hmi.towing == kHmiTowingPresent;
    result.source = "hmi";
    return result;
  }

  const auto& detection = input.trailer_detection_snapshot;
  const bool detection_ok =
      IsFresh(input.trailer_detection, now_sec, topic_timeout_sec) &&
      detection.valid() && geometry::IsFinite(detection.theta());
  if (detection_ok) {
    result.present = true;
    result.source = "detection_fallback";
    return result;
  }

  result.source = "off";
  return result;
}

TrailerLengthResult ResolveTrailerLength(
    const InputSnapshot& input, const EgoGeometryConfig& ego_geometry,
    bool trailer_present) {
  TrailerLengthResult result;
  result.geometry = ego_geometry.trailer;
  result.geometry.enabled = ego_geometry.trailer.enabled && trailer_present;

  const double tractor_len = TractorLengthM(ego_geometry);
  const double hitch = result.geometry.tractor_rear_axle_to_hitch_m;
  const double axle = result.geometry.hitch_to_trailer_axle_m;
  const double front = ego_geometry.ego_front_offset_m;

  if (!trailer_present) {
    result.effective_total_length_m = tractor_len;
    return result;
  }

  const auto& hmi = input.hmi_vehicle_config_snapshot;
  if (input.hmi_vehicle_config.received && hmi.has_vehicle_length &&
      hmi.vehicle_length_m > tractor_len + kMinTrailerSpanM) {
    const double target_total = hmi.vehicle_length_m;
    double rear = target_total - front - hitch - axle;
    rear = std::clamp(rear, kMinTrailerRearM, kMaxTrailerRearM);
    result.geometry.trailer_rear_offset_m = rear;
    result.mapped_from_hmi = true;
    result.effective_total_length_m = front + hitch + axle + rear;
    return result;
  }

  result.effective_total_length_m =
      front + hitch + axle + result.geometry.trailer_rear_offset_m;
  return result;
}

TrailerAngleResult ResolveTrailerAngle(
    const InputSnapshot& input, const EgoModel& ego_model,
    const TrailerCollisionConfig& trailer_geometry, bool trailer_present,
    double now_sec, double topic_timeout_sec,
    TrailerAngleStickyState* sticky) {
  TrailerAngleResult result;
  if (!trailer_present || sticky == nullptr) {
    if (sticky != nullptr) {
      *sticky = TrailerAngleStickyState{};
    }
    result.source = "none";
    return result;
  }

  const TrailerAngleSourceMode mode = trailer_geometry.angle_source;
  const bool allow_detection = mode != TrailerAngleSourceMode::kHistory;
  const bool allow_history = mode != TrailerAngleSourceMode::kDetection;

  const auto& detection = input.trailer_detection_snapshot;
  const bool detection_fresh =
      IsFresh(input.trailer_detection, now_sec, topic_timeout_sec);
  result.detection_valid =
      detection_fresh && detection.valid() &&
      geometry::IsFinite(detection.theta());
  if (result.detection_valid) {
    result.detection_angle_rad = detection.theta();
  }

  const double dt_sec =
      sticky->valid ? std::max(0.0, now_sec - sticky->timestamp_sec) : 0.1;

  auto apply_articulation = [&](double art_rad, const std::string& source,
                                bool refresh_sticky_time) {
    if (sticky->valid && source != "sticky") {
      art_rad = RateLimitArticulation(sticky->articulation_rad, art_rad, dt_sec);
    }
    result.has_articulation = true;
    result.articulation_rad = geometry::NormalizeAngle(art_rad);
    result.source = source;
    if (ego_model.HasState() &&
        geometry::IsFinite(ego_model.State().loc_heading)) {
      result.trailer_heading = geometry::NormalizeAngle(
          ego_model.State().loc_heading + result.articulation_rad);
      result.has_heading = true;
    } else {
      result.trailer_heading = result.articulation_rad;
      result.has_heading = true;
    }
    sticky->valid = true;
    sticky->articulation_rad = result.articulation_rad;
    if (refresh_sticky_time) {
      sticky->timestamp_sec = now_sec;
    }
  };

  auto try_detection = [&]() -> bool {
    if (!allow_detection || !result.detection_valid) {
      return false;
    }
    const double raw = geometry::NormalizeAngle(detection.theta());
    const bool jump_to_zero =
        sticky->valid && SuspiciousJumpToZero(sticky->articulation_rad, raw);
    if (jump_to_zero) {
      return false;
    }
    apply_articulation(raw, "detection", true);
    return true;
  };

  auto try_sticky = [&]() -> bool {
    if (!(sticky->valid && now_sec - sticky->timestamp_sec <= kHoldSec)) {
      return false;
    }
    apply_articulation(sticky->articulation_rad, "sticky", false);
    return true;
  };

  // Lidar seed for kinematics cold-start: same frame, plausible range only.
  const bool seed_ok =
      result.detection_valid &&
      std::fabs(geometry::NormalizeAngle(result.detection_angle_rad)) <=
          kMaxSeedArticulationDeg * kDegToRad;

  auto try_history = [&]() -> bool {
    if (!allow_history) {
      return false;
    }
    double hist_art = 0.0;
    double hist_heading = 0.0;
    KinematicsStepMeasure measure;
    const bool ok = StepTrailerKinematics(
        ego_model, trailer_geometry, seed_ok, result.detection_angle_rad,
        now_sec, &sticky->kinematics, &measure, &hist_art, &hist_heading);
    result.history_end_age_sec = measure.dt_sec;
    result.history_end_gap_m = measure.step_m;
    if (!ok) {
      // An unusable kinematics step must not leak an old articulation back
      // through sticky on a later frame.
      result.history_rejected = true;
      sticky->valid = false;
      return false;
    }
    apply_articulation(hist_art, "history", true);
    return true;
  };

  auto try_detection_fallback = [&]() -> bool {
    if (!result.detection_valid) {
      return false;
    }
    apply_articulation(detection.theta(), "detection_fallback", true);
    return true;
  };

  // history mode: incremental kinematics first, lidar only as fallback; when
  // neither is available, return "none" so downstream treats ego as no-trailer.
  // detection/auto prefer lidar theta, then sticky, then kinematics (auto).
  if (mode == TrailerAngleSourceMode::kHistory) {
    if (try_history() || try_detection_fallback()) {
      return result;
    }
  } else {
    if (try_detection() || try_sticky() || try_history()) {
      return result;
    }
  }

  result.source = "none";
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
