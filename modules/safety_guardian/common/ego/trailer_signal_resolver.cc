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

bool HistoryHitchArticulation(const WorldModelHistoryTrajectory& history,
                              const EgoModel& ego_model,
                              const TrailerCollisionConfig& trailer_geometry,
                              double sticky_art_rad, bool sticky_valid,
                              double* articulation_rad,
                              double* trailer_heading) {
  if (articulation_rad == nullptr || trailer_heading == nullptr) {
    return false;
  }
  if (!history.HasPath() || history.points.size() < 2U) {
    return false;
  }
  const double L = trailer_geometry.hitch_to_trailer_axle_m;
  const double hitch_m = trailer_geometry.tractor_rear_axle_to_hitch_m;
  if (!(L > geometry::kEpsilon)) {
    return false;
  }
  const double path_length =
      history.points.back().s - history.points.front().s;
  if (path_length < 2.0 * L) {
    return false;
  }

  double heading = history.points.front().theta;
  if (sticky_valid) {
    heading = geometry::NormalizeAngle(history.points.front().theta +
                                       sticky_art_rad);
  }
  geometry::Point2D prev_hitch = geometry::HitchFromTractorRearAxle(
      history.points.front().x, history.points.front().y,
      history.points.front().theta, hitch_m);
  for (std::size_t i = 1; i < history.points.size(); ++i) {
    const auto& pt = history.points[i];
    const geometry::Point2D hitch = geometry::HitchFromTractorRearAxle(
        pt.x, pt.y, pt.theta, hitch_m);
    geometry::IntegrateTrailerHeading(prev_hitch, hitch, L, &heading);
    prev_hitch = hitch;
  }

  if (!ego_model.HasState() ||
      !geometry::IsFinite(ego_model.State().world_heading)) {
    return false;
  }
  *trailer_heading = heading;
  // History is in world/localize frame (world_x/y/heading). Articulation is
  // body-frame: trailer_heading - tractor world heading.
  *articulation_rad = geometry::NormalizeAngle(
      heading - ego_model.State().world_heading);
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
    const WorldModelHistoryTrajectory& ego_history,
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

  auto try_history = [&]() -> bool {
    if (!allow_history) {
      return false;
    }
    double hist_art = 0.0;
    double hist_heading = 0.0;
    if (!HistoryHitchArticulation(ego_history, ego_model, trailer_geometry,
                                  sticky->articulation_rad, sticky->valid,
                                  &hist_art, &hist_heading)) {
      return false;
    }
    apply_articulation(hist_art, "history", true);
    return true;
  };

  // history mode prefers path integrate; detection/auto prefer lidar theta.
  if (mode == TrailerAngleSourceMode::kHistory) {
    if (try_history() || try_sticky()) {
      return result;
    }
  } else {
    if (try_detection() || try_sticky() || try_history()) {
      return result;
    }
  }

  if (ego_model.HasState() &&
      geometry::IsFinite(ego_model.State().loc_heading)) {
    result.has_heading = true;
    result.trailer_heading =
        geometry::NormalizeAngle(ego_model.State().loc_heading);
    result.source = "go_straight";
    // Keep sticky for short recovery but do not invent articulation.
    return result;
  }

  result.source = "none";
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
