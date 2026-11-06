/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_INPUT_MEASUREMENT_ALIGNMENT_H_
#define SAFETY_GUARDIAN_COMMON_INPUT_MEASUREMENT_ALIGNMENT_H_

#include <algorithm>
#include <cmath>
#include <deque>

#include "common/geometry/geometry2d.h"
#include "common/input/input_snapshot.h"
#include "common/types/ego_state.h"

namespace deepway {
namespace safety_guardian {

inline bool IsMeasurementTimeValid(double time_sec) {
  return std::isfinite(time_sec) && time_sec > 0.0;
}

// Match planning Frame::AlignPredictionTime. Real prediction t=0 describes
// the lidar observation, not the later publication. Virtual targets instead
// retain their own per-object timestamps at their ingestion call site.
inline double PredictionObservationTime(const pnc::PredictionObstacles& batch,
                                        bool align_time) {
  const double published = batch.header().timestamp_sec();
  const double lidar = batch.header().lidar_timestamp() * 1.0e-9;
  const double latency = published - lidar;
  return align_time && IsMeasurementTimeValid(lidar) && latency >= 0.0 &&
                 latency < 0.5
             ? lidar : published;
}

class VehicleFrameTransform {
 public:
  VehicleFrameTransform(const EgoState& source, const EgoState& current)
      : angle_(source.world_heading - current.world_heading),
        c_(std::cos(angle_)), s_(std::sin(angle_)) {
    const double dx = source.world_x - current.world_x;
    const double dy = source.world_y - current.world_y;
    tx_ = std::cos(current.world_heading) * dx +
          std::sin(current.world_heading) * dy;
    ty_ = -std::sin(current.world_heading) * dx +
          std::cos(current.world_heading) * dy;
  }

  void Rotate(double* x, double* y) const {
    const double old_x = *x;
    *x = c_ * old_x - s_ * *y;
    *y = s_ * old_x + c_ * *y;
  }
  void Transform(double* x, double* y) const {
    Rotate(x, y);
    *x += tx_;
    *y += ty_;
  }
  double Heading(double heading) const {
    return geometry::NormalizeAngle(heading + angle_);
  }

 private:
  double angle_;
  double c_;
  double s_;
  double tx_ = 0.0;
  double ty_ = 0.0;
};

// Observation-pose lookup is shared by lane-independent input normalization.
// Keep a bounded history; never substitute a current pose for an old sample.
class MeasurementPoseHistory {
 public:
  void Clear() { samples_.clear(); }
  void Update(double time_sec, const EgoState& ego) {
    if (!IsMeasurementTimeValid(time_sec) || !ego.valid) {
      Clear();
      return;
    }
    if (!samples_.empty()) {
      if (time_sec < samples_.back().time_sec - 1.0e-6) Clear();
      else if (std::fabs(time_sec - samples_.back().time_sec) <= 1.0e-6) return;
    }
    samples_.push_back({time_sec, ego});
    while (samples_.size() > 2 &&
           time_sec - samples_.front().time_sec > 2.0) {
      samples_.pop_front();
    }
  }

  bool Match(double time_sec, double max_extrapolation_sec,
             EgoState* pose) const {
    if (pose == nullptr || samples_.empty() ||
        !IsMeasurementTimeValid(time_sec)) return false;
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      const auto& a = samples_[i - 1];
      const auto& b = samples_[i];
      if (time_sec < a.time_sec || time_sec > b.time_sec) continue;
      const double r = (time_sec - a.time_sec) / (b.time_sec - a.time_sec);
      *pose = a.ego;
      pose->world_x += r * (b.ego.world_x - a.ego.world_x);
      pose->world_y += r * (b.ego.world_y - a.ego.world_y);
      pose->world_heading = geometry::NormalizeAngle(
          a.ego.world_heading + r * geometry::NormalizeAngle(
              b.ego.world_heading - a.ego.world_heading));
      return true;
    }
    const auto& near = time_sec < samples_.front().time_sec
                           ? samples_.front() : samples_.back();
    const double dt = time_sec - near.time_sec;
    if (std::fabs(dt) > std::max(0.0, max_extrapolation_sec) + 1.0e-6)
      return false;
    *pose = near.ego;
    const double h = pose->world_heading;
    const double yaw = pose->yaw_rate;
    if (!std::isfinite(yaw) || !std::isfinite(pose->speed_mps) ||
        !std::isfinite(pose->lateral_speed_mps)) return false;
    const double next_h = h + yaw * dt;
    const double ic = std::fabs(yaw) > 1.0e-6
                          ? (std::sin(next_h) - std::sin(h)) / yaw
                          : std::cos(h) * dt;
    const double is = std::fabs(yaw) > 1.0e-6
                          ? (std::cos(h) - std::cos(next_h)) / yaw
                          : std::sin(h) * dt;
    pose->world_x += pose->speed_mps * ic - pose->lateral_speed_mps * is;
    pose->world_y += pose->speed_mps * is + pose->lateral_speed_mps * ic;
    pose->world_heading = geometry::NormalizeAngle(next_h);
    return true;
  }

 private:
  struct Sample { double time_sec; EgoState ego; };
  std::deque<Sample> samples_;
};

// Explicit zero coordinates are valid. Reject absent/non-finite poses and
// grossly stale origins before considering the timestamp-matched fallback.
template <typename Pose>
bool ReadMeasurementPose(const Pose& source, const EgoState& current,
                         EgoState* pose) {
  if (pose == nullptr || !source.has_x() || !source.has_y() ||
      !source.has_theta() || !std::isfinite(source.x()) ||
      !std::isfinite(source.y()) || !std::isfinite(source.theta()) ||
      std::hypot(source.x() - current.world_x,
                 source.y() - current.world_y) >
          2.0 + 0.5 * std::fabs(current.speed_mps)) return false;
  *pose = current;
  pose->world_x = source.x();
  pose->world_y = source.y();
  pose->world_heading = source.theta();
  pose->valid = true;
  return true;
}

template <typename MatchPose>
bool ResolvePredictionPose(const pnc::PredictionObstacles& batch,
                           const EgoState& current, double observation_time,
                           bool align_time, MatchPose match_pose,
                           EgoState* source) {
  if (!IsMeasurementTimeValid(observation_time)) return false;
  EgoState explicit_pose;
  const bool has_pose = batch.has_localization_pose() &&
      ReadMeasurementPose(batch.localization_pose(), current, &explicit_pose);
  const double lidar = batch.header().lidar_timestamp() * 1.0e-9;
  const bool lidar_anchored = align_time && IsMeasurementTimeValid(lidar) &&
      std::fabs(observation_time - lidar) < 1.0e-6;
  // Legacy messages can carry an asynchronously frozen localization_pose.
  // Preserve their timestamp-matched history path. Lidar-anchored batches use
  // the explicit observation origin, as planning does, including at startup.
  if (has_pose && lidar_anchored) {
    *source = explicit_pose;
    return true;
  }
  if (match_pose(observation_time, source)) return true;
  if (has_pose) {
    *source = explicit_pose;
    return true;
  }
  return false;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_INPUT_MEASUREMENT_ALIGNMENT_H_
