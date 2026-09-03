/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_TRAILER_KINEMATICS_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_TRAILER_KINEMATICS_H_

#include <algorithm>
#include <cmath>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/geometry/geometry2d.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {
namespace geometry {

constexpr double kTrailerIntegrationStepM = 0.2;

// Hitch point from tractor rear-axle pose.
inline Point2D HitchFromTractorRearAxle(double x, double y, double theta,
                                        double rear_axle_to_hitch_m) {
  return Point2D{x - rear_axle_to_hitch_m * std::cos(theta),
                 y - rear_axle_to_hitch_m * std::sin(theta)};
}

// Low-speed single-axle trailer heading update from hitch motion (same model as
// planning TruckStateProvider articulation rollout / spiral demo).
inline void IntegrateTrailerHeading(const Point2D& previous_hitch,
                                    const Point2D& current_hitch,
                                    double hitch_to_trailer_axle_m,
                                    double* trailer_heading) {
  if (trailer_heading == nullptr || hitch_to_trailer_axle_m <= kEpsilon) {
    return;
  }
  const double dx = current_hitch.x - previous_hitch.x;
  const double dy = current_hitch.y - previous_hitch.y;
  const double distance = std::hypot(dx, dy);
  if (distance <= kEpsilon) {
    return;
  }
  const double hitch_motion_heading = std::atan2(dy, dx);
  const int step_count = std::max(
      1, static_cast<int>(std::ceil(distance / kTrailerIntegrationStepM)));
  const double step_distance = distance / static_cast<double>(step_count);
  for (int step = 0; step < step_count; ++step) {
    *trailer_heading = NormalizeAngle(
        *trailer_heading +
        step_distance / hitch_to_trailer_axle_m *
            std::sin(NormalizeAngle(hitch_motion_heading - *trailer_heading)));
  }
}

// Resolve initial trailer heading in the same frame as tractor_heading (path /
// vehicle frame for predicted occupancy). TrailerDetection.angle is body-frame
// articulation relative to the tractor.
inline bool ResolveInitialTrailerHeading(const EgoModel& ego_model,
                                         double tractor_heading,
                                         double* trailer_heading) {
  if (trailer_heading == nullptr) {
    return false;
  }
  if (ego_model.HasTrailerArticulation() && IsFinite(tractor_heading)) {
    *trailer_heading =
        NormalizeAngle(tractor_heading + ego_model.TrailerArticulationRad());
    return true;
  }
  if (ego_model.HasTrailerHeading()) {
    if (ego_model.HasState() && IsFinite(tractor_heading)) {
    *trailer_heading = NormalizeAngle(
          ego_model.TrailerHeading() - ego_model.State().loc_heading + tractor_heading);
    return true;
    }
    *trailer_heading = NormalizeAngle(ego_model.TrailerHeading());
    return true;
  }
  // Match TruckStateProvider when jointed but detection missing: fall back to
  // tractor heading (go-straight assumption).
  if (ego_model.HasChassis() && ego_model.Chassis().trailer_jointed &&
      IsFinite(tractor_heading)) {
    *trailer_heading = NormalizeAngle(tractor_heading);
    return true;
  }
  return false;
}

// Strip planning theta_sub and refill along the path from ego TrailerDetection
// initial heading + hitch integration. No-op clear when heading unavailable.
inline void AnnotateTrajectoryTrailerFromEgo(
    const EgoModel& ego_model, const TrailerCollisionConfig& trailer_config,
    std::vector<WorldModelTrajectoryPoint>* trajectory) {
  if (trajectory == nullptr) {
    return;
  }
  for (auto& point : *trajectory) {
    point.theta_sub = 0.0;
    point.theta_sub_valid = false;
    point.articulation_angle_rad = 0.0;
    point.articulation_angle_valid = false;
  }
  if (trajectory->empty() || !trailer_config.enabled) {
    return;
  }
  if (!ego_model.HasChassis() || !ego_model.Chassis().trailer_jointed) {
    return;
  }

  double trailer_heading = 0.0;
  if (!ResolveInitialTrailerHeading(ego_model, trajectory->front().theta,
                                    &trailer_heading)) {
    return;
  }

  const double rear_axle_to_hitch_m =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double hitch_to_trailer_axle_m =
      trailer_config.hitch_to_trailer_axle_m > kEpsilon
          ? trailer_config.hitch_to_trailer_axle_m
          : 9.0;

  Point2D previous_hitch = HitchFromTractorRearAxle(
      trajectory->front().x, trajectory->front().y, trajectory->front().theta,
      rear_axle_to_hitch_m);
  for (std::size_t i = 0; i < trajectory->size(); ++i) {
    auto& point = (*trajectory)[i];
    if (!IsFinite(point.x) || !IsFinite(point.y) || !IsFinite(point.theta)) {
      return;
    }
    const Point2D hitch = HitchFromTractorRearAxle(
        point.x, point.y, point.theta, rear_axle_to_hitch_m);
    if (i > 0) {
      IntegrateTrailerHeading(previous_hitch, hitch, hitch_to_trailer_axle_m,
                              &trailer_heading);
    }
    point.theta_sub = trailer_heading;
    point.theta_sub_valid = true;
    point.articulation_angle_rad =
        NormalizeAngle(point.theta - trailer_heading);
    point.articulation_angle_valid = true;
    previous_hitch = hitch;
  }
}

}  // namespace geometry
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_TRAILER_KINEMATICS_H_
