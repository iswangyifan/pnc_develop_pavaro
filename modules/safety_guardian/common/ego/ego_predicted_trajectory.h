/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_H_

#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {

// Source of the path geometry used to build the ego predicted trajectory.
enum class EgoPredictedTrajectorySource {
  UNKNOWN = 0,
  PLANNING = 1,
  SAFETY_GUARDIAN = 2,
};

inline const char* EgoPredictedTrajectorySourceToString(
    EgoPredictedTrajectorySource source) {
  switch (source) {
    case EgoPredictedTrajectorySource::PLANNING:
      return "PLANNING";
    case EgoPredictedTrajectorySource::SAFETY_GUARDIAN:
      return "SAFETY_GUARDIAN";
    case EgoPredictedTrajectorySource::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

// Geometry copied from planning.path_point after projection and s rebasing.
// Deliberately contains no planning speed, acceleration, or relative time.
struct EgoPredictedPathPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double theta_sub = 0.0;
  bool theta_sub_valid = false;
  double kappa = 0.0;
  double s = 0.0;
};

struct EgoPredictedTrajectorySample {
  double relative_time = 0.0;
  double path_s = 0.0;
  // Tractor rear-axle pose.
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double kappa = 0.0;
  double v = 0.0;
  double a = 0.0;
  std::vector<geometry::Point2D> tractor_polygon;
  bool trailer_valid = false;
  double trailer_axle_x = 0.0;
  double trailer_axle_y = 0.0;
  double trailer_heading = 0.0;
  std::vector<geometry::Point2D> trailer_polygon;
};

struct EgoPredictedTrajectory {
  EgoPredictedTrajectorySource source = EgoPredictedTrajectorySource::UNKNOWN;
  bool path_valid = false;
  std::vector<EgoPredictedPathPoint> path_points;

  bool trajectory_valid = false;
  double sample_dt_sec = 0.2;
  double horizon_sec = 0.0;
  std::vector<EgoPredictedTrajectorySample> samples;

  bool HasPathGeometry() const { return path_valid && !path_points.empty(); }
  bool HasTimeTrajectory() const {
    return trajectory_valid && !samples.empty();
  }

  std::vector<WorldModelTrajectoryPoint> PathPointsAsTrajectory() const {
    std::vector<WorldModelTrajectoryPoint> output;
    output.reserve(path_points.size());
    for (const auto& point : path_points) {
      WorldModelTrajectoryPoint converted;
      converted.x = point.x;
      converted.y = point.y;
      converted.theta = point.theta;
      converted.theta_sub = point.theta_sub;
      converted.theta_sub_valid = point.theta_sub_valid;
      converted.kappa = point.kappa;
      converted.s = point.s;
      output.emplace_back(converted);
    }
    return output;
  }

  std::vector<WorldModelTrajectoryPoint> SamplesAsTrajectory() const {
    std::vector<WorldModelTrajectoryPoint> output;
    output.reserve(samples.size());
    for (const auto& sample : samples) {
      WorldModelTrajectoryPoint converted;
      converted.x = sample.x;
      converted.y = sample.y;
      converted.theta = sample.theta;
      converted.kappa = sample.kappa;
      converted.s = sample.path_s;
      converted.v = sample.v;
      converted.a = sample.a;
      converted.relative_time = sample.relative_time;
      output.emplace_back(converted);
    }
    return output;
  }

  void Clear() { *this = EgoPredictedTrajectory{}; }
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_H_
