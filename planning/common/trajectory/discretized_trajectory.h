/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_TRAJECTORY_DISCRETIZED_TRAJECTORY_H_
#define PLANNING_COMMON_TRAJECTORY_DISCRETIZED_TRAJECTORY_H_

#include <vector>

#include "common/math/vec2d.h"
#include "pnc_point.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {

class DiscretizedTrajectory : public std::vector<pnc::TrajectoryPoint> {
 public:
  DiscretizedTrajectory() = default;
  ~DiscretizedTrajectory() = default;

  explicit DiscretizedTrajectory(const ADCTrajectory& trajectory);
  explicit DiscretizedTrajectory(
      const std::vector<pnc::TrajectoryPoint>& trajectory_points);
  
  void set_trajectory_points(
      const std::vector<pnc::TrajectoryPoint>& trajectory_points);
    
  virtual pnc::TrajectoryPoint StartPoint() const;

  virtual double GetTemporalLength() const;

  virtual double GetSptialLength() const;

  virtual pnc::TrajectoryPoint Evaluate(const double relative_time) const;

  virtual bool QueryLowerBoundPoint(
      const double relative_time, size_t* const index, const double epsilon = 1.0e-5) const;

  virtual size_t QueryNearestPoint(
      const pnc::Vec2d& position) const;

  virtual bool AppendTrajectoryPoint(
      const pnc::TrajectoryPoint& trajectory_point);

  virtual bool AppendTrajectoryPoints(
      const std::vector<pnc::TrajectoryPoint>& trajectory_points);

  virtual bool PrependTrajectoryPoint(
      const pnc::TrajectoryPoint& trajectory_point);

  virtual bool PrependTrajectoryPoints(
      const std::vector<pnc::TrajectoryPoint>& trajectory_points);

  const pnc::TrajectoryPoint& TrajectoryPointAt(const size_t index) const;

  size_t NumOfPoints() const { return size(); }

  virtual void Clear() { clear(); }

  void UpdateRelativeTime(const double dt);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_TRAJECTORY_DISCRETIZED_TRAJECTORY_H_