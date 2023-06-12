/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_TRAJECTORY_ANALYZER_H_
#define CONTROL_COMMON_TRAJECTORY_ANALYZER_H_

#include <memory>

#include "common/math/box2d.h"
#include "common/math/vec2d.h"

#include "planning.pb.h"
#include "common/truck_state/truck_state_provider.h"


namespace deepway {
namespace control {
class TrajectoryAnalyzer {
 public:
  TrajectoryAnalyzer() = default;
  TrajectoryAnalyzer(
      const planning::ADCTrajectory *planning_published_trajectory);
  ~TrajectoryAnalyzer() = default;

  pnc::TrajectoryPoint QueryNearestPointByAbsoluteTime(const double t) const;
  pnc::TrajectoryPoint QueryNearestPointByRelativeTime(const double t) const;

  pnc::TrajectoryPoint QueryNearestPointByPosition(const double x,
                                                   const double y) const;


  pnc::TrajectoryPoint QueryMatchedTrajectoryPoint(const double x,
                                             const double y) const;

  void ToTrajectoryFrame(const double x, const double y, const double theta,
                         const double v, const pnc::PathPoint &matched_point,
                         double *ptr_s, double *ptr_s_dot, double *ptr_d,
                         double *ptr_d_dot) const;


  const std::vector<pnc::TrajectoryPoint> &trajectory_points() const;

  bool ResampleTrajectory(const std::vector<double> &ref_time,
                          std::vector<pnc::TrajectoryPoint> &ret);

 private:
  pnc::TrajectoryPoint FindMinDistancePoint(const pnc::TrajectoryPoint &p0,
                                            const pnc::TrajectoryPoint &p1,
                                            const double x,
                                            const double y) const;

  std::vector<pnc::TrajectoryPoint> trajectory_points_;
  std::vector<double> relative_time_;
  double header_time_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_TRAJECTORY_ANALYZER_H_