/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_TRAJECTORY_ANALYZER_H_
#define CONTROL_COMMON_TRAJECTORY_ANALYZER_H_

#include <memory>

#include "common/math/box2d.h"
#include "common/math/vec2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning.pb.h"


namespace deepway {
namespace control {
class TrajectoryAnalyzer {
 public:
  TrajectoryAnalyzer() = default;
  TrajectoryAnalyzer(
      const planning::ADCTrajectory *planning_published_trajectory);
  ~TrajectoryAnalyzer() = default;
  /**
   * @brief get sequence number of the trajectory
   * @return sequence number.
   */
  unsigned int seq_num() { return seq_num_; }

  /**
   * @brief query a point of trajectory that its absolute time is closest
   * to the give time.
   * @param t absolute time for query
   * @return a point of trajectory
   */
  pnc::TrajectoryPoint QueryNearestPointByAbsoluteTime(const double t) const;

  /**
   * @brief query a point of trajectory that its relative time is closest
   * to the give time. The time is relative to the first pointof trajectory
   * @param t relative time for query
   * @return a point of trajectory
   */
  pnc::TrajectoryPoint QueryNearestPointByRelativeTime(const double t) const;

  /**
   * @brief query a point of trajectory that its position is closest
   * to the given position.
   * @param x value of x-coordination in the given position
   * @param y value of y-coordination in the given position
   * @return a point of trajectory
   */
  pnc::TrajectoryPoint QueryNearestPointByPosition(const double x,
                                                   const double y) const;


  //  return a point on trajectory, the point may be a point of trajectory
  //  or interpolated by two adjacent points of trajectory
  pnc::TrajectoryPoint QueryMatchedTrajectoryPoint(const double x,
                                             const double y) const;

  /**
   * @brief convert a position with theta and speed to trajectory frame,
   * - longitudinal and lateral direction to the trajectory
   * @param x x-value of the position
   * @param y y-value of the position
   * @param theta heading angle on the position
   * @param v speed on the position
   * @param matched_point matched point on trajectory for the given position
   * @param ptr_s longitudinal distance
   * @param ptr_s_dot longitudinal speed
   * @param ptr_d lateral distance
   * @param ptr_d_dot lateral speed
   */
  void ToTrajectoryFrame(const double x, const double y, const double theta,
                         const double v, const pnc::PathPoint &matched_point,
                         double *ptr_s, double *ptr_s_dot, double *ptr_d,
                         double *ptr_d_dot) const;

  /**
   * @brief Transform the current trajectory points to the center of mass(COM)
   * of the vehicle, given the distance from rear wheels to the center of mass.
   * @param rear_to_com_distance Distance from rear wheels to
   *        the vehicle's center of mass.
   */
  void TrajectoryTransformToCOM(const double rear_to_com_distance);

  /**
   * @brief Compute the position of center of mass(COM) of the vehicle,
   *        given the distance from rear wheels to the center of mass.
   * @param rear_to_com_distance Distance from rear wheels to
   *        the vehicle's center of mass.
   * @param path_point PathPoint along the published planning trajectory.
   * @return The position of the vehicle's center of mass.
   */
  pnc::Vec2d ComputeCOMPosition(const double rear_to_com_distance,
                                const pnc::PathPoint &path_point) const;

  /**
   * @brief get all points of the trajectory
   * @return a vector of trajectory points
   */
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
  unsigned int seq_num_ = 0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_TRAJECTORY_ANALYZER_H_