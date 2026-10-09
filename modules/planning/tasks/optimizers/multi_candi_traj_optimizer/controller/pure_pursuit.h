/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_PURE_PURSUIT_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_PURE_PURSUIT_H_

#include <string>
#include <vector>

#include <Eigen/Dense>
#include "common/math/vec2d.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class PurePursuitController {
 public:
  PurePursuitController() = default;
  ~PurePursuitController() = default;

  /**
   * @brief Initialize the controller parameters.
   * @param wheelbase Vehicle wheelbase.
   * @param lookahead_dist_ratio The speed gain coefficient for the lookahead
   * distance.
   * @param min_lookahead_dist The minimum lookahead distance.
   * @param use_path_theta Use the heading stored in the path points
   * (path[index].theta()) as the path tangent instead of deriving it from the
   * point positions. Set it only for paths whose theta is a trustworthy
   * heading, i.e. the ego's own path (reference-line points, whose theta is
   * the tangent of the smoothed reference line) and its laterally shifted
   * copies: it is more accurate and immune to point spacing and spurious
   * duplicate points. Keep it false for obstacle prediction trajectories,
   * whose theta is the predicted box yaw and can be 180 deg off the motion
   * direction (prediction stores the box yaw together with a negative speed).
   * @return Returns true if initialization is successful.
   */
  bool Init(double wheelbase, double lookahead_dist_ratio,
            double min_lookahead_dist, bool use_path_theta = false);

  /**
   * @brief Compute the pure pursuit control command.
   * @param path The sequence of path points to follow.
   * @param vehicle_state The current vehicle state.
   * @param steer The calculated front wheel steering angle (in radians),
   * positive for a left turn.
   * @return Returns true if the computation is successful.
   */
  bool ComputeControlCommand(
      const std::vector<pnc::PathPoint>& path,
      const Eigen::Vector4d& vehicle_state, double* const steer);

  bool ComputeControlCommandWithShift(
      const std::vector<pnc::PathPoint>& path,
      const Eigen::Vector4d& vehicle_state, double lat_track_offset, double* const steer);

 private:
  /**
   * @brief Sight angle to a target point, in the frame of a pose (x, y, theta).
   */
  double SightAngle(const double x, const double y, const double theta,
                    const pnc::PathPoint& target) const;

  /**
   * @brief Index of the path point closest to the vehicle's rear axle.
   * @return -1 when the path is empty.
   */
  int FindClosestIndex(const std::vector<pnc::PathPoint>& path,
                       const Eigen::Vector4d& vehicle_state) const;

  /**
   * @brief Reference curvature and baseline sight angle at the vehicle's
   * projection onto the path.
   *
   * Plain pure pursuit settles with a steady-state offset of about Ld^2 / (8R)
   * toward the inside of an arc of radius R, so it cuts corners on entry and
   * overshoots on exit. Feeding forward atan(L * kappa) and driving the
   * feedback with (alpha - alpha_ref) instead of alpha removes that offset:
   * alpha_ref is the sight angle seen from the projection point with the
   * path's own heading, so a vehicle already on the path gets zero feedback.
   * @param path The sequence of path points to follow.
   * @param closest_index Index returned by FindClosestIndex.
   * @param x X of the vehicle's rear axle.
   * @param y Y of the vehicle's rear axle.
   * @param lookahead_dist The lookahead distance.
   * @param fallback_heading Trusted heading used when the path has no usable
   * geometry (a single point, or all points coincident, e.g. the prediction of
   * a stationary object). Must not be path[].theta(), which for prediction
   * trajectories can be 180 deg off the motion direction.
   * @param kappa_ref Curvature at the projection point, 0 on failure.
   * @param alpha_ref Baseline sight angle, 0 on failure.
   * @return False when the curvature cannot be estimated or the baseline
   * target would have to be extrapolated; both outputs are then 0, which
   * degrades to plain pure pursuit.
   */
  bool ComputeReferenceBaseline(const std::vector<pnc::PathPoint>& path,
                                const int closest_index, const double x,
                                const double y, const double lookahead_dist,
                                const double fallback_heading,
                                double* const kappa_ref,
                                double* const alpha_ref) const;

  /**
   * @brief Path curvature at the vehicle's projection, interpolated between
   * the two ends of the segment it falls on so it stays continuous.
   */
  bool InterpolateCurvature(const std::vector<pnc::PathPoint>& path,
                            const int closest_index, const double x,
                            const double y, double* const kappa) const;

  /**
   * @brief Curvature at a path point from the heading change between its
   * neighbours over their arc span. The heading source follows
   * use_path_theta_ (see Init).
   */
  bool PointCurvature(const std::vector<pnc::PathPoint>& path,
                      const int index, double* const kappa) const;

  /**
   * @brief Search for the lookahead point on the path.
   * @param path The sequence of path points to follow.
   * @param anchor_x X of the point the lookahead distance is measured from.
   * @param anchor_y Y of the point the lookahead distance is measured from.
   * @param closest_index Index returned by FindClosestIndex.
   * @param lookahead_dist The lookahead distance.
   * @param fallback_heading Trusted heading used when the path end has no
   * usable geometry (a single point, or all points coincident, e.g. the
   * prediction of a stationary object). Must not be path[].theta(), which for
   * prediction trajectories can be 180 deg off the motion direction. Unused
   * when the controller trusts the path theta (see Init): path[].theta() is
   * taken instead.
   * @param target_point The found target point.
   * @param extrapolated Set when the target had to be projected past the end
   * of the path, meaning it carries no reference geometry.
   * @return Returns true if a target point is found.
   */
  bool SearchTargetPoint(const std::vector<pnc::PathPoint>& path,
                         const double anchor_x, const double anchor_y,
                         const int closest_index, const double lookahead_dist,
                         const double fallback_heading,
                         pnc::PathPoint* const target_point,
                         bool* const extrapolated) const;

  /**
   * @brief Build a virtual target point beyond the end of a finite-length path.
   *
   * When the vehicle has reached or passed the last path point, pinning the
   * target to that fixed point makes pure pursuit curl back toward it once the
   * vehicle overshoots, fabricating a spurious sharp turn. Instead, project a
   * target straight ahead along the last point's heading, kept a full lookahead
   * distance in front of the vehicle, so the controller drives straight out of
   * the path end.
   * @param last_point The last point of the path.
   * @param last_heading Path tangent at the last point, computed geometrically
   * from the point positions by the caller. For a degenerate path (a single
   * point, or all points coincident) the caller falls back to a trusted
   * heading such as the agent's own yaw. Must not be last_point.theta(), which
   * for obstacle prediction trajectories can be 180 deg off the motion
   * direction (prediction stores the box yaw together with a negative speed).
   * When the controller trusts the path theta (see Init) the caller passes
   * last_point.theta() instead, which is then a trustworthy heading.
   * @param anchor_x X of the point the lookahead distance is measured from.
   * @param anchor_y Y of the point the lookahead distance is measured from.
   * @param lookahead_dist The lookahead distance.
   * @return The extrapolated virtual target point.
   */
  pnc::PathPoint ExtrapolateTargetBeyondEnd(const pnc::PathPoint& last_point,
                                            const double last_heading,
                                            const double anchor_x,
                                            const double anchor_y,
                                            double lookahead_dist) const;

  double wheelbase_ = 0.0;
  double lookahead_dist_ratio_ = 0.0;
  double min_lookahead_dist_ = 0.0;
  // See Init: trust path[index].theta() instead of the geometric tangent.
  bool use_path_theta_ = false;
  bool is_initialized_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_PURE_PURSUIT_H_