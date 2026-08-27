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
   * @return Returns true if initialization is successful.
   */
  bool Init(double wheelbase, double lookahead_dist_ratio,
            double min_lookahead_dist);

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
   * @brief Search for the lookahead point on the path.
   * @param path The sequence of path points to follow.
   * @param vehicle_state The current vehicle state.
   * @param lookahead_dist The lookahead distance.
   * @param target_point The found target point.
   * @return Returns true if a target point is found.
   */
  bool SearchTargetPoint(const std::vector<pnc::PathPoint>& path,
                         const Eigen::Vector4d& vehicle_state,
                         const double lookahead_dist,
                         pnc::PathPoint* const target_point);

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
   * @param vehicle_state The current vehicle state.
   * @param lookahead_dist The lookahead distance.
   * @return The extrapolated virtual target point.
   */
  pnc::PathPoint ExtrapolateTargetBeyondEnd(
      const pnc::PathPoint& last_point,
      const Eigen::Vector4d& vehicle_state, double lookahead_dist) const;

  double wheelbase_ = 0.0;
  double lookahead_dist_ratio_ = 0.0;
  double min_lookahead_dist_ = 0.0;
  bool is_initialized_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_PURE_PURSUIT_H_