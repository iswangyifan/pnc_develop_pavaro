/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"

#include <algorithm>
#include <cmath>

#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

bool PurePursuitController::Init(double wheelbase, double lookahead_dist_ratio,
                                 double min_lookahead_dist) {
  wheelbase_ = wheelbase;
  lookahead_dist_ratio_ = lookahead_dist_ratio;
  min_lookahead_dist_ = min_lookahead_dist;
  is_initialized_ = true;
  return true;
}

bool PurePursuitController::ComputeControlCommand(
    const std::vector<pnc::PathPoint>& path,
    const Eigen::Vector4d& vehicle_state, double* const steer) {
  if (!is_initialized_) {
    AERROR << "PurePursuitController has not been initialized.";
    return false;
  }
  if (path.empty()) {
    AERROR << "Path is empty.";
    return false;
  }
  if (steer == nullptr) {
    AERROR << "Steer pointer is null.";
    return false;
  }

  // 1. Calculate Lookahead Distance
  const double vehicle_speed = vehicle_state(3);  // v from [x, y, theta, v]
  const double lookahead_dist =
      vehicle_speed * lookahead_dist_ratio_ + min_lookahead_dist_;

  // 2. Search for the Target Point
  pnc::PathPoint target_point;
  if (!SearchTargetPoint(path, vehicle_state, lookahead_dist,
                         &target_point)) {
    AWARN << "Failed to find target point.";
    return false;
  }
  // ADEBUG  << "Vehicle x: " << vehicle_state(0)
  //         << ", y: " << vehicle_state(1)
  //         << ", speed: " << vehicle_speed << "; lookahead_dist: " << lookahead_dist;
  // ADEBUG  << "Target point x: " << target_point.x()
  //         << ", y: " << target_point.y();

  // 3. Calculate the steering angle
  // Transform the target point to the vehicle's coordinate system
  const double rear_axle_x = vehicle_state(0);    // x from [x, y, theta, v]
  const double rear_axle_y = vehicle_state(1);    // y from [x, y, theta, v]
  const double rear_axle_yaw = vehicle_state(2);  // theta from [x, y, theta, v]

  const double target_local_x =
      (target_point.x() - rear_axle_x) * std::cos(rear_axle_yaw) +
      (target_point.y() - rear_axle_y) * std::sin(rear_axle_yaw);
  const double target_local_y =
      -(target_point.x() - rear_axle_x) * std::sin(rear_axle_yaw) +
      (target_point.y() - rear_axle_y) * std::cos(rear_axle_yaw);

  // Calculate the angle alpha between the vehicle's longitudinal axis and the
  // target point
  const double alpha = std::atan2(target_local_y, target_local_x);

  // Calculate the front wheel steering angle delta based on pure pursuit
  // geometry
  *steer = std::atan2(2.0 * wheelbase_ * std::sin(alpha), lookahead_dist);

  return true;
}

bool PurePursuitController::ComputeControlCommandWithShift(
      const std::vector<pnc::PathPoint>& path,
      const Eigen::Vector4d& vehicle_state, double lat_track_offset, double* const steer) {
  if (!is_initialized_) {
    AERROR << "PurePursuitController has not been initialized.";
    return false;
  }
  if (path.empty()) {
    AERROR << "Path is empty.";
    return false;
  }
  if (steer == nullptr) {
    AERROR << "Steer pointer is null.";
    return false;
  }

  // 1. Calculate Lookahead Distance
  const double vehicle_speed = vehicle_state(3);  // v from [x, y, theta, v]
  const double lookahead_dist =
      vehicle_speed * lookahead_dist_ratio_ + min_lookahead_dist_;

  // 2. Search for the Target Point
  pnc::PathPoint target_point;
  if (!SearchTargetPoint(path, vehicle_state, lookahead_dist,
                         &target_point)) {
    AWARN << "Failed to find target point.";
    return false;
  }

  // Shift target_point laterally by lat_track_offset toward ego vehicle
  // along the reference line's lateral coordinate system.
  double sin_theta = std::sin(target_point.theta());
  double cos_theta = std::cos(target_point.theta());
  target_point.set_x(target_point.x() + lat_track_offset * (-sin_theta));
  target_point.set_y(target_point.y() + lat_track_offset * cos_theta);

  // 3. Calculate the steering angle
  // Transform the target point to the vehicle's coordinate system
  const double rear_axle_x = vehicle_state(0);    // x from [x, y, theta, v]
  const double rear_axle_y = vehicle_state(1);    // y from [x, y, theta, v]
  const double rear_axle_yaw = vehicle_state(2);  // theta from [x, y, theta, v]

  const double target_local_x =
      (target_point.x() - rear_axle_x) * std::cos(rear_axle_yaw) +
      (target_point.y() - rear_axle_y) * std::sin(rear_axle_yaw);
  const double target_local_y =
      -(target_point.x() - rear_axle_x) * std::sin(rear_axle_yaw) +
      (target_point.y() - rear_axle_y) * std::cos(rear_axle_yaw);

  // Calculate the angle alpha between the vehicle's longitudinal axis and the
  // target point
  const double alpha = std::atan2(target_local_y, target_local_x);

  // Calculate the front wheel steering angle delta based on pure pursuit
  // geometry
  *steer = std::atan2(2.0 * wheelbase_ * std::sin(alpha), lookahead_dist);

  return true;
}

bool PurePursuitController::SearchTargetPoint(
    const std::vector<pnc::PathPoint>& path,
    const Eigen::Vector4d& vehicle_state, const double lookahead_dist,
    pnc::PathPoint* const target_point) {
  if (path.empty()) {
    return false;
  }

  const double rear_axle_x = vehicle_state(0);  // x from [x, y, theta, v]
  const double rear_axle_y = vehicle_state(1);  // y from [x, y, theta, v]
  double min_dist_sq = std::numeric_limits<double>::max();
  int closest_point_index = -1;

  // Find the closest point on the path to the vehicle's rear axle
  for (int i = 0; i < path.size(); ++i) {
    const double dx = path[i].x() - rear_axle_x;
    const double dy = path[i].y() - rear_axle_y;
    const double dist_sq = dx * dx + dy * dy;
    if (dist_sq < min_dist_sq) {
      min_dist_sq = dist_sq;
      closest_point_index = i;
    }
  }

  if (closest_point_index == -1) {
    return false;
  }

  // Boundary protection: if the closest point is the last path point, the
  // vehicle has reached or driven past the end of the finite-length path.
  // Pinning the target to the fixed last point would make pure pursuit curl
  // back toward it once the vehicle overshoots; extrapolate a virtual target
  // straight ahead along the end heading instead.
  if (closest_point_index == static_cast<int>(path.size()) - 1) {
    *target_point =
        ExtrapolateTargetBeyondEnd(path.back(), vehicle_state, lookahead_dist);
    return true;
  }

  // Starting from the closest point, search backwards for the first point with
  // a distance greater than the lookahead distance
  for (int i = closest_point_index; i < path.size(); ++i) {
    const double dx = path[i].x() - rear_axle_x;
    const double dy = path[i].y() - rear_axle_y;
    const double dist = std::sqrt(dx * dx + dy * dy);

    if (dist >= lookahead_dist) {
      // If the found point is the first point, use it directly
      if (i == 0) {
        *target_point = path[i];
        return true;
      }

      // Linearly interpolate between the previous point and the current point
      // to find the exact lookahead point
      const auto& prev_pt = path[i - 1];
      const auto& curr_pt = path[i];
      const double prev_dist =
          std::sqrt(std::pow(prev_pt.x() - rear_axle_x, 2) +
                    std::pow(prev_pt.y() - rear_axle_y, 2));

      const double ratio = (lookahead_dist - prev_dist) / (dist - prev_dist);

      pnc::PathPoint interpolated_path_point;
      interpolated_path_point.set_x(prev_pt.x() +
                                    ratio * (curr_pt.x() - prev_pt.x()));
      interpolated_path_point.set_y(prev_pt.y() +
                                    ratio * (curr_pt.y() - prev_pt.y()));
      *target_point = interpolated_path_point;
      return true;
    }
  }

  // No point beyond the lookahead distance was found before the path ended:
  // the vehicle is near/past the end. Extrapolate straight ahead rather than
  // pinning the target to the last point.
  *target_point =
      ExtrapolateTargetBeyondEnd(path.back(), vehicle_state, lookahead_dist);
  return true;
}

pnc::PathPoint PurePursuitController::ExtrapolateTargetBeyondEnd(
    const pnc::PathPoint& last_point, const Eigen::Vector4d& vehicle_state,
    double lookahead_dist) const {
  const double heading = last_point.theta();
  const double dir_x = std::cos(heading);
  const double dir_y = std::sin(heading);

  // Longitudinal coordinate of the vehicle relative to the last path point,
  // measured along the end heading (positive => vehicle is past the end).
  const double s_vehicle = (vehicle_state(0) - last_point.x()) * dir_x +
                           (vehicle_state(1) - last_point.y()) * dir_y;

  // Keep the target a full lookahead distance ahead of the vehicle so the
  // resulting steering points straight forward along the end heading.
  const double target_s = s_vehicle + lookahead_dist;

  pnc::PathPoint target;
  target.set_x(last_point.x() + target_s * dir_x);
  target.set_y(last_point.y() + target_s * dir_y);
  target.set_theta(heading);
  return target;
}

}  // namespace planning
}  // namespace deepway