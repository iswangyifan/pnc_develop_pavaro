/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_MESSAGE_COORDINATE_TRANSFORM_H_
#define MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_MESSAGE_COORDINATE_TRANSFORM_H_

#include "common_msgs/proto/LocalizeState.pb.h"
#include "common_msgs/proto/PathPoint.pb.h"
#include "common_msgs/proto/TrajectoryPoint.pb.h"
#include "coordinate_transform.h"

namespace deepway {
namespace simulator {

inline void FillLocalizeState(common_msgs::msg::LocalizeState* state,
                              const Pose2d& pose) {
  if (state == nullptr) return;
  state->set_x(pose.x);
  state->set_y(pose.y);
  state->set_theta(pose.heading);
}

template <typename PointT>
void TransformPoint(PointT* point, const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  transform.TransformPoint(&x, &y);
  point->set_x(x);
  point->set_y(y);
}

template <typename PointT>
void TransformVector(PointT* point, const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  transform.TransformVector(&x, &y);
  point->set_x(x);
  point->set_y(y);
}

inline void TransformPathPoint(common_msgs::msg::PathPoint* point,
                               const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  double theta = point->theta();
  transform.TransformPoint(&x, &y, &theta);
  point->set_x(x);
  point->set_y(y);
  point->set_theta(theta);
  if (point->has_theta_sub()) {
    point->set_theta_sub(transform.TransformHeading(point->theta_sub()));
  }
}

inline void TransformTrajectoryPoint(common_msgs::msg::TrajectoryPoint* point,
                                     const CoordinateTransformer& transform) {
  if (point == nullptr || !point->has_path_point()) return;
  TransformPathPoint(point->mutable_path_point(), transform);
}

inline void TransformObstacle(perception_em_msgs::msg::EmObstacle* obstacle,
                              const CoordinateTransformer& transform) {
  if (obstacle == nullptr) return;
  if (obstacle->has_position()) {
    double x = obstacle->position().x();
    double y = obstacle->position().y();
    double theta = obstacle->theta();
    transform.TransformPoint(&x, &y, &theta);
    obstacle->mutable_position()->set_x(x);
    obstacle->mutable_position()->set_y(y);
    obstacle->set_theta(theta);
  }
  if (obstacle->has_velocity()) {
    TransformVector(obstacle->mutable_velocity(), transform);
  }
  if (obstacle->has_acceleration()) {
    TransformVector(obstacle->mutable_acceleration(), transform);
  }
  for (int i = 0; i < obstacle->polygon_point_size(); ++i) {
    TransformPoint(obstacle->mutable_polygon_point(i), transform);
  }
}

inline void TransformPredictionObstacle(
    perception_em_msgs::msg::PredictionObstacle* obstacle,
    const CoordinateTransformer& transform) {
  if (obstacle == nullptr) return;
  if (obstacle->has_perception_obstacle()) {
    TransformObstacle(obstacle->mutable_perception_obstacle(), transform);
  }
  for (int i = 0; i < obstacle->prediction_trajectory_size(); ++i) {
    auto* trajectory = obstacle->mutable_prediction_trajectory(i);
    for (int j = 0; j < trajectory->trajectory_size(); ++j) {
      TransformTrajectoryPoint(trajectory->mutable_trajectory(j), transform);
    }
  }
}

// Shared by ordinary and recorded virtual predictions. The caller resolves the
// source pose before this function rewrites the output's coordinate origin.
inline void TransformPrediction(
    perception_em_msgs::msg::PredictionObstacles* message,
    const Pose2d& target_pose, const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  FillLocalizeState(message->mutable_local_localize_state(), target_pose);
  FillLocalizeState(message->mutable_global_localize_state(), target_pose);
  for (int i = 0; i < message->prediction_obstacle_size(); ++i) {
    TransformPredictionObstacle(message->mutable_prediction_obstacle(i),
                                transform);
  }
}

}  // namespace simulator
}  // namespace deepway

#endif  // MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_MESSAGE_COORDINATE_TRANSFORM_H_
