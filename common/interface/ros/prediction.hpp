/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_PREDICTION_H_
#define COMMON_INTERFACE_ROS_PREDICTION_H_

#include "common/interface/ros/common.hpp"
#include "common/interface/ros/perception_obstacle.hpp"
#include "perception_msgs/msg/prediction_obstacles.hpp"
#include "prediction_obstacle.pb.h"

namespace deepway {
namespace pnc {

void PredictionTrajectoryConversion(
    const perception_msgs::msg::PredictionTrajectory& msg,
    deepway::pnc::PredictionTrajectory* const proto_ptr) {
  proto_ptr->set_probability(msg.probability);

  auto proto_trajectory = proto_ptr->mutable_trajectory();
  // proto_trajectory->set_name();
  for (const auto& msg_obj : msg.trajectory) {
    auto proto_obj = proto_trajectory->add_trajectory_point();
    TrajectoryPointConversion(msg_obj, proto_obj);
  }
}

void PredictionObstacleConversion(
    const perception_msgs::msg::PredictionObstacle& msg,
    deepway::pnc::PredictionObstacle* const proto_ptr) {
  PerceptionObstacleConversion(msg.perception_obstacle,
                               proto_ptr->mutable_perception_obstacle());
  for (const auto& msg_obj : msg.prediction_trajectory) {
    auto proto_obj = proto_ptr->add_prediction_trajectory();
    PredictionTrajectoryConversion(msg_obj, proto_obj);
  }
  proto_ptr->set_is_static(msg.is_static);
  proto_ptr->set_is_caution(msg.is_caution);
}

void PredictionConversion(
    const perception_msgs::msg::PredictionObstacles::SharedPtr msg_ptr,
    deepway::pnc::PredictionObstacles* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  for (const auto& msg_obj : msg_ptr->prediction_obstacle) {
    auto proto_obj = proto_ptr->add_prediction_obstacle();
    PredictionObstacleConversion(msg_obj, proto_obj);
  }
  // proto_ptr->set_error_code();
}

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_PREDICTION_H_