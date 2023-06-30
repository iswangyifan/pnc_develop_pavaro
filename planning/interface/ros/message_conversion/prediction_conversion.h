/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PREDICTION_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PREDICTION_CONVERSION_H_

#include "perception_msgs/msg/prediction_obstacles.hpp"
#include "prediction_obstacle.pb.h"

void PredictionConversion(
    const perception_msgs::msg::PredictionObstacles::SharedPtr msg_ptr, 
    deepway::pnc::PredictionObstacles* const proto_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PREDICTION_CONVERSION_H_