/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_PREDICTION_H_
#define COMMON_INTERFACE_ROS_PREDICTION_H_

#include "perception_msgs/msg/prediction_obstacles.hpp"
#include "prediction_obstacle.pb.h"
#include "common/interface/ros/common.hpp"

namespace deepway {
namespace pnc {

void PredictionConversion(
    const perception_msgs::msg::PredictionObstacles::SharedPtr msg_ptr, 
    deepway::pnc::PredictionObstacles* const proto_ptr) {

}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_PREDICTION_H_