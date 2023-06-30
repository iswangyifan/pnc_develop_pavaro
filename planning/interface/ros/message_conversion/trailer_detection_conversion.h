/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_TRAILER_DETECTION_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_TRAILER_DETECTION_CONVERSION_H_

#include "perception_msgs/msg/trailer_detection.hpp"
#include "trailer_detection.pb.h"

void TrailerDetectionConversion(
    const perception_msgs::msg::TrailerDetection::SharedPtr msg_ptr, 
    deepway::pnc::TrailerDetection* const proto_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_TRAILER_DETECTION_CONVERSION_H_