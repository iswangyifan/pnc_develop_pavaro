/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_TRAILER_DETECTION_H_
#define COMMON_INTERFACE_ROS_TRAILER_DETECTION_H_

#include "perception_msgs/msg/trailer_detection.hpp"
#include "trailer_detection.pb.h"
#include "common/interface/ros/common.hpp"


namespace deepway {
namespace pnc {

void TrailerDetectionConversion(
   const perception_msgs::msg::TrailerDetection::SharedPtr msg_ptr, 
   deepway::pnc::TrailerDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_valid(msg_ptr->valid);
  proto_ptr->set_theta(msg_ptr->theta);
  // proto_ptr->set_error_code();
}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_TRAILER_DETECTION_H_