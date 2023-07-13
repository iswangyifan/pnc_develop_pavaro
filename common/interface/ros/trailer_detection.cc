/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"


namespace deepway {
namespace pnc {

void TrailerDetectionConversion(
   const perception_msgs::msg::TrailerDetection::SharedPtr msg_ptr, 
   TrailerDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());

AERROR << msg_ptr->header.timestamp_sec;

  proto_ptr->set_valid(msg_ptr->valid);
  proto_ptr->set_theta(msg_ptr->theta);
  // proto_ptr->set_error_code();
}

} // namespace pnc
} // namespace deepway