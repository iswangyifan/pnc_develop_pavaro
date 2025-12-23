/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"


namespace deepway {
namespace pnc {

void TrailerDetectionConversion(
   const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg_ptr, 
   TrailerDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_valid(msg_ptr->valid());
  proto_ptr->set_theta(msg_ptr->angle());
  // proto_ptr->set_error_code();
}

} // namespace pnc
} // namespace deepway