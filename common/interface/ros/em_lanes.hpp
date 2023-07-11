/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/common.hpp"
#include "perception_msgs/msg/em_lanes.hpp"
#include "em_lane.pb.h"

namespace deepway {
namespace pnc {

void EmLanesConversion(
    const perception_msgs::msg::EmLanes::SharedPtr msg_ptr, 
    deepway::pnc::EmLanes* const proto_ptr) {

}

} // namespace pnc
} // namespace deepway