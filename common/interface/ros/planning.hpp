/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_PLANNING_H_
#define COMMON_INTERFACE_ROS_PLANNING_H_

#include "planning_msgs/msg/planning.hpp"
#include "planning.pb.h"
#include "common/interface/ros/common.hpp"

namespace deepway {
namespace pnc {

void PlanningConversion(
    const deepway::planning::ADCTrajectory& proto,
    planning_msgs::msg::Planning* const msg_ptr) {

}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_PLANNING_H_