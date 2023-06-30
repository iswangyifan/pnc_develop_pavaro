/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PLANNING_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PLANNING_CONVERSION_H_

#include "planning_msgs/msg/planning.hpp"
#include "planning.pb.h"

void PlanningConversion(
    const deepway::planning::ADCTrajectory& proto,
    planning_msgs::msg::Planning* const msg_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PLANNING_CONVERSION_H_