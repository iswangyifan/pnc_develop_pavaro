/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_CHASSIS_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_CHASSIS_CONVERSION_H_

#include "chassis_msgs/msg/chassis.hpp"
#include "chassis.pb.h"

void ChassisConversion(
    const chassis_msgs::msg::Chassis::SharedPtr msg_ptr, 
    deepway::pnc::Chassis* const proto_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_CHASSIS_CONVERSION_H_