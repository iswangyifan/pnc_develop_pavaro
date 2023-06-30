/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PAD_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PAD_CONVERSION_H_

#include "pad_msgs/msg/pad.hpp"
#include "pad.pb.h"

void PadConversion(
    const pad_msgs::msg::Pad::SharedPtr msg_ptr, 
    deepway::pnc::PadMessage* const proto_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_PAD_CONVERSION_H_