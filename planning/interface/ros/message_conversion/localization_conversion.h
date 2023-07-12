/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_LOCALIZATION_CONVERSION_H_
#define PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_LOCALIZATION_CONVERSION_H_

#include "localization_msgs/msg/localize_output.hpp"
#include "localization.pb.h"

void LocalizationConversion(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg_ptr, 
    deepway::pnc::Localization* const proto_ptr) {

}

#endif // PLANNING_INTERFACE_ROS_MESSAGE_CONVERSION_LOCALIZATION_CONVERSION_H_