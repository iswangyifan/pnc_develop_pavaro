/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_LOCALIZATION_H_
#define COMMON_INTERFACE_ROS_LOCALIZATION_H_

#include "localization_msgs/msg/localize_output.hpp"
#include "localization.pb.h"
#include "common/interface/ros/common.hpp"

namespace deepway {
namespace pnc {

void LocalizationConversion(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg_ptr, 
    deepway::pnc::Localization* const proto_ptr) {

}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_LOCALIZATION_H_