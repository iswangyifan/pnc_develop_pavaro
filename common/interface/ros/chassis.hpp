/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_CHASSIS_H_
#define COMMON_INTERFACE_ROS_CHASSIS_H_

#include "chassis_msgs/msg/brake_info.hpp"
#include "chassis_msgs/msg/throttle_info.hpp"
#include "chassis_msgs/msg/steer_info.hpp"
#include "chassis_msgs/msg/vehicle_speed_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "chassis_msgs/msg/gear_box_info.hpp"

#include "chassis.pb.h"
#include "common/interface/ros/common.hpp"

namespace deepway {
namespace pnc {

void BrakeInfoConversion(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg_ptr, 
    deepway::pnc::BrakeInfo* const proto_ptr) {

}

void ThrottleInfoConversion(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg_ptr, 
    deepway::pnc::ThrottleInfo* const proto_ptr) {

}

void SteerInfoConversion(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg_ptr, 
    deepway::pnc::SteerInfo* const proto_ptr) {

}

void VehicleSpeedInfoConversion(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg_ptr, 
    deepway::pnc::VehicleSpeedInfo* const proto_ptr) {

}

void VehicleBodyInfoConversion(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg_ptr, 
    deepway::pnc::VehicleBodyInfo* const proto_ptr) {

}

void GearBoxInfoConversion(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg_ptr, 
    deepway::pnc::GearBoxInfo* const proto_ptr) {

}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_CHASSIS_H_