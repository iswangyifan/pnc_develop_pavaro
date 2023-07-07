/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_COMMON_H_
#define COMMON_INTERFACE_ROS_COMMON_H_

#include "common_msgs/msg/header.hpp"
#include "common_msgs/msg/point2_d.hpp"
#include "common_msgs/msg/point3_d.hpp"
#include "common_msgs/msg/vector3_d.hpp"
#include "common_msgs/msg/path_point.hpp"
#include "common_msgs/msg/trajectory_point.hpp"
#include "header.pb.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace pnc {

void HeaderConversion(
    const common_msgs::msg::Header& msg,
    pnc::Header* const proto) {

}

void HeaderConversion(
    const pnc::Header& proto,
    common_msgs::msg::Header* const msg) {

}

void Point2DConversion(
    const common_msgs::msg::Point2D& msg,
    pnc::Point2D* const proto) {

}

void Point3DConversion(
    const common_msgs::msg::Point3D& msg,
    pnc::Point3D* const proto) {

}

void PathPointConversion(
    const common_msgs::msg::PathPoint& msg,
    pnc::PathPoint* const proto) {

}

void PathPointConversion(
    const pnc::PathPoint& proto,
    common_msgs::msg::PathPoint* const msg) {

}

void TrajectoryPointConversion(
    const common_msgs::msg::TrajectoryPoint& msg,
    pnc::TrajectoryPoint* const proto) {

}

void TrajectoryPointConversion(
    const pnc::TrajectoryPoint& proto,
    common_msgs::msg::TrajectoryPoint* const msg) {

}

} // namespace pnc
} // namespace deepway

#endif // COMMON_INTERFACE_ROS_COMMON_H_