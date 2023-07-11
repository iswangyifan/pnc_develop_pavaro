/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_COMMON_H_
#define COMMON_INTERFACE_ROS_COMMON_H_

#include <string>

#include "common_msgs/msg/header.hpp"
#include "common_msgs/msg/path_point.hpp"
#include "common_msgs/msg/point2_d.hpp"
#include "common_msgs/msg/point3_d.hpp"
#include "common_msgs/msg/trajectory_point.hpp"
#include "common_msgs/msg/vector3_d.hpp"

#include "header.pb.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace pnc {

void HeaderConversion(const common_msgs::msg::Header& msg,
                      pnc::Header* const proto) {
  proto->set_timestamp_sec(static_cast<double>(msg.timestamp_sec));
  proto->set_module_name(static_cast<std::string>(msg.module_name));
  proto->set_sequence_num(static_cast<uint32_t>(msg.sequence_num));
  proto->set_lidar_timestamp(static_cast<uint64_t>(msg.lidar_timestamp));
  proto->set_camera_timestamp(static_cast<uint64_t>(msg.camera_timestamp));
  proto->set_radar_timestamp(static_cast<uint64_t>(msg.radar_timestamp));
  proto->set_version(static_cast<uint32_t>(msg.version));
  proto->set_frame_id(static_cast<std::string>(msg.frame_id));
}

void HeaderConversion(const pnc::Header& proto,
                      common_msgs::msg::Header* const msg) {
  msg->timestamp_sec = proto.timestamp_sec();
  msg->module_name = proto.module_name();
  msg->sequence_num = proto.sequence_num();
  msg->lidar_timestamp = proto.lidar_timestamp();
  msg->camera_timestamp = proto.camera_timestamp();
  msg->radar_timestamp = proto.radar_timestamp();
  msg->version = proto.version();
  msg->frame_id = proto.frame_id();
}

void Point2DConversion(const common_msgs::msg::Point2D& msg,
                       pnc::Point2D* const proto) {
  proto->set_x(static_cast<double>(msg.x));
  proto->set_y(static_cast<double>(msg.y));
}

void Point3DConversion(const common_msgs::msg::Vector3D& msg,
                       pnc::Point3D* const proto) {
  proto->set_x(static_cast<double>(msg.x));
  proto->set_y(static_cast<double>(msg.y));
  proto->set_z(static_cast<double>(msg.z));
}

void Point3DConversion(const common_msgs::msg::Point3D& msg,
                       pnc::Point3D* const proto) {
  proto->set_x(static_cast<double>(msg.x));
  proto->set_y(static_cast<double>(msg.y));
  proto->set_z(static_cast<double>(msg.z));
}

void PathPointConversion(const common_msgs::msg::PathPoint& msg,
                         pnc::PathPoint* const proto) {
  proto->set_x(static_cast<double>(msg.x));
  proto->set_y(static_cast<double>(msg.y));
  proto->set_z(static_cast<double>(msg.z));
  proto->set_theta(static_cast<double>(msg.theta));
  proto->set_kappa(static_cast<double>(msg.kappa));
  proto->set_dkappa(static_cast<double>(msg.dkappa));
  proto->set_ddkappa(static_cast<double>(msg.ddkappa));
  proto->set_s(static_cast<double>(msg.s));
  proto->set_theta_sub(static_cast<double>(msg.theta_sub));
}

void PathPointConversion(const pnc::PathPoint& proto,
                         common_msgs::msg::PathPoint* const msg) {
  msg->x = proto.x();
  msg->y = proto.y();
  msg->z = proto.z();
  msg->theta = proto.theta();
  msg->kappa = proto.kappa();
  msg->dkappa = proto.dkappa();
  msg->ddkappa = proto.ddkappa();
  msg->s = proto.s();
  msg->theta_sub = proto.theta_sub();
}

void TrajectoryPointConversion(const common_msgs::msg::TrajectoryPoint& msg,
                               pnc::TrajectoryPoint* const proto) {
  PathPointConversion(msg.path_point, proto->mutable_path_point());
  proto->set_v(static_cast<double>(msg.v));
  proto->set_a(static_cast<double>(msg.a));
  proto->set_da(static_cast<double>(msg.da));
  proto->set_relative_time(static_cast<double>(msg.relative_time));
}

void TrajectoryPointConversion(const pnc::TrajectoryPoint& proto,
                               common_msgs::msg::TrajectoryPoint* const msg) {
                    
  PathPointConversion(proto.path_point(), &(msg->path_point));
  msg->v = proto.v();
  msg->a = proto.a();
  msg->da = proto.da();
  msg->relative_time = proto.relative_time();
}

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_COMMON_H_