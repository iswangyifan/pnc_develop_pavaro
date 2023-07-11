/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/common.hpp"

namespace deepway {
namespace pnc {

void PerceptionObstacleConversion(
    const perception_msgs::msg::EmObstacle& msg,
    deepway::pnc::PerceptionObstacle* const proto_ptr) {
  proto_ptr->set_id(msg.id);
  Point3DConversion(msg.position, proto_ptr->mutable_position());
  proto_ptr->set_heading(msg.theta);
  Point3DConversion(msg.velocity, proto_ptr->mutable_velocity());
  Point3DConversion(msg.acceleration, proto_ptr->mutable_acceleration());
  proto_ptr->set_length(msg.length);
  proto_ptr->set_width(msg.width);
  proto_ptr->set_height(msg.height);
  
  for (const auto& p : msg.polygon_point) {
    auto polygon_point = proto_ptr->add_polygon_point();
    Point3DConversion(p, polygon_point);
  }
  
  proto_ptr->set_type(static_cast<PerceptionObstacle::Type>(msg.type));
  proto_ptr->set_sub_type(static_cast<PerceptionObstacle::SubType>(msg.sub_type));
  // proto_ptr->set_height_above_ground(0.0);
  
  auto lane_ids = proto_ptr->mutable_lane_ids();
  size_t i = 0;
  for (const auto& id : msg.lane_ids) {
    lane_ids->at(i++) = id;
  }
}

} // namespace pnc
} // namespace deepway