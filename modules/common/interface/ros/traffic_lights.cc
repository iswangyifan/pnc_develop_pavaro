/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

void TrafficLightsConversion(
    const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg_ptr, 
    TrafficLights* proto_ptr) {
  // header
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->mutable_traffic_light()->Clear();
  for (auto const& msg_object : msg_ptr->objects()) {
    auto* proto_light = proto_ptr->add_traffic_light();
    const auto& box3d = msg_object.box3d();
    if (box3d.center_size() >= 3) {
      proto_light->mutable_position()->set_x(box3d.center(0));
      proto_light->mutable_position()->set_y(box3d.center(1));
      proto_light->mutable_position()->set_z(box3d.center(2));
    } else {
      ADEBUG << "TrafficLightsConversion: box3d center_size="
             << box3d.center_size() << " < 3, skip position";
    }
    if (msg_object.type().type() ==
        perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN) {
      proto_light->set_color(deepway::pnc::TrafficLight::RED);
    } else if (msg_object.type().type() ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_MOVABLE) {
      proto_light->set_color(deepway::pnc::TrafficLight::GREEN);
    } else if (msg_object.type().type() ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_UNMOVABLE) {
      proto_light->set_color(deepway::pnc::TrafficLight::YELLOW);
    }
    proto_light->set_lane_ids(msg_object.box3d().version());
  }
}

} // namespace pnc
} // namespace deepway