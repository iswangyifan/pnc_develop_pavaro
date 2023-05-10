/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "curve_display.hpp"

#include <memory>

#include "rviz_common/properties/int_property.hpp"
#include "rviz_common/properties/ros_topic_property.hpp"

namespace deepway {
namespace simulator {

MarkerArrayDisplay::MarkerArrayDisplay()
    : rviz_common::RosTopicDisplay<visualization_msgs::msg::MarkerArray>() {}

void MarkerArrayDisplay::onInitialize() {
  RTDClass::onInitialize();
//   marker_common_->initialize(context_, scene_node_);

  topic_property_->setValue("visualization_marker_array");
  topic_property_->setDescription(
      "visualization_msgs::MarkerArray topic to subscribe to.");
}

void MarkerArrayDisplay::load(const rviz_common::Config& config) {
  Display::load(config);
//   marker_common_->load(config);
}

void MarkerArrayDisplay::processMessage(
    visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
//   marker_common_->addMessage(msg);
}

void MarkerArrayDisplay::update(float wall_dt, float ros_dt) {
//   marker_common_->update(wall_dt, ros_dt);
}

void MarkerArrayDisplay::reset() {
  RosTopicDisplay::reset();
//   marker_common_->clearMarkers();
}

}  // namespace simulator
}  // namespace deepway

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(deepway::simulator::MarkerArrayDisplay,
                       rviz_common::Display)
