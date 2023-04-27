/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#define _USE_MATH_DEFINES
#include "initial_pose_tool.hpp"

#include <string>

#include "rclcpp/qos.hpp"

#include "rviz_common/display_context.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/properties/qos_profile_property.hpp"
#include "rviz_common/properties/string_property.hpp"

namespace deepway {
namespace simulator {

InitialPoseTool::InitialPoseTool() : qos_profile_(5) {
  shortcut_key_ = 'p';

  topic_property_ = new rviz_common::properties::StringProperty(
      "Topic", "initialpose",
      "The topic on which to publish initial pose estimates.",
      getPropertyContainer(), SLOT(updateTopic()), this);

  qos_profile_property_ = new rviz_common::properties::QosProfileProperty(
      topic_property_, qos_profile_);
}

InitialPoseTool::~InitialPoseTool() = default;

void InitialPoseTool::onInitialize() {
  PoseTool::onInitialize();
  qos_profile_property_->initialize(
      [this](rclcpp::QoS profile) { this->qos_profile_ = profile; });
  setName("2D Pose Estimate");
  updateTopic();
}

void InitialPoseTool::updateTopic() {
  // available
  rclcpp::Node::SharedPtr raw_node =
      context_->getRosNodeAbstraction().lock()->get_raw_node();
  publisher_ = raw_node->template create_publisher<
      geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_property_->getStdString(), qos_profile_);
  clock_ = raw_node->get_clock();
}

void InitialPoseTool::onPoseSet(double x, double y, double theta) {
  std::string fixed_frame = context_->getFixedFrame().toStdString();

  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = fixed_frame;
  pose.header.stamp = clock_->now();

  pose.pose.pose.position.x = x;
  pose.pose.pose.position.y = y;
  pose.pose.pose.position.z = 0.0;

  pose.pose.pose.orientation = orientationAroundZAxis(theta);

  pose.pose.covariance[6 * 0 + 0] = 0.5 * 0.5;
  pose.pose.covariance[6 * 1 + 1] = 0.5 * 0.5;
  pose.pose.covariance[6 * 5 + 5] = M_PI / 12.0 * M_PI / 12.0;

  logPose("estimate", pose.pose.pose.position, pose.pose.pose.orientation,
          theta, fixed_frame);

  publisher_->publish(pose);
}

} // namespace simulator
} // namespace deepway

#include <pluginlib/class_list_macros.hpp> // NOLINT
PLUGINLIB_EXPORT_CLASS(deepway::simulator::InitialPoseTool,
                       rviz_common::Tool)
