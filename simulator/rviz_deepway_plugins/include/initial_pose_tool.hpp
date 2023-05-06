/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef RVIZ_DEEPWAY_PLUGINS__TOOLS__POSE_ESTIMATE__INITIAL_POSE_TOOL_HPP_
#define RVIZ_DEEPWAY_PLUGINS__TOOLS__POSE_ESTIMATE__INITIAL_POSE_TOOL_HPP_

#include <QObject>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"

#include "pose_tool.hpp"
#include "visibility_control.hpp"

namespace rviz_common {
class DisplayContext;
namespace properties {
class StringProperty;
class QosProfileProperty;
} // namespace properties
} // namespace rviz_common

namespace deepway {
namespace simulator {
class RVIZ_DEEPWAY_PLUGINS_PUBLIC InitialPoseTool : public PoseTool {
  Q_OBJECT

public:
  InitialPoseTool();

  ~InitialPoseTool() override;

  void onInitialize() override;

protected:
  void onPoseSet(double x, double y, double theta) override;

private Q_SLOTS:
  void updateTopic();

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      publisher_;
  rclcpp::Clock::SharedPtr clock_;

  rviz_common::properties::StringProperty *topic_property_;
  rviz_common::properties::QosProfileProperty *qos_profile_property_;

  rclcpp::QoS qos_profile_;
};

} // namespace simulator
} // namespace deepway

#endif // RVIZ_DEEPWAY_PLUGINS__TOOLS__POSE_ESTIMATE__INITIAL_POSE_TOOL_HPP_
