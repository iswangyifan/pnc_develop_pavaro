/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEEPWAY_PLUGINS_CURVE_DISPLAY_HPP_
#define SIMULATOR_DEEPWAY_PLUGINS_CURVE_DISPLAY_HPP_

#include <memory>

#include "rviz_common/ros_topic_display.hpp"
// #include "rviz_default_plugins/displays/marker/marker_common.hpp"
#include "visibility_control.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {
class RVIZ_DEEPWAY_PLUGINS_PUBLIC MarkerArrayDisplay
    : public rviz_common::RosTopicDisplay<
          visualization_msgs::msg::MarkerArray> {
 public:
  MarkerArrayDisplay();

  void onInitialize() override;
  void load(const rviz_common::Config& config) override;

  void update(float wall_dt, float ros_dt) override;

  void reset() override;

 private:
  void processMessage(
      visualization_msgs::msg::MarkerArray::ConstSharedPtr array) override;

  //   std::unique_ptr<rviz_default_plugins::display::MarkerCommon>
  //       marker_common_;
};
}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEEPWAY_PLUGINS_CURVE_DISPLAY_HPP_