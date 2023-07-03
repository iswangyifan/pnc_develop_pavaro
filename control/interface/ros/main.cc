/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <boost/program_options.hpp>
#include <cstdlib>
#include <memory>

#include "control/interface/ros/control_node.h"
#include "rclcpp/rclcpp.hpp"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

int main(int argc, char const *argv[]) {
  rclcpp::init(argc, argv);

  auto control_node = std::make_shared<ControlNode>("control");

  control_node->Init();

  rclcpp::WallRate loop_rate(50);

  while (rclcpp::ok()) {
    control_node->Run();
    rclcpp::spin_some(control_node);
    loop_rate.sleep();
  }

  return 0;
}
