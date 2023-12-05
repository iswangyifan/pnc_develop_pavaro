/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "dynamic_model.h"
#include "rclcpp/rclcpp.hpp"
#include <memory>

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  // rclcpp::spin(std::make_shared<deepway::simulator::DynamicModelNode>());

  rclcpp::executors::MultiThreadedExecutor executor;
  auto dynamic_model_node = std::make_shared<deepway::simulator::DynamicModelNode>();
  executor.add_node(dynamic_model_node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}