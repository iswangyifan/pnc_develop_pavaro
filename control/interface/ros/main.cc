/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <boost/program_options.hpp>
#include <cstdlib>
#include <memory>

#include "common/data_manager/data_manager.h"
#include "common/logger/logger.h"
#include "common/util/coordinate.h"
#include "control/interface/ros/control_node.h"
#include "rclcpp/rclcpp.hpp"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif

int main(int argc, char const *argv[]) {
  rclcpp::init(argc, argv);

  auto control_node = std::make_shared<ControlNode>("control");

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    20, true);
  executor.add_node(control_node);

  executor.spin();

  return 0;
}
