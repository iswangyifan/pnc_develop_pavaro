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

int main(int argc, char const* argv[]) {
  rclcpp::init(argc, argv);

  auto non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> other_args;
  for (auto& bean : non_ros_args) {
    other_args.push_back(&bean.front());
  }

  boost::program_options::options_description desc("Allowed options");
  desc.add_options()("version,v", "print version string")(
      "help,h", "produce help message");
  boost::program_options::variables_map vm;
  try {
    boost::program_options::store(
        boost::program_options::parse_command_line(other_args.size(),
                                                   other_args.data(), desc),
        vm);
  } catch (...) {
    vm.count("help");
    std::cout << desc << std::endl;
    exit(-1);
  }

  boost::program_options::notify(vm);
  if (vm.count("version")) {
    std::cout << "Control Node Version: " << VERSION << std::endl;
    exit(1);
  }
  if (vm.count("help")) {
    // printf("%d\n", desc);
    std::cout << desc << std::endl;
    exit(1);
  }
  AINFO << "Control Node Version: " << VERSION;

  rclcpp::spin(std::make_shared<ControlNode>("control"));

  rclcpp::shutdown();

  return 0;
}
