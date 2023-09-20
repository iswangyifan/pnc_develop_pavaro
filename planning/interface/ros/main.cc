/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstdlib>
#include <memory>
#include <boost/program_options.hpp>

#include "rclcpp/rclcpp.hpp"
#include "planning/interface/ros/planning_node.h"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif


int main(int argc, char** argv) {
  //TODO(ronglei): fix the bug which start planning using ros2 commond, like lanunch.
  // help
  // boost::program_options::options_description desc("Allowed options");
  // desc.add_options()
  //   ("version,v", "print version string")
  //   ("help,h", "produce help message");
  // boost::program_options::variables_map vm;
  // try {
  //   boost::program_options::store(boost::program_options::parse_command_line(argc, argv, desc), vm);
  // } catch (...) {
  //   vm.count("help");
  //   std::cout << desc << std::endl;
  //   exit(-1);
  // }

  // boost::program_options::notify(vm);
  // if (vm.count("version")) {
  //   std::cout << "Planning Node Version: " << VERSION << std::endl;
  //   exit(1);
  // }
  // if (vm.count("help")) {
  //   // printf("%d\n", desc);
  //   std::cout << desc << std::endl;
  //   exit(1);
  // }
  // std::cout << "version: " << VERSION << std::endl;
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto planning_node = std::make_shared<PlanningNode>("planning");
  executor.add_node(planning_node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}