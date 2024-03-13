/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstdlib>
#include <memory>
#include <boost/program_options.hpp>

#include "rclcpp/rclcpp.hpp"
#include "planning/interface/ros/planning_node.h"
#include "common/logger/logger.h"

#ifndef VERSION
#define VERSION "UNKNOWN"
#endif


int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> other_args;
  for (auto& bean : non_ros_args) {
    other_args.push_back(&bean.front());
  }

  boost::program_options::options_description desc("Allowed options");
  desc.add_options()
    ("version,v", "print version string")
    ("help,h", "produce help message");
   boost::program_options::variables_map vm;
    try { 
      boost::program_options::store(
          boost::program_options::parse_command_line(
              other_args.size(), other_args.data(), desc), vm);
   } catch (...) {
    vm.count("help");
    std::cout << desc << std::endl;
    exit(-1);
  }

  boost::program_options::notify(vm);
  if (vm.count("version")) {
    std::cout << "Planning Node Version: " << VERSION << std::endl;
    exit(1);
  }
  if (vm.count("help")) {
    // printf("%d\n", desc);
    std::cout << desc << std::endl;
    exit(1);
  }

  AINFO << "Planning Node Version: " << VERSION;
  
  rclcpp::executors::MultiThreadedExecutor executor;
  auto planning_node = std::make_shared<PlanningNode>("planning");
  executor.add_node(planning_node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}