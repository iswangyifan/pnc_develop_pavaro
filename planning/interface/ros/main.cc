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

  rclcpp::init(argc, argv);
  auto planning_node = std::make_shared<PlanningNode>("planning");
  // auto planning_node = std::make_shared<rclcpp::Node>("planning");
  
  rclcpp::WallRate loop_rate(10);
  while (rclcpp::ok()) {
    planning_node->Run();
    rclcpp::spin_some(planning_node);
    loop_rate.sleep();
  }
  
  return 0;
}