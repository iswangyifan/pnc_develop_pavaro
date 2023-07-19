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
  rclcpp::spin(control_node);
  rclcpp::shutdown();

  // deepway::pnc::PathPoint point;
  // point.set_x(1);
  // point.set_y(0);
  // point.set_theta(0);

  // deepway::pnc::LocalizePose localize_pose_1;
  // localize_pose_1.x = 0;
  // localize_pose_1.y = 0;
  // localize_pose_1.heading = 0;

  // deepway::pnc::LocalizePose localize_pose_2;
  // localize_pose_2.x = 10;
  // localize_pose_2.y = 0;
  // localize_pose_2.heading = 0;

  // deepway::pnc::PathPointPropagate(localize_pose_1, localize_pose_2, &point);
  // AINFO << "x: " << point.x() << ",y: " << point.y();

  // double x = 1;
  // double y = 1;
  // double theta = 0;
  // deepway::pnc::TransformLocalToVehicleCoord(10, 1, 0, &x, &y, &theta);
  // AINFO << "x: " << x << ",y: " << y;

  // deepway::pnc::TransformVehicleToLocalCoord(10, 1, 0, &x, &y, &theta);

  // AINFO << "x: " << x << ",y: " << y;

  return 0;
}
