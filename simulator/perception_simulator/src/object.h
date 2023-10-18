/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_OBJECT_H_
#define SIMULATOR_OBJECT_H_

#include <fstream>
#include <vector>
#include "common/math/line_segments.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace deepway {
namespace simulator {

enum class ObjectClass {
  UNKNOW = 0,
  CAR = 1,
  TRUCK = 2,
  PEOPLE = 3,
  BICYCLE = 4,
  STATIC = 5,
};

static std::string Name(const ObjectClass &type) {
  switch (type) {
    case ObjectClass::CAR:
      return "CAR";
    case ObjectClass::TRUCK:
      return "TRUCK";
    case ObjectClass::PEOPLE:
      return "PEOPLE";
    case ObjectClass::BICYCLE:
      return "BICYCLE";
    case ObjectClass::STATIC:
      return "STATIC";
    default:
      return "UNKNOW";
  }
}

enum class ObjectPathClass {
  UNKNOW = 0,
  LINE = 1,
  CURVE = 2,
  LANE = 3,
};

static std::string Name(const ObjectPathClass &type) {
  switch (type) {
    case ObjectPathClass::LINE:
      return "LINE";
    case ObjectPathClass::LANE:
      return "LANE";
    case ObjectPathClass::CURVE:
      return "CURVE";
    default:
      return "UNKNOW";
  }
}

struct TrajectoryPoint {
  TrajectoryPoint() {}
  TrajectoryPoint(double _x, double _y, double _theta, double _v, double _t)
      : x(_x), y(_y), theta(_theta), v(_v), t(_t) {}
  double x;
  double y;
  double theta;
  double v;
  double t;
  double s;
  double kappa;
};

struct Object {
  Object() = default;
  Object(const geometry_msgs::msg::PoseWithCovarianceStamped &psd);
  // Object(const Object &obj);
  ~Object() = default;
  std::string DebugString();

  int id;
  ObjectClass object_class;
  double start_v;
  builtin_interfaces::msg::Time start_time;
  double life_time;
  ObjectPathClass object_path_class;
  double length;
  double width;
  double height;
  double start_x, start_vehicle_x;
  double start_y, start_vehicle_y;
  double start_heading, start_vehicle_heading;
  double remaining_time;
  double v;
  double traj_time = 8.0;
  double traj_time_resolution = 0.1;
  int nearest_lane_id = -1;

  double x;
  double y;
  double heading;
  std::vector<TrajectoryPoint> trajectory;

  double vehicle_x;
  double vehicle_y;
  double vehicle_heading;
  std::vector<TrajectoryPoint> vehicle_trajectory;

  std::shared_ptr<pnc::LineSegments> line_segs=nullptr;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_OBJECT_H_