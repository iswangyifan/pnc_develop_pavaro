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

enum class ObjectType {
  UNKNOW = 0,
  CAR = 1,
  TRUCK = 2,
  PEOPLE = 3,
  BICYCLE = 4,
  STATIC = 5,
};

static std::string Name(const ObjectType& type) {
  switch (type) {
    case ObjectType::CAR:
      return "CAR";
    case ObjectType::TRUCK:
      return "TRUCK";
    case ObjectType::PEOPLE:
      return "PEOPLE";
    case ObjectType::BICYCLE:
      return "BICYCLE";
    case ObjectType::STATIC:
      return "STATIC";
    default:
      return "UNKNOW";
  }
}

enum class ObjectPathType {
  UNKNOW = 0,
  LINE = 1,
  CURVE = 2,
  LANE = 3,
};

static std::string Name(const ObjectPathType& type) {
  switch (type) {
    case ObjectPathType::LINE:
      return "LINE";
    case ObjectPathType::LANE:
      return "LANE";
    case ObjectPathType::CURVE:
      return "CURVE";
    default:
      return "UNKNOW";
  }
}

struct TrajectoryPoint {
  TrajectoryPoint() {}

  TrajectoryPoint(
      double _x, double _y, double _theta, double _v, double _t, double _s = 0.0)
      : x(_x), y(_y), theta(_theta), v(_v), t(_t), s(_s) {}

  double x;
  double y;
  double theta;
  double v;
  double t;
  double s;
  double kappa;
};

class Object {
 public:
  Object() = default;
  Object(const geometry_msgs::msg::PoseWithCovarianceStamped& psd);
  // Object(const Object &obj);
  ~Object() = default;
  
  std::string DebugString();

  int id;
  ObjectType object_class;
  double start_v;
  builtin_interfaces::msg::Time start_time;
  double life_time;
  ObjectPathType object_path_type;
  double length;
  double width;
  double height;
  double start_vehicle_x;
  double start_vehicle_y;
  double start_vehicle_heading;
  double remaining_time;
  double v;
  double traj_time = 8.0;
  double traj_time_resolution = 0.1;
  int nearest_lane_id = -1;

  double local_x;
  double local_y;
  double local_heading;
  std::vector<TrajectoryPoint> trajectory;

  double vehicle_x;
  double vehicle_y;
  double vehicle_heading;
  std::vector<TrajectoryPoint> vehicle_trajectory;

  std::shared_ptr<pnc::LineSegments> line_segs = nullptr;

  bool is_use_idm = false;

  bool is_lead_vehicle = false;
  double a = 0.0;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_OBJECT_H_