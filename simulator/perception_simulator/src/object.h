/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_OBJECT_H_
#define SIMULATOR_OBJECT_H_

#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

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

struct TrajectoryPoint {
  TrajectoryPoint() {}
  TrajectoryPoint(double _x, double _y, double _theta, double _v, double _t)
      : x(_x), y(_y), theta(_theta), v(_v), t(_t) {}
  double x;
  double y;
  double theta;
  double v;
  double t;
};

class Object {
 public:
  Object() = default;
  Object(const geometry_msgs::msg::PoseWithCovarianceStamped &psd);
  ~Object() = default;
  void Reset();

  int id_;
  ObjectClass object_class_;
  double start_v_;
  double start_time_;
  double life_time_;
  double path_class_;
  ObjectPathClass object_path_class_;
  double length_;
  double width_;
  double height_;
  double start_x_;
  double start_y_;
  double start_heading_;

  double remaining_time_;
  double x_;
  double y_;
  double heading_;
  double v_;

  double traj_time_ = 3.0;
  double traj_time_resolution_ = 0.1;
  std::vector<TrajectoryPoint> trajectory_;

  int nearest_lane_id_ = -1;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_OBJECT_H_