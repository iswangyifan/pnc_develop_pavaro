
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "object.h"

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace deepway {
namespace simulator {

Object::Object(
    const geometry_msgs::msg::PoseWithCovarianceStamped& psd) {
  
  id = static_cast<int>(psd.pose.covariance[0]);

  if (static_cast<int>(psd.pose.covariance[8]) == 0) {
    object_class = ObjectType::CAR;
  } else if ((int)psd.pose.covariance[8] == 1) {
    object_class = ObjectType::TRUCK;
  } else if ((int)psd.pose.covariance[8] == 2) {
    object_class = ObjectType::PEOPLE;
  } else if ((int)psd.pose.covariance[8] == 3) {
    object_class = ObjectType::BICYCLE;
  } else if ((int)psd.pose.covariance[8] == 4) {
    object_class = ObjectType::STATIC;
  } else {
    object_class = ObjectType::UNKNOW;
  }

  start_v = psd.pose.covariance[1];
  // start_time = psd.pose.covariance[3];
  life_time = psd.pose.covariance[2];

  if (static_cast<int>(psd.pose.covariance[7]) == 0) {
    object_path_type = ObjectPathType::LANE;
  } else if (static_cast<int>(psd.pose.covariance[7]) == 1) {
    object_path_type = ObjectPathType::LINE;
  } else if (static_cast<int>(psd.pose.covariance[7]) == 2) {
    object_path_type = ObjectPathType::CURVE;
  } else {
    object_path_type = ObjectPathType::UNKNOW;
  }

  length = psd.pose.covariance[4];
  width = psd.pose.covariance[5];
  height = psd.pose.covariance[6];

  start_vehicle_x = psd.pose.pose.position.x;
  start_vehicle_y = psd.pose.pose.position.y;
  start_vehicle_heading = tf2::getYaw(psd.pose.pose.orientation);

  remaining_time = life_time;
  v = start_v;
  nearest_lane_id = -1;
  is_use_idm = false;
}

// Object::Object(const Object& obj) {
//   id = obj.id;
//   object_class = obj.object_class;
//   start_v = obj.start_v;
//   start_time = obj.start_time;
//   life_time = obj.life_time;
//   object_path_type = obj.object_path_type;
//   length = obj.length;
//   width = obj.width;
//   height = obj.height;
//   start_vx = obj.start_x;
//   start_y = obj.start_y;
//   start_heading = obj.start_heading;

//   remaining_time = obj.remaining_time;
//   local_x = obj.local_x;
//   local_y = obj.local_y;
//   local_heading = obj.local_heading;
//   v = obj.v;

//   traj_time = obj.traj_time;
//   traj_time_resolution = obj.traj_time_resolution;
//   trajectory = obj.trajectory;

//   nearest_lane_id = obj.nearest_lane_id;
// }

std::string Object::DebugString() {
  std::stringstream ss;
  ss << std::fixed << "id: " << id << "\n"
     << "obj_type: " << Name(object_class) << "\n"
     << "path_type: " << Name(object_path_type) << "\n"
     << "life_time: " << life_time << "\n"
     << "length: " << length << "  width: " << width << "  height: " << height
     << "\n"
     << "start_vehicle_x: " << start_vehicle_x
     << "  start_vehicle_y: " << start_vehicle_y
     << "  start_vehicle_heading: " << start_vehicle_heading 
     << (is_use_idm ? ", use idm" : ", not use idm")
     << "\n";
  return ss.str();
}

}  // namespace simulator
}  // namespace deepway
