
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "object.h"

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

namespace deepway {
namespace simulator {

Object::Object(const geometry_msgs::msg::PoseWithCovarianceStamped &psd) {
  id_ = (int)psd.pose.covariance[0];
  if ((int)psd.pose.covariance[8] == 0) {
    object_class_ = ObjectClass::CAR;
  } else if ((int)psd.pose.covariance[8] == 1) {
    object_class_ = ObjectClass::TRUCK;
  } else if ((int)psd.pose.covariance[8] == 2) {
    object_class_ = ObjectClass::PEOPLE;
  } else if ((int)psd.pose.covariance[8] == 3) {
    object_class_ = ObjectClass::BICYCLE;
  } else if ((int)psd.pose.covariance[8] == 4) {
    object_class_ = ObjectClass::STATIC;
  } else {
    object_class_ = ObjectClass::UNKNOW;
  }
  start_v_ = psd.pose.covariance[1];
  start_time_ = psd.pose.covariance[3];
  life_time_ = psd.pose.covariance[2];
  if ((int)psd.pose.covariance[7] == 0) {
    object_path_class_ = ObjectPathClass::LINE;
  } else if ((int)psd.pose.covariance[7] == 1) {
    object_path_class_ = ObjectPathClass::LANE;
  } else if ((int)psd.pose.covariance[7] == 2) {
    object_path_class_ = ObjectPathClass::CURVE;
  } else {
    object_path_class_ = ObjectPathClass::UNKNOW;
  }

  length_ = psd.pose.covariance[4];
  width_ = psd.pose.covariance[5];
  height_ = psd.pose.covariance[6];
  start_x_ = psd.pose.pose.position.x;
  start_y_ = psd.pose.pose.position.y;
  start_heading_ = tf2::getYaw(psd.pose.pose.orientation);

  Reset();
}

void Object::Reset() {
  remaining_time_ = life_time_ + start_time_;
  x_ = start_x_;
  y_ = start_y_;
  heading_ = start_heading_;
  v_ = start_v_;
  nearest_lane_id_ = -1;
}

}  // namespace simulator
}  // namespace deepway
