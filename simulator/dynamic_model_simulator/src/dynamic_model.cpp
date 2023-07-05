
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "dynamic_model.h"

#include "common/file/file.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace deepway {
namespace simulator {

void DynamicModeNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("sim_mode", "");
  std::string gflag_config_file_path, sim_mode;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("sim_mode", sim_mode);
  if (sim_mode == "p") {
    perfect_sim_ = true;
  }
  AINFO << "sim_mode: " << (perfect_sim_ ? "perfect_sim" : "kinematics_sim");

  // init gflag param
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path);
  // get truck config
  auto truck_config = deepway::pnc::TruckConfigProvider::GetConfig();

  d_ = truck_config.tractor_rear_axle_to_hitch();  // d>0 lizhou //d<0 guozhou
  tractor_rear_to_back_ = truck_config.tractor_config().back_overhang_length();
  tractor_length_ = truck_config.tractor_config().length();
  tractor_width_ = truck_config.tractor_config().width();
  tractor_height_ = truck_config.tractor_config().height();
  l_1_ = truck_config.tractor_config().wheel_base();
  steer_ratio_ = truck_config.tractor_config().steer_ratio();

  trailer_rear_to_back_ = truck_config.trailer_config().back_overhang_length();
  trailer_length_ = truck_config.trailer_config().length();
  trailer_width_ = truck_config.trailer_config().width();
  trailer_height_ = truck_config.trailer_config().height();
  l_2_ = truck_config.trailer_config().wheel_base();
}

void DynamicModeNode::Reset() {
  x_1_ = 0.0;
  y_1_ = 0.0;
  theta_1_ = 0.0;
  v_x1_ = 0.0;

  x_2_ = 0.0 - d_ - l_2_;
  y_2_ = 0.0;
  theta_2_ = 0.0;
  v_x2_ = 0.0;

  delta_ = 0.0;
  v_p_ = 0.0;

  planning_traj_.trajectory_point.clear();
}

void DynamicModeNode::UpdateDynamicModelWithPerfectControl() {
  auto temp_time = this->get_clock()->now();
  auto t = (temp_time - traj_time_).seconds();
  if (t >= 7.9) {
    planning_traj_.trajectory_point.clear();
  }
  const auto& traj_points = planning_traj_.trajectory_point;
  int size = traj_points.size();
  if (size == 0) {
    // x_1_ = 0.0;
    // y_1_ = 0.0;
    // theta_1_ = 0.0;
    v_x1_ = 0.0;
  } else if (size == 1) {
    const auto& point = traj_points.front();
    x_1_ = point.path_point.x;
    y_1_ = point.path_point.y;
    theta_1_ = point.path_point.theta;
    v_x1_ = 0;
    acc_cmd = 0.0;
  } else {
    for (int i = 0; i < size; i++) {
      if (traj_points[i].relative_time >= t) {
        x_1_ = traj_points[i].path_point.x;
        y_1_ = traj_points[i].path_point.y;
        theta_1_ = traj_points[i].path_point.theta;
        v_x1 = traj_points[i].v;
        acc_cmd_ = traj_points[i].a;
        break;
      }
    }
  }

  // update trailer
  CalculateTrailerPose();
  v_x2_ = v_x1_;
}

void DynamicModeNode::UpdateDynamicModel() {
  auto temp_time = this->get_clock()->now();
  auto t = (temp_time - sim_time_).seconds();
  sim_time_ = temp_time;

  double lamda = theta_1_ - theta_2_;
  // delta_ = steer_angle_cmd_ * sin(rand());
  delta_ = steer_angle_cmd_;

  // tractor
  double tractor_v_x = v_x1_ * std::cos(theta_1_);
  double tractor_acc_x = acc_cmd_ * std::cos(theta_1_);
  double tractor_v_y = v_x1_ * std::sin(theta_1_);
  double tractor_acc_y = acc_cmd_ * std::sin(theta_1_);
  double d_theta_1 = v_x1_ * std::tan(delta_) / l_1_;

  v_x1_ += acc_cmd_ * t;  // update v_x1_
  x_1_ = x_1_ + tractor_v_x * t +
         1.0 / 2.0 * tractor_acc_x * t * t;  // update x_1_
  y_1_ = y_1_ + tractor_v_y * t +
         1.0 / 2.0 * tractor_acc_y * t * t;  // update y_1_
  theta_1_ += d_theta_1 * t;

  // trailer
  double trailer_v_x =
      v_x1_ * std::cos(theta_1_ - lamda) *
      (std::cos(lamda) + d_ * std::sin(lamda) * std::tan(delta_) / l_1_);
  double trailer_v_y =
      v_x1_ * sin(theta_1_ - lamda) *
      (std::cos(lamda) + d_ * std::sin(lamda) * std::tan(delta_) / l_1_);
  double d_theta_2 =
      v_x1_ *
      (std::sin(lamda) - d_ * std::cos(lamda) * std::tan(delta_) / l_1_) / l_2_;

  x_2_ += trailer_v_x * t;
  y_2_ += trailer_v_y * t;
  theta_2_ += d_theta_2 * t;
  v_x2_ = std::hypot(trailer_v_x, trailer_v_y);

  // hinge_point
  double hinge_x = x_1_ - d_ * std::cos(theta_1_);
  double hinge_y = y_1_ - d_ * std::sin(theta_1_);
  x_2_ = hinge_x - l_2_ * std::cos(theta_2_);
  y_2_ = hinge_y - l_2_ * std::sin(theta_2_);
}

void DynamicModeNode::CalculateTrailerPose() {
  // update x_2_ y_2_ theta_2_
  double new_d = -d_;
  double anchor_x = x_1_ + new_d * std::cos(theta_1_);
  double anchor_y = y_1_ + new_d * std::sin(theta_1_);

  double new_l_2 = l_2_;
  x_2_ = anchor_x - new_l_2 * std::cos(theta_1_);
  y_2_ = anchor_y - new_l_2 * std::sin(theta_1_);

  theta_2_ = theta_1_;
}

void DynamicModeNode::ResetLocalizationCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << "Receive reset loc command !";
  Reset();
  x_1_ = msg->pose.pose.position.x;
  y_1_ = msg->pose.pose.position.y;
  theta_1_ = tf2::getYaw(msg->pose.pose.orientation);
  CalculateTrailerPose();
}

void DynamicModeNode::TimerCallback() {
  // TODO
  if (perfect_sim_) {
    UpdateDynamicModelWithPerfectControl();
  } else {
    UpdateDynamicModel();
  }

  // publish loc
  // PublishLoc();

  // publish chassis
  // PublishChassis();

  // publish trailer pose
  // PublishTrailerPose();

  // publish tf
  PublishTF();
}

void DynamicModeNode::PlanningTrajCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  planning_traj_ = *msg;
  traj_time_ = this->get_clock()->now();
}

void DynamicModeNode::MarkerTimerCallback() {
  visualization_msgs::msg::MarkerArray marker_array;
  // display tractor model
  visualization_msgs::msg::Marker tractor_marker;
  tractor_marker.header.frame_id = "map";
  tractor_marker.ns = "tractor";
  if (marker_array.markers.empty()) {
    tractor_marker.id = 0;
  } else {
    tractor_marker.id = marker_array.markers.back().id + 1;
  }
  tractor_marker.type = 1;
  tractor_marker.action = 0;
  tractor_marker.scale.x = tractor_length_;
  tractor_marker.scale.y = tractor_width_;
  tractor_marker.scale.z = tractor_height_;
  tractor_marker.color.b = 0.0;
  tractor_marker.color.g = 0.0;
  tractor_marker.color.r = 1.0;
  tractor_marker.color.a = 0.5;

  double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;
  double tractor_box_center_x = x_1_ + shift_dis * std::cos(theta_1_);
  double tractor_box_center_y = y_1_ + shift_dis * std::sin(theta_1_);
  tractor_marker.pose.position.x = tractor_box_center_x;
  tractor_marker.pose.position.y = tractor_box_center_y;
  tractor_marker.pose.position.z = 0.0;
  tf2::Quaternion temp_qua;
  temp_qua.setRPY(0.0, 0.0, theta_1_);
  tractor_marker.pose.orientation.x = temp_qua.x();
  tractor_marker.pose.orientation.y = temp_qua.y();
  tractor_marker.pose.orientation.z = temp_qua.z();
  tractor_marker.pose.orientation.w = temp_qua.w();
  marker_array.markers.push_back(tractor_marker);

  // display trailer model
  visualization_msgs::msg::Marker trailer_marker;
  trailer_marker.header.frame_id = "map";
  trailer_marker.ns = "trailer";
  if (marker_array.markers.empty()) {
    trailer_marker.id = 0;
  } else {
    trailer_marker.id = marker_array.markers.back().id + 1;
  }
  trailer_marker.type = 1;
  trailer_marker.action = 0;
  trailer_marker.scale.x = trailer_length_;
  trailer_marker.scale.y = trailer_width_;
  trailer_marker.scale.z = trailer_height_;
  trailer_marker.color.b = 1.0;
  trailer_marker.color.g = 1.0;
  trailer_marker.color.r = 1.0;
  trailer_marker.color.a = 0.4;

  shift_dis = (trailer_length_) / 2.0 - trailer_rear_to_back_;
  double trailer_box_center_x = x_2_ + shift_dis * std::cos(theta_2_);
  double trailer_box_center_y = y_2_ + shift_dis * std::sin(theta_2_);
  trailer_marker.pose.position.x = trailer_box_center_x;
  trailer_marker.pose.position.y = trailer_box_center_y;
  trailer_marker.pose.position.z = 0.0;
  temp_qua.setRPY(0.0, 0.0, theta_2_);
  trailer_marker.pose.orientation.x = temp_qua.x();
  trailer_marker.pose.orientation.y = temp_qua.y();
  trailer_marker.pose.orientation.z = temp_qua.z();
  trailer_marker.pose.orientation.w = temp_qua.w();
  marker_array.markers.push_back(trailer_marker);

  // display hinge point
  // visualization_msgs::msg::Marker hinge_marker;

  // marker_array.markers.push_back(hinge_marker);
  marker_pub_->publish(marker_array);
}

void DynamicModeNode::PublishTF() {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";

  t.transform.translation.x = x_1_;
  t.transform.translation.y = y_1_;
  t.transform.translation.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, theta_1_);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  tf_br_->sendTransform(t);
}

}  // namespace simulator
}  // namespace deepway