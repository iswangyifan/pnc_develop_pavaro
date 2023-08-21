
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "dynamic_model.h"

#include <fstream>

#include "common/file/file.h"
#include "common/math/math_utils.h"
#include "common/util/coordinate.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace deepway {
namespace simulator {

void DynamicModelNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("control_mode", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  std::string gflag_config_file_path, control_mode, truck_config_file;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("control_mode", control_mode);
  this->get_parameter("truck_config_file", truck_config_file);
  if (control_mode == "p") {
    control_mode_ = ControlMode::PERFECT;
    AINFO << "control_mode: perfect";
  } else if (control_mode == "k") {
    control_mode_ = ControlMode::KINEMATICS;
    AINFO << "control_mode: kinematics";
  } else if (control_mode == "t") {
    control_mode_ = ControlMode::TORQUE;
    AINFO << "control_mode: torque";
  } else {
    // default perfect
    AINFO << "control_mode: perfect";
  }

  // init gflag param
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path);
  deepway::pnc::FLAGS_truck_config_file = truck_config_file;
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

  min_vehicle_acc_ = -truck_config.tractor_config().max_deceleration();
  max_vehicle_acc_ = truck_config.tractor_config().max_acceleration();
  min_vehicle_speed_ = truck_config.min_vehicle_speed() / 3.6;
  max_vehicle_speed_ = truck_config.max_vehicle_speed() / 3.6;

  R = truck_config.wheel_rolling_radius();
  M = truck_config.tractor_config().tractor_mass_min_limit() +
      truck_config.tractor_config().tractor_mass_max_limit();
  M /= 2.0;
}

void DynamicModelNode::Reset() {
  x_1_ = default_start_x_;
  y_1_ = default_start_y_;
  theta_1_ = default_start_heading_;
  v_x1_ = 0.0;

  x_2_ = 0.0 - d_ - l_2_;
  y_2_ = 0.0;
  theta_2_ = 0.0;
  v_x2_ = 0.0;

  delta_ = 0.0;
  v_p_ = 0.0;

  planning_traj_ = nullptr;
}

void DynamicModelNode::UpdateDynamicModelWithPerfectControl() {
  if (!planning_traj_) {
    v_x1_ = 0;
    acc_cmd_ = 0.0;
    CalculateTrailerPose();
    v_x2_ = v_x1_;
    return;
  }

  auto temp_time = this->get_clock()->now();
  auto t = (temp_time - planning_traj_time_).seconds();
  if (t >= 7.9) {
    planning_traj_->trajectory_point.clear();
  }
  const auto& traj_points = planning_traj_->trajectory_point;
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
    acc_cmd_ = 0.0;
  } else {
    for (int i = 0; i < size; i++) {
      if (traj_points[i].relative_time >= t) {
        x_1_ = traj_points[i].path_point.x;
        y_1_ = traj_points[i].path_point.y;
        theta_1_ = traj_points[i].path_point.theta;
        v_x1_ = traj_points[i].v;
        acc_cmd_ = traj_points[i].a;
        break;
      }
    }
  }

  // update trailer
  CalculateTrailerPose();
  v_x2_ = v_x1_;
}

void DynamicModelNode::UpdateDynamicModel() {
  const auto t = control_time_;

  double lamda = theta_1_ - theta_2_;
  delta_ = wheel_angle_;

  // tractor
  double tractor_v_x = v_x1_ * std::cos(theta_1_);
  double tractor_acc_x = acc_cmd_ * std::cos(theta_1_);
  double tractor_v_y = v_x1_ * std::sin(theta_1_);
  double tractor_acc_y = acc_cmd_ * std::sin(theta_1_);
  double d_theta_1 = v_x1_ * std::tan(delta_) / l_1_;

  double cal_v = v_x1_ + acc_cmd_ * t;
  if (cal_v >= 0) {
    v_x1_ = cal_v;
  } else {
    v_x1_ = 0.0;
    tractor_v_x = 0.0;
    tractor_v_y = 0.0;
    tractor_acc_x = 0.0;
    tractor_acc_y = 0.0;
    d_theta_1 = 0.0;
  }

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

void DynamicModelNode::CalculateTrailerPose() {
  // update x_2_ y_2_ theta_2_
  double new_d = -d_;
  double anchor_x = x_1_ + new_d * std::cos(theta_1_);
  double anchor_y = y_1_ + new_d * std::sin(theta_1_);

  double new_l_2 = l_2_;
  x_2_ = anchor_x - new_l_2 * std::cos(theta_1_);
  y_2_ = anchor_y - new_l_2 * std::sin(theta_1_);

  theta_2_ = theta_1_;
}

void DynamicModelNode::ResetLocalizationCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << "Receive reset loc command !";
  Reset();
  x_1_ = msg->pose.pose.position.x;
  y_1_ = msg->pose.pose.position.y;
  theta_1_ = tf2::getYaw(msg->pose.pose.orientation);
  CalculateTrailerPose();
}

void DynamicModelNode::ResetInitStateCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  if (msg->header.frame_id != "reset_init_state") {
    return;
  }
  AINFO << "Receive reset init state command !";
  x_1_ = msg->pose.pose.position.x;
  y_1_ = msg->pose.pose.position.y;
  theta_1_ = msg->pose.pose.position.z;
  v_x1_ = msg->pose.pose.orientation.x;
  acc_cmd_ = msg->pose.pose.orientation.y;
}

void DynamicModelNode::TimerCallback() {
  if (control_mode_ == ControlMode::PERFECT) {
    UpdateDynamicModelWithPerfectControl();
  } else {
    // UpdateDynamicModel();
    if (acc_cmd_ < min_vehicle_acc_) {
      acc_cmd_ = min_vehicle_acc_;
    } else if (acc_cmd_ > max_vehicle_acc_) {
      acc_cmd_ = max_vehicle_acc_;
    }

    if (v_x1_ < min_vehicle_speed_) {
      v_x1_ = min_vehicle_speed_;
    } else if (v_x1_ > max_vehicle_speed_) {
      v_x1_ = max_vehicle_speed_;
    }
  }

  // publish loc
  PublishLoc();

  // publish chassis
  PublishChassis();

  // publish trailer pose
  PublishTrailerPose();

  // publish tf
  PublishTF();
}

void DynamicModelNode::PlanningTrajCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  planning_traj_time_ = this->get_clock()->now();
  if (!planning_traj_) {
    planning_traj_ = std::make_unique<planning_msgs::msg::Planning>(*msg);
  } else {
    *planning_traj_ = *msg;
  }
  // change vehicle to local
  double local_x, local_y, local_theta;
  for (std::size_t i = 0; i < planning_traj_->trajectory_point.size(); i++) {
    local_x = planning_traj_->trajectory_point[i].path_point.x;
    local_y = planning_traj_->trajectory_point[i].path_point.y;
    local_theta = planning_traj_->trajectory_point[i].path_point.theta;
    pnc::TransformVehicleToLocalCoord(x_1_, y_1_, theta_1_, &local_x, &local_y,
                                      &local_theta);
    planning_traj_->trajectory_point[i].path_point.x = local_x;
    planning_traj_->trajectory_point[i].path_point.y = local_y;
    planning_traj_->trajectory_point[i].path_point.theta = local_theta;
  }
}

double DynamicModelNode::CalAccFromTorque(double torque) {
  double val_1 = torque / R;
  double val_2 = Ca * P_rou * A * v_x1_ * v_x1_ / 2.0;
  double val_3 = M * g * std::sin(theta_slope);
  double val_4 = f * M * g * std::cos(theta_slope);
  double F = val_1 - (val_2 + val_3 + val_4);
  return F / M;
}

void DynamicModelNode::ControlCmdCallback(
    const control_msgs::msg::Control::SharedPtr msg) {
  const auto& now = pnc::Time::NowInSeconds();
  if (control_mode_ == ControlMode::TORQUE) {
    if (msg->wheel_torque > 0) {
      acc_cmd_ = CalAccFromTorque(msg->wheel_torque);
    } else {
      acc_cmd_ = msg->decelerate;
    }
  } else {
    acc_cmd_ = msg->acceleration;
  }
  wheel_angle_ = pnc::ToRadian(msg->steering / steer_ratio_);
  if (control_cmd_time_stamp_ > 0) {
    control_time_ = now - control_cmd_time_stamp_;
  }
  control_cmd_time_stamp_ = now;
  UpdateDynamicModel();
}

void DynamicModelNode::MarkerTimerCallback() {
  visualization_msgs::msg::MarkerArray marker_array;
  // display tractor model
  visualization_msgs::msg::Marker tractor_marker;
  // tractor_marker.header.frame_id = "map";
  tractor_marker.header.frame_id = "base_link";
  // tractor_marker.header.stamp = this->get_clock()->now();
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
  // double tractor_box_center_x = x_1_ + shift_dis * std::cos(theta_1_);
  double tractor_box_center_x = shift_dis;
  // double tractor_box_center_y = y_1_ + shift_dis * std::sin(theta_1_);
  double tractor_box_center_y = 0.0;
  tractor_marker.pose.position.x = tractor_box_center_x;
  tractor_marker.pose.position.y = tractor_box_center_y;
  tractor_marker.pose.position.z = 0.0;
  tf2::Quaternion temp_qua;
  // temp_qua.setRPY(0.0, 0.0, theta_1_);
  temp_qua.setRPY(0.0, 0.0, 0.0);
  tractor_marker.pose.orientation.x = temp_qua.x();
  tractor_marker.pose.orientation.y = temp_qua.y();
  tractor_marker.pose.orientation.z = temp_qua.z();
  tractor_marker.pose.orientation.w = temp_qua.w();
  marker_array.markers.push_back(tractor_marker);

  // display trailer model
  if (is_trailer_) {
    visualization_msgs::msg::Marker trailer_marker;
    trailer_marker.header.frame_id = "map";
    trailer_marker.header.stamp = this->get_clock()->now();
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
  }

  // marker_array.markers.push_back(hinge_marker);
  marker_pub_->publish(marker_array);
  // publish overlay text
  PublishOverlayText();
}

void DynamicModelNode::PublishLoc() {
  localization_msgs::msg::LocalizeOutput loc;
  static int loc_seq_num = 1;
  loc.header.sequence_num = loc_seq_num++;
  loc.header.timestamp_sec = pnc::Time::NowInSeconds();
  loc.header.module_name = "localization";
  loc.header.frame_id = "map";
  // loc.sequence
  loc.sys_time_us = pnc::Time::NowInSeconds();
  // loc.utc_time_sec =
  loc.local_localize_state = localization_msgs::msg::LocalizeOutput::TRACKING_L;
  // loc.local_localize_result.sequence
  loc.local_localize_result.sys_time_us = pnc::Time::NowInSeconds();  //?
  tf2::Quaternion temp_qua;
  temp_qua.setRPY(0.0, 0.0, theta_1_);
  loc.local_localize_result.rotation.qx = temp_qua.x();
  loc.local_localize_result.rotation.qy = temp_qua.y();
  loc.local_localize_result.rotation.qz = temp_qua.z();
  loc.local_localize_result.rotation.qw = temp_qua.w();
  loc.local_localize_result.euler_ypr.x = 0.0;
  loc.local_localize_result.euler_ypr.y = 0.0;
  loc.local_localize_result.euler_ypr.z = theta_1_;
  loc.local_localize_result.position.x = x_1_;
  loc.local_localize_result.position.y = y_1_;
  loc.local_localize_result.position.z = 0.0;
  loc.local_localize_result.velocity.x = v_x1_ * std::cos(theta_1_);
  loc.local_localize_result.velocity.y = v_x1_ * std::sin(theta_1_);
  loc.local_localize_result.velocity.z = 0.0;
  loc.local_localize_result.velocity_in_vehicle.x = v_x1_;
  loc.local_localize_result.velocity_in_vehicle.y = 0.0;
  loc.local_localize_result.velocity_in_vehicle.z = 0.0;
  loc.local_localize_result.angular_velocity_in_vehicle.x = 0.0;
  loc.local_localize_result.angular_velocity_in_vehicle.y = 0.0;
  loc.local_localize_result.angular_velocity_in_vehicle.z =
      v_x1_ * std::tan(delta_) / l_1_;
  loc.local_localize_result.linear_acceleration_in_vehicle.x = acc_cmd_;
  loc.local_localize_result.linear_acceleration_in_vehicle.y = 0.0;
  loc.local_localize_result.linear_acceleration_in_vehicle.z = 0.0;
  // loc.global_localize_result
  loc.global_localize_result.global_level.yaw = theta_1_;
  loc.global_localize_result.global_level.mercator_x = x_1_;
  loc.global_localize_result.global_level.mercator_y = y_1_;

  loc_pub_->publish(std::move(loc));
}

void DynamicModelNode::PublishChassis() {
  static int seq_num = 1;
  // brake_info
  canbus_chassis_msgs::msg::BrakeInfo brake_info;
  brake_info.header.sequence_num = seq_num;
  brake_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_brakeinfo_pub_->publish(std::move(brake_info));
  // gear_box_info
  canbus_chassis_msgs::msg::GearBoxInfo gear_box_info;
  gear_box_info.header.sequence_num = seq_num;
  gear_box_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_gearboxinfo_pub_->publish(std::move(gear_box_info));
  // throttle_info
  canbus_chassis_msgs::msg::ThrottleInfo throttle_info;
  throttle_info.header.sequence_num = seq_num;
  throttle_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_throttleinfo_pub_->publish(std::move(throttle_info));
  // vehicle_speed_info
  canbus_chassis_msgs::msg::VehicleSpeedInfo vehicle_speed_info;
  vehicle_speed_info.header.sequence_num = seq_num;
  vehicle_speed_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  vehicle_speed_info.header.module_name = "canbus";
  vehicle_speed_info.header.frame_id = "map";
  vehicle_speed_info.isvalid = true;
  vehicle_speed_info.speed = v_x1_;
  vehicle_speed_info.acceleration = acc_cmd_;
  vehicle_speed_info.direction = canbus_chassis_msgs::msg::VehicleSpeedInfo::FORWARD;
  chassis_vehiclespeedinfo_pub_->publish(std::move(vehicle_speed_info));
  // wheel_speed_info
  canbus_chassis_msgs::msg::WheelSpeedInfo wheel_speed_info;
  wheel_speed_info.header.sequence_num = seq_num;
  wheel_speed_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_wheelspeedinfo_pub_->publish(std::move(wheel_speed_info));
  // vehicle_body_info
  canbus_chassis_msgs::msg::VehicleBodyInfo vehicle_body_info;
  vehicle_body_info.header.sequence_num = seq_num;
  vehicle_body_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  vehicle_body_info.is_trailer_jointed = is_trailer_;
  chassis_vehiclebodyinfo_pub_->publish(std::move(vehicle_body_info));
  // steer_info
  canbus_chassis_msgs::msg::SteerInfo steer_info;
  steer_info.header.sequence_num = seq_num;
  steer_info.header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_steerinfo_pub_->publish(std::move(steer_info));

  seq_num++;
}

void DynamicModelNode::PublishTrailerPose() {
  perception_em_msgs::msg::TrailerDetection trailer_pose_msg;
  static int trailer_pose_msg_seq_num = 1;
  trailer_pose_msg.header.sequence_num = trailer_pose_msg_seq_num++;
  trailer_pose_msg.header.timestamp_sec = pnc::Time::NowInSeconds();
  trailer_pose_msg.header.module_name = "perception";
  trailer_pose_msg.valid = is_trailer_;
  trailer_pose_msg.theta = theta_2_;
  trailer_pose_pub_->publish(std::move(trailer_pose_msg));
}

void DynamicModelNode::PublishTF() {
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

void DynamicModelNode::PublishOverlayText() {
  // planning overlay
  rviz_2d_overlay_msgs::msg::OverlayText planning_ov_msg;
  std::stringstream planning_ss;
  planning_ss << std::fixed;
  if (planning_traj_) {
    planning_ss << "traj_timestamp: "
                << pnc::Time::NowInDateWithSec(
                       planning_traj_->header.timestamp_sec)
                << "\n";
    planning_ss << "scenario_type:  ";
    if (planning_traj_->scenario_type ==
        planning_msgs::msg::Planning::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    }
    planning_ss << "\n";
    planning_ss << "stage_type:  ";
    if (planning_traj_->stage_type == planning_msgs::msg::Planning::NO_STAGE) {
      planning_ss << "NO_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE) {
      planning_ss << "LANE_FOLLOW_DEFAULT_STAGE";
    }
    planning_ss << "\n";
    planning_ss << "trajectory_type: ";
    if (planning_traj_->trajectory_type ==
        planning_msgs::msg::Planning::NORMAL) {
      planning_ss << "NORMAL";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::PATH_FALLBACK) {
      planning_ss << "PATH_FALLBACK";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::SPEED_FALLBACK) {
      planning_ss << "SPEED_FALLBACK";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::TRAJECTORY_FALLBACK) {
      planning_ss << "TRAJECTORY_FALLBACK";
    }
    planning_ss << "\n";
    planning_ss << "target_lane_id: " << planning_traj_->target_lane_id << "\n"
                << "lane_id: " << planning_traj_->lane_id << "\n"
                << "is_replan: "
                << (planning_traj_->is_replan ? "true" : "false") << "  "
                << planning_traj_->replan_reason << "\n"
                << "total_path_length: " << planning_traj_->total_path_length
                << "\n"
                << "total_path_time: " << planning_traj_->total_path_time;
    planning_ss << "\n";
    planning_ss << "lat_shift id: " << planning_traj_->lateral_shift_obstacle.id
                << " dir: "
                << (planning_traj_->lateral_shift_obstacle.direction == 0
                        ? "NONE"
                        : (planning_traj_->lateral_shift_obstacle.direction == 1
                               ? "LEFT"
                               : "RIGHT"))
                << "  dis: " << planning_traj_->lateral_shift_obstacle.distance;
    planning_ss << "\n";
    planning_ss << "lane_change status: ";
    if (planning_traj_->lane_change_status.status ==
        planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    } else if (planning_traj_->lane_change_status.status ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE) {
      planning_ss << "LANE_CHANGE_PREPARE";
    } else if (planning_traj_->lane_change_status.status ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE) {
      planning_ss << "LANE_CHANGE";
    }
    planning_ss << " path_id: " << planning_traj_->lane_change_status.path_id;
    planning_ss << "\n";
    planning_ss << "turn_signal: ";
    if (planning_traj_->turn_signal ==
        common_msgs::msg::VehicleSignal::TURN_NONE) {
      planning_ss << "TURN_NONE";
    } else if (planning_traj_->turn_signal ==
               common_msgs::msg::VehicleSignal::TURN_LEFT) {
      planning_ss << "TURN_LEFT";
    } else if (planning_traj_->turn_signal ==
               common_msgs::msg::VehicleSignal::TURN_RIGHT) {
      planning_ss << "TURN_RIGHT";
    }
    planning_ss << "\n";
    planning_ss << "target_speed: " << planning_traj_->target_speed;
    planning_ss << "\n";
    planning_ss << "error_code: " << planning_traj_->error_code;
    planning_ss << "\n";
  }
  planning_ov_msg.text = planning_ss.str();
  planning_ov_msg.fg_color.a = 1.0;
  planning_ov_msg.fg_color.r = 0.96f;
  planning_ov_msg.fg_color.g = 0.22f;
  planning_ov_msg.fg_color.b = 0.06f;
  planning_ov_msg.width = 200;
  planning_ov_msg.height = 40;
  planning_overlay_pub_->publish(planning_ov_msg);

  // chassis overlay
  rviz_2d_overlay_msgs::msg::OverlayText chassis_ov_msg;
  std::stringstream chassis_ss;
  std::string cm;
  switch (control_mode_) {
    case ControlMode::PERFECT:
      cm = "PERFECT";
      break;
    case ControlMode::KINEMATICS:
      cm = "KINEMATICS";
      break;
    case ControlMode::TORQUE:
      cm = "TORQUE";
      break;
    default:
      break;
  }
  chassis_ss << std::fixed << "control_mode: " << cm << "\n"
             << "x:  " << x_1_ << "\n"
             << "y:  " << y_1_ << "\n"
             << "heading:  " << theta_1_ << "\n"
             << "v:  " << v_x1_ << "\n"
             << "a: " << acc_cmd_;
  chassis_ov_msg.text = chassis_ss.str();
  chassis_ov_msg.fg_color.a = 1.0;
  chassis_ov_msg.fg_color.r = 0.96f;
  chassis_ov_msg.fg_color.g = 0.22f;
  chassis_ov_msg.fg_color.b = 0.06f;
  chassis_ov_msg.width = 200;
  chassis_ov_msg.height = 40;
  chassis_overlay_pub_->publish(chassis_ov_msg);
}

}  // namespace simulator
}  // namespace deepway
