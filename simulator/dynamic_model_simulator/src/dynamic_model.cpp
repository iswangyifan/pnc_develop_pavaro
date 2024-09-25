
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "dynamic_model.h"

#include <fstream>

#include "common/file/file.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/util/coordinate.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "simulator/common/transform_wgs84_utm/projection_tool.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "common/gflags/global_gflags.h"

namespace deepway {
namespace simulator {

DynamicModelNode::DynamicModelNode() : Node("dynamic_model_simulator") {
  InitParam();

  // init map engine
  std::string dbpath = map_data_path_ + "/../map/" + map_name_ + ".db";
  std::string map_engine_type = "dw";  // dw kd tx

  ADEBUG << "map_path: " << dbpath;

  deepway::map::MapEngineAdapter::get_instance().load_map(dbpath, map_engine_type);

  Reset();
  ResetTrailerPose();

  // pub
  loc_pub_ = this->create_publisher<localization_msgs::msg::LocalizeOutput>(
    "/localization/output", 1);

  chassis_brakeinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::BrakeInfo>(
      "/data_interface/chassis/brake", 1);

  chassis_gearboxinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::GearBoxInfo>(
      "/data_interface/chassis/gear", 1);

  chassis_throttleinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::ThrottleInfo>(
      "/data_interface/chassis/throttle", 1);

  chassis_vehiclespeedinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::VehicleSpeedInfo>(
      "/data_interface/chassis/vehicle_speed", 1);

  chassis_wheelspeedinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::WheelSpeedInfo>(
      "/data_interface/chassis/wheel_speed", 1);

  chassis_vehiclebodyinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::VehicleBodyInfo>(
      "/data_interface/chassis/vehicle_body", 1);

  chassis_steerinfo_pub_ =
    this->create_publisher<chassis_msgs::msg::SteerInfo>(
      "/data_interface/chassis/steer", 1);

  trailer_pose_pub_ =
    this->create_publisher<perception_em_msgs::msg::TrailerDetection>(
      "/perception/em/inner/lidar_trailer_detection", 1);

  // timer
  timer_100Hz_ = rclcpp::create_timer(
    this, this->get_clock(), std::chrono::milliseconds(10),
    std::bind(&DynamicModelNode::TimerCallback100Hz, this));

  timer_50Hz_ = rclcpp::create_timer(
    this, this->get_clock(), std::chrono::milliseconds(20),
    std::bind(&DynamicModelNode::TimerCallback50Hz, this));

  timer_10Hz_ = rclcpp::create_timer(
    this, this->get_clock(), std::chrono::milliseconds(100),
    std::bind(&DynamicModelNode::TimerCallback10Hz, this));

  // sub
  reset_localization_sub_ = this->create_subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10,
    std::bind(&DynamicModelNode::ResetLocalizationCallback, this,
              std::placeholders::_1));

  reset_init_state_sub_ = this->create_subscription<
    geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/rviz_deepway_panel/command", 10,
    std::bind(&DynamicModelNode::ResetInitStateCallback, this,
              std::placeholders::_1));

  planning_traj_sub_ =
    this->create_subscription<planning_msgs::msg::Planning>(
        "/pnc/planning", 10,
        std::bind(&DynamicModelNode::PlanningTrajCallback, this,
                  std::placeholders::_1));

  control_cmd_sub_ = this->create_subscription<control_msgs::msg::Control>(
    "/pnc/control", 10,
    std::bind(&DynamicModelNode::ControlCmdCallback, this,
        std::placeholders::_1));
  // // tf
  // tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void DynamicModelNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("control_mode", "");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<bool>("is_trailer", false);
  std::string gflag_config_file_path, control_mode, truck_config_file;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("control_mode", control_mode);
  this->get_parameter("truck_config_file", truck_config_file);
  this->get_parameter("is_trailer", is_trailer_);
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
  FLAGS_truck_config_file = truck_config_file;
  this->get_parameter("use_sim_time", FLAGS_use_sim_time);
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

  // map
  this->declare_parameter("map_data_path", "");
  map_data_path_ = this->get_parameter("map_data_path").as_string();
  this->declare_parameter("map_name", "map");
  map_name_ = this->get_parameter("map_name").as_string();

  // default start loc
  this->declare_parameter<double>("default_start_x", 79.8727);
  this->get_parameter("default_start_x", default_start_x_);
  this->declare_parameter<double>("default_start_y", -34.3851);
  this->get_parameter("default_start_y", default_start_y_);
  this->declare_parameter<double>("default_start_heading", -0.0152659);
  this->get_parameter("default_start_heading", default_start_heading_);
  default_start_heading_ += M_PI_2;
}

void DynamicModelNode::Reset() {
  x_1_ = default_start_x_;
  y_1_ = default_start_y_;
  theta_1_ = default_start_heading_;
  v_x1_ = 0.0;
  a_x1_ = 0.0;

  ResetTrailerPose();
  v_x2_ = 0.0;

  delta_ = 0.0;
  v_p_ = 0.0;

  planning_traj_ = nullptr;
}

void DynamicModelNode::UpdateDynamicModelWithPerfectControl() {
  if (!planning_traj_) {
    v_x1_ = 0;
    acc_cmd_ = 0.0;
    a_x1_ = 0.0;
    ResetTrailerPose();
    v_x2_ = v_x1_;
    return;
  }

  // auto temp_time = this->get_clock()->now();
  // auto t = (temp_time - planning_traj_time_).seconds();
  // if (t >= 7.9) {
  //   planning_traj_->trajectory_point.clear();
  // }
  double current_time = this->get_clock()->now().seconds();
  const auto& traj_points = planning_traj_->trajectory_point;
  int size = traj_points.size();
  if (size == 0) {
    // x_1_ = 0.0;
    // y_1_ = 0.0;
    // theta_1_ = 0.0;
    v_x1_ = 0.0;
    kappa_ = 0.0;
    prev_point_index_ = next_point_index_;
  } else if (size == 1) {
    const auto& point = traj_points.front();
    x_1_ = point.path_point.x;
    y_1_ = point.path_point.y;
    theta_1_ = point.path_point.theta;
    v_x1_ = 0;
    acc_cmd_ = 0.0;
    a_x1_ = 0.0;
    theta_2_ = point.path_point.theta_sub;
    kappa_ = point.path_point.kappa;
    prev_point_index_ = next_point_index_;
  } else {
    for (int i = 0; i < size; i++) {
      next_point_index_ = i;
      if (traj_points[i].relative_time +
              planning_traj_->common_header.timestamp_sec >
          current_time) {
        break;
      }
    }

    prev_point_index_ = std::max(0, next_point_index_ - 1);
    prev_point_ = traj_points[prev_point_index_];
    next_point_ = traj_points[next_point_index_];

    if (next_point_index_ == prev_point_index_) {
      x_1_ = next_point_.path_point.x;
      y_1_ = next_point_.path_point.y;
      theta_1_ = next_point_.path_point.theta;
      v_x1_ = next_point_.v;
      acc_cmd_ = next_point_.a;
      a_x1_ = next_point_.a;
      theta_2_ = next_point_.path_point.theta_sub;
      kappa_ = next_point_.path_point.kappa;
    } else {
      double ratio = (current_time - prev_point_.relative_time -
                      planning_traj_->common_header.timestamp_sec) /
                     (next_point_.relative_time - prev_point_.relative_time);
      x_1_ =
          pnc::lerp(prev_point_.path_point.x, next_point_.path_point.x, ratio);
      y_1_ =
          pnc::lerp(prev_point_.path_point.y, next_point_.path_point.y, ratio);
      theta_1_ = pnc::AngleSlerp(prev_point_.path_point.theta,
                                 next_point_.path_point.theta, ratio);
      v_x1_ = pnc::lerp(prev_point_.v, next_point_.v, ratio);
      acc_cmd_ = pnc::lerp(prev_point_.a, next_point_.a, ratio);
      a_x1_ = pnc::lerp(prev_point_.a, next_point_.a, ratio);
      theta_2_ = pnc::AngleSlerp(prev_point_.path_point.theta_sub,
                                 next_point_.path_point.theta_sub, ratio);
      kappa_ = pnc::lerp(prev_point_.path_point.kappa,
                         next_point_.path_point.kappa, ratio);
    }
  }

  // update trailer
  CalculateTrailerXY();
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
  if (cal_v >= pnc::kMathEpsilon) {
    v_x1_ = cal_v;
    a_x1_ = acc_cmd_;
  } else {
    v_x1_ = 0.0;
    a_x1_ = 0.0;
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

  CalculateTrailerXY();
}

void DynamicModelNode::ResetTrailerPose() {
  theta_2_ = theta_1_;
  CalculateTrailerXY();
}

void DynamicModelNode::CalculateTrailerXY() {
  double hinge_x = x_1_ - d_ * std::cos(theta_1_);
  double hinge_y = y_1_ - d_ * std::sin(theta_1_);
  x_2_ = hinge_x - l_2_ * std::cos(theta_2_);
  y_2_ = hinge_y - l_2_ * std::sin(theta_2_);
}

void DynamicModelNode::ResetLocalizationCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << "Receive reset loc command !";
  Reset();
  double vx = msg->pose.pose.position.x;
  double vy = msg->pose.pose.position.y;
  double vh = tf2::getYaw(msg->pose.pose.orientation);

  // change vehicle to local
  if (msg->header.frame_id == "vehicle" &&
      !FLAGS_use_utm_coordinate) {
    pnc::TransformVehicleToLocalCoord(x_1_, y_1_, theta_1_, &vx, &vy, &vh);
  }

  x_1_ = vx;
  y_1_ = vy;
  theta_1_ = vh;
  ResetTrailerPose();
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

void DynamicModelNode::TimerCallback100Hz() {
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

  // publish tf
  // PublishTF();

  static int seq_num = 1;
  // vehicle_speed_info
  chassis_msgs::msg::VehicleSpeedInfo vehicle_speed_info;
  vehicle_speed_info.common_header.sequence_num = seq_num;
  vehicle_speed_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  vehicle_speed_info.common_header.module_name = "canbus";
  vehicle_speed_info.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    vehicle_speed_info.header.frame_id = "local";
  }
  vehicle_speed_info.isvalid = true;
  vehicle_speed_info.speed = v_x1_;
  vehicle_speed_info.acceleration = a_x1_;
  vehicle_speed_info.direction = chassis_msgs::msg::VehicleSpeedInfo::FORWARD;
  chassis_vehiclespeedinfo_pub_->publish(std::move(vehicle_speed_info));
  // steer_info
  chassis_msgs::msg::SteerInfo steer_info;
  steer_info.common_header.sequence_num = seq_num;
  steer_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  steer_info.steer_angle_actual = wheel_angle_ * steer_ratio_;
  chassis_steerinfo_pub_->publish(std::move(steer_info));

  seq_num++;
}

void DynamicModelNode::TimerCallback50Hz() {
  static int seq_num = 1;
  // brake_info
  chassis_msgs::msg::BrakeInfo brake_info;
  brake_info.common_header.sequence_num = seq_num;
  brake_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_brakeinfo_pub_->publish(std::move(brake_info));
  // gear_box_info
  chassis_msgs::msg::GearBoxInfo gear_box_info;
  gear_box_info.common_header.sequence_num = seq_num;
  gear_box_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  gear_box_info.gearbox_actual = chassis_msgs::msg::GearBoxInfo::GEAR_D;
  chassis_gearboxinfo_pub_->publish(std::move(gear_box_info));
  // throttle_info
  chassis_msgs::msg::ThrottleInfo throttle_info;
  throttle_info.common_header.sequence_num = seq_num;
  throttle_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  throttle_info.motor_torque_actual = real_vehicle_torque_;

  chassis_throttleinfo_pub_->publish(std::move(throttle_info));
  // wheel_speed_info
  chassis_msgs::msg::WheelSpeedInfo wheel_speed_info;
  wheel_speed_info.common_header.sequence_num = seq_num;
  wheel_speed_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  chassis_wheelspeedinfo_pub_->publish(std::move(wheel_speed_info));
  // vehicle_body_info
  chassis_msgs::msg::VehicleBodyInfo vehicle_body_info;
  vehicle_body_info.common_header.sequence_num = seq_num;
  vehicle_body_info.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  vehicle_body_info.is_trailer_jointed = is_trailer_;
  vehicle_body_info.hnp_work_status =
      chassis_msgs::msg::VehicleBodyInfo::HNP_CONTROL;
  chassis_vehiclebodyinfo_pub_->publish(std::move(vehicle_body_info));

  seq_num++;
}

void DynamicModelNode::TimerCallback10Hz() {
  // publish trailer pose
  perception_em_msgs::msg::TrailerDetection trailer_pose_msg;
  static int trailer_pose_msg_seq_num = 1;
  trailer_pose_msg.common_header.sequence_num = trailer_pose_msg_seq_num++;
  trailer_pose_msg.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  trailer_pose_msg.common_header.module_name = "perception";
  trailer_pose_msg.valid = is_trailer_;
  trailer_pose_msg.angle = theta_2_ - theta_1_;  // vechicle
  trailer_pose_pub_->publish(std::move(trailer_pose_msg));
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
    // diff_theta between tractor and trailer
    double diff_theta =
        planning_traj_->trajectory_point[i].path_point.theta_sub -
        planning_traj_->trajectory_point[i].path_point.theta;

    local_x = planning_traj_->trajectory_point[i].path_point.x;
    local_y = planning_traj_->trajectory_point[i].path_point.y;
    local_theta = planning_traj_->trajectory_point[i].path_point.theta;
    
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformVehicleToLocalCoord(x_1_, y_1_, theta_1_, &local_x, &local_y,
                                        &local_theta);
    }
    
    planning_traj_->trajectory_point[i].path_point.x = local_x;
    planning_traj_->trajectory_point[i].path_point.y = local_y;
    planning_traj_->trajectory_point[i].path_point.theta = local_theta;
    // trailer_theta
    planning_traj_->trajectory_point[i].path_point.theta_sub =
        planning_traj_->trajectory_point[i].path_point.theta + diff_theta;
  }
}

double DynamicModelNode::CalAccFromTorque(double torque) {
  // ADEBUG << "vehicle mass: " << M;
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
  real_vehicle_torque_ = msg->wheel_torque;
  M = msg->vehicle_mass;
  if (control_mode_ == ControlMode::TORQUE) {
    if (msg->wheel_torque > 0) {
      acc_cmd_ = CalAccFromTorque(msg->wheel_torque);
    } else {
      acc_cmd_ = msg->decelerate;
    }
  } else {
    acc_cmd_ = msg->acceleration;
  }

  // if speed == 0,set acc = 0
  if (v_x1_ <= 0.0 && acc_cmd_ < 0.0) {
    acc_cmd_ = 0.0;
  }

  wheel_angle_ = pnc::ToRadian(msg->steering / steer_ratio_);
  if (control_cmd_time_stamp_ > 0) {
    control_time_ = now - control_cmd_time_stamp_;
  }
  control_cmd_time_stamp_ = now;

  if (msg->debug.post_debug.is_estop && is_first_control_) {
    ADEBUG << "before wheel_angle_: " << wheel_angle_;
    return;
  }

  if (!msg->debug.post_debug.is_estop) {
    is_first_control_ = false;
  }

  UpdateDynamicModel();
}

void DynamicModelNode::PublishLoc() {
  localization_msgs::msg::LocalizeOutput loc;
  static int loc_seq_num = 1;
  loc.common_header.sequence_num = loc_seq_num++;
  loc.common_header.timestamp_sec = pnc::Time::NowInSeconds();
  loc.common_header.module_name = "localization";
  loc.header.frame_id = "local";
  // loc.sequence
  loc.sys_time_us = pnc::Time::NowInNanoSeconds() / 1000.0;  // us
  loc.utc_time_sec = pnc::Time::NowInSeconds();              // sec
  loc.local_localize_state = localization_msgs::msg::LocalizeOutput::TRACKING_L;
  // loc.local_localize_result.sequence
  loc.local_localize_result.sys_time_us = loc.sys_time_us;  // us
  tf2::Quaternion temp_qua;
  temp_qua.setRPY(0.0, 0.0, theta_1_);
  loc.local_localize_result.rotation.qx = temp_qua.x();
  loc.local_localize_result.rotation.qy = temp_qua.y();
  loc.local_localize_result.rotation.qz = temp_qua.z();
  loc.local_localize_result.rotation.qw = temp_qua.w();
  loc.local_localize_result.euler_ypr.x = theta_1_;
  loc.local_localize_result.euler_ypr.y = 0.0;
  loc.local_localize_result.euler_ypr.z = 0.0;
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
  loc.local_localize_result.angular_velocity_in_vehicle.z = v_x1_ * kappa_;
  // v_x1_ * std::tan(delta_) / l_1_;
  loc.local_localize_result.linear_acceleration_in_vehicle.x = a_x1_;
  loc.local_localize_result.linear_acceleration_in_vehicle.y = 0.0;
  loc.local_localize_result.linear_acceleration_in_vehicle.z = 0.0;
  loc.local_localize_result.veh_fuse_vel_scale = 1;
  // loc.global_localize_result
  loc.global_localize_result.sys_time_us = loc.sys_time_us;
  loc.global_localize_state =
      localization_msgs::msg::LocalizeOutput::AHRS_FUSE_ALL_GOOD;
  loc.global_localize_result.global_level.yaw =
      pnc::NormalizeAngle(theta_1_ - M_PI_2);
  loc.global_localize_result.global_level.mercator_x = x_1_;
  loc.global_localize_result.global_level.mercator_y = y_1_;
  // lat and lon
  ProjectionTool::convert_utm2lonlat(
      loc.global_localize_result.global_level.mercator_x,
      loc.global_localize_result.global_level.mercator_y,
      loc.global_localize_result.global_level.longitude,
      loc.global_localize_result.global_level.latitude, 50, false);
  // lane_id
  deepway::imap::GpsCoord gps;
  gps.lon = loc.global_localize_result.global_level.longitude;
  gps.lat = loc.global_localize_result.global_level.latitude;
  gps.heading = loc.global_localize_result.global_level.yaw;
  deepway::map::MapEngineAdapter::get_instance().update_current_position(gps);
  // deepway::map::MapEngineAdapter::get_instance().update_local_map(gps);
  uint32_t lane_id;
  deepway::map::MapEngineAdapter::get_instance().get_lane_id_by_gps(gps,
                                                                    &lane_id);
  // ADEBUG << "DynamicModelNode, lane_id: " << lane_id << std::setprecision(8)
  //        << ", x: " << loc.global_localize_result.global_level.mercator_x
  //        << ", y: " << loc.global_localize_result.global_level.mercator_y
  //        << ", lon: " << gps.lon << ", lat: " << gps.lat
  //        << ", heading: " << gps.heading;
  loc.global_localize_result.lane_level.lane_id = std::move(lane_id);
  // link_id
  uint32_t link_id;
  std::vector<uint32_t> lane_ids;
  deepway::map::MapEngineAdapter::get_instance().get_link_id_by_gps(
      gps, &link_id, lane_ids);
  loc.global_localize_result.road_level.link_id = std::move(link_id);

  loc_pub_->publish(std::move(loc));
}

// void DynamicModelNode::PublishTF() {
//   geometry_msgs::msg::TransformStamped t;
//   t.header.stamp = this->get_clock()->now();
//   t.header.frame_id = "local";
//   t.child_frame_id = "vehicle";

//   t.transform.translation.x = x_1_;
//   t.transform.translation.y = y_1_;
//   t.transform.translation.z = 0.0;
//   tf2::Quaternion q;
//   q.setRPY(0, 0, theta_1_);
//   t.transform.rotation.x = q.x();
//   t.transform.rotation.y = q.y();
//   t.transform.rotation.z = q.z();
//   t.transform.rotation.w = q.w();

//   tf_br_->sendTransform(t);
// }

}  // namespace simulator
}  // namespace deepway
