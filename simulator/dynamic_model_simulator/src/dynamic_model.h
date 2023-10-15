/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DYNAMIC_MODEL_H_
#define SIMULATOR_DYNAMIC_MODEL_H_

#include "chassis_msgs/msg/brake_info.hpp"
#include "chassis_msgs/msg/gear_box_info.hpp"
#include "chassis_msgs/msg/steer_info.hpp"
#include "chassis_msgs/msg/throttle_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "chassis_msgs/msg/vehicle_speed_info.hpp"
#include "chassis_msgs/msg/wheel_speed_info.hpp"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common_msgs/msg/vehicle_signal.hpp"
#include "control_msgs/msg/control.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "map_engine_adapter.h"
#include "perception_em_msgs/msg/trailer_detection.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace deepway {
namespace simulator {

enum class ControlMode { PERFECT = 0, KINEMATICS = 1, TORQUE = 2 };

class DynamicModelNode : public rclcpp::Node {
 public:
  DynamicModelNode() : Node("dynamic_model_simulator") {
    InitParam();

    // init map engine
    std::string dbpath = map_data_path_ + "/../map/map.db";
    std::string map_engine_type = "dw";  // dw kd tx
    deepway::map::MapEngineAdapter::get_instance().load_map(dbpath,
                                                            map_engine_type);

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
            "/perception/em/trailer_angle", 1);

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
    // tf
    tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
  ~DynamicModelNode() = default;

 private:
  void InitParam();
  void Reset();
  void UpdateDynamicModel();
  void UpdateDynamicModelWithPerfectControl();
  void ResetTrailerPose();
  void CalculateTrailerXY();
  void PlanningTrajCallback(const planning_msgs::msg::Planning::SharedPtr msg);
  void ControlCmdCallback(const control_msgs::msg::Control::SharedPtr msg);
  void ResetLocalizationCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void ResetInitStateCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void TimerCallback100Hz();
  void TimerCallback50Hz();
  void TimerCallback10Hz();
  double CalAccFromTorque(double torque);

  void PublishLoc();
  void PublishTF();

 private:
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      reset_localization_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      reset_init_state_sub_;
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      planning_traj_sub_;
  rclcpp::Subscription<control_msgs::msg::Control>::SharedPtr control_cmd_sub_;

  rclcpp::Publisher<localization_msgs::msg::LocalizeOutput>::SharedPtr loc_pub_;

  rclcpp::Publisher<chassis_msgs::msg::BrakeInfo>::SharedPtr
      chassis_brakeinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::GearBoxInfo>::SharedPtr
      chassis_gearboxinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::ThrottleInfo>::SharedPtr
      chassis_throttleinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::VehicleSpeedInfo>::SharedPtr
      chassis_vehiclespeedinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::WheelSpeedInfo>::SharedPtr
      chassis_wheelspeedinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      chassis_vehiclebodyinfo_pub_;
  rclcpp::Publisher<chassis_msgs::msg::SteerInfo>::SharedPtr
      chassis_steerinfo_pub_;

  rclcpp::Publisher<perception_em_msgs::msg::TrailerDetection>::SharedPtr
      trailer_pose_pub_;

  rclcpp::TimerBase::SharedPtr timer_100Hz_, timer_50Hz_, timer_10Hz_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;

  double x_1_;
  double y_1_;
  double theta_1_;
  double l_1_;
  double v_x1_;
  double a_x1_;

  double x_2_;
  double y_2_;
  double theta_2_;
  double l_2_;  // trailer wheel base
  double v_x2_;

  double delta_;  // tractor front wheel angle
  double d_;      // tractor rear to hinge
  double v_p_;    // hinge speed

  // tractor and trailer size
  // double tractor_rear_to_front_ = 3.0;
  double tractor_rear_to_back_ = 1.5;
  double tractor_length_ = 4.5;
  double tractor_width_ = 2.0;
  double tractor_height_ = 3.0;

  // double trailer_rear_to_front_ = 9.0;
  double trailer_rear_to_back_ = 2.0;
  double trailer_length_ = 11.0;
  double trailer_width_ = 2.5;
  double trailer_height_ = 2.0;

  double min_vehicle_acc_ = -5.0;
  double max_vehicle_acc_ = 2.0;
  double min_vehicle_speed_ = -20.0 / 3.6;
  double max_vehicle_speed_ = 100 / 3.6;

  // command
  double control_cmd_time_stamp_ = -1.0;
  double wheel_angle_ = 0.0;  // rad
  double acc_cmd_ = 0.0;
  double steer_ratio_;

  double control_time_ = 1.0 / 50.0;  // default

  ControlMode control_mode_ = ControlMode::PERFECT;
  bool is_trailer_ = false;

  rclcpp::Time planning_traj_time_;

  std::unique_ptr<planning_msgs::msg::Planning> planning_traj_;

  // torque control param
  double R = 0;            // 轮胎半径
  double M = 0;            // 车重
  double g = 0.98;         // 重力加速度
  double f = 0.015;        // 滚阻
  double Ca = 0.8;         // 风阻系数
  double A = 8.5;          // 迎风面积
  double P_rou = 1.2258;   // 空气密度
  double theta_slope = 0;  // 坡度

  // default_start_loc
  const double default_global_x_ = 523899.2959292396;
  const double default_global_y_ = 4303104.423089111;
  const double default_global_heading_ =
      -2.5057102090186216;  // north gheading + pi/2 = lheding

  const double default_start_x_ = default_global_x_;
  const double default_start_y_ = default_global_y_;
  const double default_start_heading_ = default_global_heading_ + M_PI_2;

  //   const double default_start_x_ = 79.8727;
  //   const double default_start_y_ = -34.3851;
  //   const double default_start_heading_ = -0.0152659;

  // map
  std::string map_data_path_;
//   deepway::map::LocalizationAroundMap around_map_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DYNAMIC_MODEL_H_
