/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DYNAMIC_MODEL_H_
#define SIMULATOR_DYNAMIC_MODEL_H_

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace deepway {
namespace simulator {

class DynamicModeNode : public rclcpp::Node {
 public:
  DynamicModeNode() : Node("dynamic_model_simulator") {
    InitParam();

    Reset();

    // loc_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    //     "/localization/loc", 1);

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/dynamic_model/viz/ego_model", 1);

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&DynamicModeNode::TimerCallback, this));

    marker_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&DynamicModeNode::MarkerTimerCallback, this));

    reset_localization_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        std::bind(&DynamicModeNode::ResetLocalizationCallback, this,
                  std::placeholders::_1));

    planning_traj_sub_ =
        this->create_subscription<planning_msgs::msg::Planning>(
            "/pnc/planning", 10,
            std::bind(&DynamicModeNode::PlanningTrajCallback, this,
                      std::placeholders::_1));

    tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    sim_time_ = this->get_clock()->now();
  }
  ~DynamicModeNode() = default;

 private:
  void InitParam();
  void Reset();
  void UpdateDynamicModel();
  void UpdateDynamicModelWithPerfectControl();
  void CalculateTrailerPose();
  void PlanningTrajCallback(const planning_msgs::msg::Planning::SharedPtr msg);
  // void ControlCmdCallback();
  void ResetLocalizationCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void TimerCallback();
  void MarkerTimerCallback();

  //   void PublishLoc();
  //   void PublishChassis();
  //   void PublishTrailerPose();
  void PublishTF();

 private:
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      reset_localization_sub_;
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      planning_traj_sub_;
  //   rclcpp::Subscription<>::SharedPtr control_cmd_sub_;

  //   rclcpp::Publisher<>::SharedPtr loc_pub_;
  //   rclcpp::Publisher<>::SharedPtr chassis_pub_;
  //   rclcpp::Publisher<>::SharedPtr trailer_pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_, marker_timer_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;

  double x_1_;
  double y_1_;
  double theta_1_;
  double l_1_;
  double v_x1_;

  double x_2_;
  double y_2_;
  double theta_2_;
  double l_2_;
  double v_x2_;

  double delta_;  // tractor front wheel angle
  double d_;
  double v_p_;  // hinge speed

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

  // command
  double steer_angle_cmd_ = M_PI / 9.0;
  double acc_cmd_ = 0.05;
  double steer_ratio_;

  builtin_interfaces::msg::Time sim_time_, traj_time_;

  bool perfect_sim_ = false;

  planning_msgs::msg::Planning planning_traj_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DYNAMIC_MODEL_H_