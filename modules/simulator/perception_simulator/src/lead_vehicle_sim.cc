#include "lead_vehicle_sim.h"

#include <limits>

#include "common/time/time.h"
#include "common/math/math_utils.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace deepway {
namespace simulator {

void LeadVehicleSim::Init(
    const pnc::TruckConfig& truck_config,
    const double x, const double y,
    const double theta,
    const double lead_vehicle_cruise_speed) {
  truck_config_ = truck_config;
  SetLeadVehilceInitState(x, y, theta, lead_vehicle_cruise_speed);
}

void LeadVehicleSim::SetLeadVehilceInitState(
    const double x, const double y,
    const double theta,
    const double lead_vehicle_cruise_speed) {
  lead_vehicle_ptr_ = std::make_shared<Object>();

  lead_vehicle_ptr_->id = std::numeric_limits<uint32_t>::max();

  lead_vehicle_ptr_->object_class = ObjectType::TRUCK;

  lead_vehicle_ptr_->start_v = lead_vehicle_cruise_speed;

  lead_vehicle_ptr_->life_time = std::numeric_limits<double>::max();

  lead_vehicle_ptr_->object_path_type = ObjectPathType::LANE;

  lead_vehicle_ptr_->length = truck_config_.tractor_config().length();
  lead_vehicle_ptr_->width = truck_config_.tractor_config().width();
  lead_vehicle_ptr_->height = truck_config_.tractor_config().height();

  lead_vehicle_ptr_->start_vehicle_x = x;
  lead_vehicle_ptr_->start_vehicle_y = y;
  lead_vehicle_ptr_->start_vehicle_heading = theta;
  
  // platoon is in UTM coordinate, local is equal UTM, start state in UTM
  lead_vehicle_ptr_->local_x = lead_vehicle_ptr_->start_vehicle_x;
  lead_vehicle_ptr_->local_y = lead_vehicle_ptr_->start_vehicle_y;
  lead_vehicle_ptr_->local_heading = lead_vehicle_ptr_->start_vehicle_heading;

  lead_vehicle_ptr_->remaining_time = lead_vehicle_ptr_->life_time;
  lead_vehicle_ptr_->v = 0.0;
  lead_vehicle_ptr_->nearest_lane_id = -1;

  lead_vehicle_ptr_->is_use_idm = true;
  lead_vehicle_ptr_->is_lead_vehicle = true;
}

void LeadVehicleSim::Update() {
  global_localize_state_.x = lead_vehicle_ptr_->local_x;
  global_localize_state_.y = lead_vehicle_ptr_->local_y;
  global_localize_state_.theta = lead_vehicle_ptr_->local_heading;

  chassis_info_.acceleration = acc_;
  chassis_info_.speed = lead_vehicle_ptr_->v;


  // loc.sequence
  localize_.sys_time_us = pnc::Time::NowInNanoSeconds() / 1000.0;  // us
  localize_.utc_time_sec = pnc::Time::NowInSeconds();              // sec
  localize_.local_localize_state = localization_msgs::msg::LocalizeOutput::TRACKING_L;
  // localize_.local_localize_result.sequence
  localize_.local_localize_result.sys_time_us = localize_.sys_time_us;  // us
  tf2::Quaternion temp_qua;
  temp_qua.setRPY(0.0, 0.0, lead_vehicle_ptr_->local_heading);
  localize_.local_localize_result.rotation.qx = temp_qua.x();
  localize_.local_localize_result.rotation.qy = temp_qua.y();
  localize_.local_localize_result.rotation.qz = temp_qua.z();
  localize_.local_localize_result.rotation.qw = temp_qua.w();
  localize_.local_localize_result.euler_ypr.x = lead_vehicle_ptr_->local_heading;
  localize_.local_localize_result.euler_ypr.y = 0.0;
  localize_.local_localize_result.euler_ypr.z = 0.0;
  localize_.local_localize_result.position.x = lead_vehicle_ptr_->local_x;
  localize_.local_localize_result.position.y = lead_vehicle_ptr_->local_y;
  localize_.local_localize_result.position.z = 0.0;
  localize_.local_localize_result.velocity.x = lead_vehicle_ptr_->v * std::cos(lead_vehicle_ptr_->local_heading);
  localize_.local_localize_result.velocity.y = lead_vehicle_ptr_->v * std::sin(lead_vehicle_ptr_->local_heading);
  localize_.local_localize_result.velocity.z = 0.0;
  localize_.local_localize_result.velocity_in_vehicle.x = lead_vehicle_ptr_->v;
  localize_.local_localize_result.velocity_in_vehicle.y = 0.0;
  localize_.local_localize_result.velocity_in_vehicle.z = 0.0;
  localize_.local_localize_result.angular_velocity_in_vehicle.x = 0.0;
  localize_.local_localize_result.angular_velocity_in_vehicle.y = 0.0;
  localize_.local_localize_result.angular_velocity_in_vehicle.z = lead_vehicle_ptr_->v * 0.0;
  // lead_vehicle_ptr_->v * std::tan(delta_) / l_1_;
  localize_.local_localize_result.linear_acceleration_in_vehicle.x = acc_;
  localize_.local_localize_result.linear_acceleration_in_vehicle.y = 0.0;
  localize_.local_localize_result.linear_acceleration_in_vehicle.z = 0.0;
  localize_.local_localize_result.veh_fuse_vel_scale = 1;
  // localize_.global_localize_result
  localize_.global_localize_result.sys_time_us = localize_.sys_time_us;
  localize_.global_localize_state =
      localization_msgs::msg::LocalizeOutput::AHRS_FUSE_ALL_GOOD;
  localize_.global_localize_result.global_level.yaw =
      pnc::NormalizeAngle(lead_vehicle_ptr_->local_heading - M_PI_2);
  localize_.global_localize_result.global_level.mercator_x = lead_vehicle_ptr_->local_x;
  localize_.global_localize_result.global_level.mercator_y = lead_vehicle_ptr_->local_y;

}

}  // namespace simulator
}  // namespace deepway