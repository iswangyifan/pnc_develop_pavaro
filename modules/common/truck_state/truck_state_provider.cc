/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/truck_state/truck_state_provider.h"

#include <cmath>

#include "common/logger/logger.h"
#include "common/math/euler_angles_zxy.h"
#include "common/math/math_utils.h"
#include "common/time/time.h"
#include "common/math/math_utils.h"
#include "common/gflags/global_gflags.h"
#include "common/util/projection_tool.h"

namespace deepway {
namespace pnc {

namespace {
// HmiVehicleConfig.towing values
constexpr uint32_t kHmiTowing = 1;
constexpr uint32_t kHmiNotTowing = 2;
}  // namespace

TruckState TruckStateProvider::truck_state_;
TruckState TruckStateProvider::last_truck_state_;
double TruckStateProvider::last_trailer_heading_ = 0.0;
TruckStateConfig TruckStateProvider::truck_state_config_;
TruckConfig TruckStateProvider::truck_config_;
double TruckStateProvider::p_ = 0.0;
MeanFilter TruckStateProvider::mean_filter_;
double TruckStateProvider::go_straight_distance_ = 0.0;
bool TruckStateProvider::is_first_compute_ = true;
uint32_t TruckStateProvider::hmi_towing_ = 0;
bool TruckStateProvider::towing_mismatch_ = false;
LocalizePose TruckStateProvider::utm_localize_pose_;
LocalizePose TruckStateProvider::global_localize_pose_;
LocalizePose TruckStateProvider::localize_pose_;
LocalizePose TruckStateProvider::last_localize_pose_;
Interpolation2D TruckStateProvider::acceleration_capacity_scheduler_;
std::array<double, 3> TruckStateProvider::speed_median_buffer_ = {0.0, 0.0, 0.0};
int TruckStateProvider::speed_median_count_ = 0;
double TruckStateProvider::last_filtered_speed_ = 0.0;
double TruckStateProvider::max_acceleration_ = 1.0;
double TruckStateProvider::max_deceleration_ = -4.0;

void TruckStateProvider::Init(const TruckStateConfig& config) {
  // AINFO << config.ShortDebugString();
  truck_config_ = TruckConfigProvider::GetConfig();
  max_deceleration_ = -1 * truck_config_.tractor_config().max_deceleration();
  truck_state_config_ = config;
  mean_filter_ = MeanFilter(
      static_cast<std::uint_fast8_t>(truck_state_config_.mean_filter_window()));
  go_straight_distance_ = 0.0;
  is_first_compute_ = true;
  pnc::Interpolation2D::DataType xyz;
  for (const auto& scheduler :
       truck_state_config_.max_acceleration_capacity_scheduler().scheduler()) {
    xyz.push_back(std::make_tuple(scheduler.speed_kph(), scheduler.weight_t(),
                                  scheduler.max_acceleration()));
  }
  acceleration_capacity_scheduler_.Init(xyz);
}

void TruckStateProvider::Clear() {
  mean_filter_.Clear();
  is_first_compute_ = true;
  go_straight_distance_ = 0.0;
  p_ = 0.0;
  speed_median_count_ = 0;
  last_filtered_speed_ = 0.0;
}

bool TruckStateProvider::Update(
    const Localization& localization,
    const ChassisInfo& chassis_info,
    const TrailerDetection& trailer_detection) {

  if (!ConstructFromLocalization(localization, chassis_info)) {
    Clear();
    return false;
  }

  if (!ConstructFromChassis(chassis_info)) {
    Clear();
    return false;
  }

  if (is_first_compute_) {
    last_truck_state_ = truck_state_;
    last_localize_pose_ = localize_pose_;
    if (trailer_detection.valid()) {
      last_trailer_heading_ = trailer_detection.theta();
    } else {
      last_trailer_heading_ = truck_state_.tractor_state().heading();
    }
    is_first_compute_ = false;
  }

  bool truck_go_straight = IsTruckGoStraight();

  if (truck_state_.trailer_jointed()) {
    double trailer_heading_updated = tractor_heading();
    if (trailer_detection.valid()) {
      // trailer_heading_updated = 
      //    SmoothTrailerHeadingWithKalman(trailer_detection.theta());
      // Directly using input values
      trailer_heading_updated = trailer_detection.theta();
    } else {
      if (truck_go_straight) {
        trailer_heading_updated = tractor_heading();
      } else {
        trailer_heading_updated = CalculateTrailerHeadingWithTractor();
      }
    }
    UpdataTrailerState(trailer_heading_updated);
    last_trailer_heading_ = trailer_heading_updated;
    truck_state_.set_trailer_state_valid(true);
  } else {
    truck_state_.set_trailer_state_valid(false);
  }
  
  last_truck_state_ = truck_state_;
  last_localize_pose_ = localize_pose_;
  return true;
}

const TruckState& TruckStateProvider::GetTruckState() {
  return truck_state_;
}

const TractorState TruckStateProvider::tractor_state() {
  return truck_state_.tractor_state();
}

const LocalizePose TruckStateProvider::localize_pose() {
  return localize_pose_;
}

const LocalizePose TruckStateProvider::global_localize_pose() {
  return global_localize_pose_;
}

const LocalizePose TruckStateProvider::utm_localize_pose() {
  return utm_localize_pose_;
}
  
const double TruckStateProvider::tractor_x() {
  return truck_state_.tractor_state().x();
}

const double TruckStateProvider::tractor_y() {
  return truck_state_.tractor_state().y();
}

const double TruckStateProvider::tractor_heading() {
  return truck_state_.tractor_state().heading();
}

const double TruckStateProvider::roll() {
  return truck_state_.tractor_state().roll();
}

const double TruckStateProvider::pitch() {
  return truck_state_.tractor_state().pitch();
}

const double TruckStateProvider::yaw() {
  return truck_state_.tractor_state().yaw();
}

const double TruckStateProvider::kappa() {
  return truck_state_.tractor_state().kappa();
}

const double TruckStateProvider::speed() {
  return truck_state_.tractor_state().linear_velocity();
}

const double TruckStateProvider::front_wheel_angle() {
  return truck_state_.tractor_state().front_wheel_angle();
}

const double TruckStateProvider::steering_angle() {
  return truck_state_.tractor_state().steering_angle();
}

const double TruckStateProvider::acceleration() {
  return truck_state_.tractor_state().linear_acceleration();
}

const double TruckStateProvider::mass() {
  return truck_state_.mass();
}

const double TruckStateProvider::timestamp() {
  return truck_state_.timestamp();
}

const bool TruckStateProvider::is_trailer_jointed() {
  return truck_state_.trailer_jointed();
}

const bool TruckStateProvider::trailer_state_valid() {
  return truck_state_.trailer_jointed() &&
         truck_state_.trailer_state_valid();
}

const TrailerState TruckStateProvider::trailer_state() {
  return truck_state_.trailer_state();
}

const double TruckStateProvider::trailer_x() {
  return truck_state_.trailer_state().x();
}

const double TruckStateProvider::trailer_y() {
  return truck_state_.trailer_state().y();
}

const double TruckStateProvider::trailer_heading() {
  return truck_state_.trailer_state().heading();
}

const double TruckStateProvider::GetComfortableAcceleration() {
  double speed_kph = speed() * 3.6;
  double weight_t = mass();
  double confortable_acceleration_capacity = 0.8 * acceleration_capacity_scheduler_.Interpolate(
      std::pair<double, double>(speed_kph, weight_t));
  // ADEBUG << "speed, mass, confortable_acceleration_capacity: " << speed_kph << ", " << weight_t << ", " << confortable_acceleration_capacity;
  return confortable_acceleration_capacity;
}

const double TruckStateProvider::GetMaxAccelerationCapacity() {
  double speed_kph = speed() * 3.6;
  double weight_t = mass();
  double max_acceleration_capacity = acceleration_capacity_scheduler_.Interpolate(
      std::pair<double, double>(speed_kph, weight_t));
  // ADEBUG << "speed, mass, max acceletation capacity: " << speed_kph << ", " << weight_t << ", " << max_acceleration_capacity;
  return max_acceleration_capacity;
}

const double TruckStateProvider::GetMaxAcceleration() {
  return std::max(GetMaxAccelerationCapacity(), max_acceleration_);
}

bool TruckStateProvider::UpdateMaxAcceleration(const double value) {
  max_acceleration_ = value;

  return true;
}

const double TruckStateProvider::GetMaxDeceleration() {
  return max_deceleration_;
}

bool TruckStateProvider::UpdateMaxDeceleration(const double value) {
  max_deceleration_ = value;
  max_deceleration_ =
      pnc::Clamp(max_deceleration_, -4.0,
                 -1 * truck_config_.tractor_config().max_deceleration());

  return true;
}

void TruckStateProvider::SetHmiTowing(const uint32_t towing) {
  hmi_towing_ = towing;
}

bool TruckStateProvider::UpdateVehicleMass(const double mass) {
  double mass_temp = pnc::Clamp(mass, 11000.0, 50000.0); // [11, 57]t
  truck_state_.set_mass(mass_temp);
  ADEBUG << "mass: " << mass;
  return true;
}

bool TruckStateProvider::ConstructFromLocalization(
    const Localization& localization, const ChassisInfo& chassis_info) {
  if (!localization.has_position()) {
    // AERROR << "Invalid localization input.";
    return false;
  }

  auto mutable_tractor_state = truck_state_.mutable_tractor_state();
  mutable_tractor_state->set_x(0.0);
  mutable_tractor_state->set_y(0.0);
  mutable_tractor_state->set_z(0.0);
  mutable_tractor_state->set_heading(0.0);

  if (FLAGS_use_utm_coordinate) {
    mutable_tractor_state->set_x(localization.gloal_localize().x());
    mutable_tractor_state->set_y(localization.gloal_localize().y());
    mutable_tractor_state->set_z(0.0);
    mutable_tractor_state->set_heading(localization.gloal_localize().theta());
  }

  localize_pose_.x = localization.position().x();
  localize_pose_.y = localization.position().y();

  global_localize_pose_.is_valid = true;
  global_localize_pose_.x = localization.gloal_localize().x();
  global_localize_pose_.y = localization.gloal_localize().y();
  global_localize_pose_.heading = localization.gloal_localize().theta();

  utm_localize_pose_.is_valid = true;
  ProjectionTool::convert_lonlat2utm(
      localization.longitude(), localization.latitude(),
      utm_localize_pose_.x, utm_localize_pose_.y);
  utm_localize_pose_.heading = localization.gloal_localize().theta();
  
  if (localization.has_header()) {
    truck_state_.set_timestamp(localization.header().timestamp_sec());
  } else {
    AERROR << "Invalid localization input. localization header is empty.";
    return false;
  }

  if (!localization.has_orientation()) {
    AERROR << "Invalid localization input. localization orientation is empty.";
    return false;
  }
  const auto& orientation = localization.orientation();
  if (localization.has_eular_angles()) {
    localize_pose_.heading = localization.eular_angles().x();
  } else {
    localize_pose_.heading = QuaternionToHeading(orientation.qw(), orientation.qx(),
                                                 orientation.qy(), orientation.qz());
  }
  localize_pose_.is_valid = true;

  if (FLAGS_use_utm_coordinate) {
    localize_pose_.x = localization.gloal_localize().x();
    localize_pose_.y = localization.gloal_localize().y();
    localize_pose_.heading = localization.gloal_localize().theta();
  }
  
  const double rear_axle_to_center = 
      truck_config_.tractor_config().rear_axle_to_center();
  mutable_tractor_state->set_center_x(
      tractor_x() + rear_axle_to_center * std::cos(tractor_heading()));
  mutable_tractor_state->set_center_y(
      tractor_y() + rear_axle_to_center * std::sin(tractor_heading()));

  if (localization.has_linear_velocity()) {
    double raw_speed = localization.linear_velocity().x();
    if (std::fabs(raw_speed) < 0.05) {
      raw_speed = 0.0;
    }
    // 3点中值滤波 — 去除单帧孤立野点
    speed_median_buffer_[speed_median_count_ % 3] = raw_speed;
    ++speed_median_count_;
    double median_speed = raw_speed;
    if (speed_median_count_ >= 3) {
      std::array<double, 3> sorted = speed_median_buffer_;
      std::sort(sorted.begin(), sorted.end());
      median_speed = sorted[1];
    }
    // 底盘车速交叉校验 — 去除单帧和多帧跳变，定位速度跳变时，用底盘车速替代 L4-38885
    double filtered_speed = median_speed;
    if (speed_median_count_ >= 3 &&
        chassis_info.has_vehicle_speed_info() &&
        chassis_info.vehicle_speed_info().has_speed()) {
      double chassis_speed = chassis_info.vehicle_speed_info().speed();
      constexpr double kSpeedCrossCheckThreshold = 1.0;  // m/s
      if (std::fabs(median_speed - chassis_speed) > kSpeedCrossCheckThreshold) {
        AWARN << "Speed jump detected, use chassis speed: loc=" << median_speed
              << ", chassis=" << chassis_speed;
        filtered_speed = chassis_speed;
      }
    }
    last_filtered_speed_ = filtered_speed;
    mutable_tractor_state->set_linear_velocity(filtered_speed);
  } else {
    AERROR << "Invalid localization input. localization linear_velocity is empty.";
    // return false;
    if (!chassis_info.has_vehicle_speed_info()) {
      AERROR << "Invalid chassis input. chassis vehicle_speed_info is empty.";
      return false;
    }
    const auto& vehicle_speed_info = chassis_info.vehicle_speed_info();
    if (vehicle_speed_info.has_speed()) {
      mutable_tractor_state->set_linear_velocity(vehicle_speed_info.speed());
    } else {
      AERROR << "Invalid vehicle_speed_info input. vehicle_speed_info speed_ms is empty.";
      return false;
    }
  }

  // if (chassis_info.has_vehicle_speed_info() && 
  //     chassis_info.vehicle_speed_info().has_acceleration()) {
  //   if (std::fabs(chassis_info.vehicle_speed_info().acceleration()) >= 0.01) { 
  //     mutable_tractor_state->set_linear_acceleration(
  //         chassis_info.vehicle_speed_info().acceleration());
  //   } else {
  //     mutable_tractor_state->set_linear_acceleration(0.0);
  //   }
  // } else 
  if (localization.has_linear_acceleration()) {
    // AWARN << "Invalid vehicle_speed_info input. Or vehicle_speed_info acceleration is empty. "
    //       << "Using localization input.";
    if (std::fabs(localization.linear_acceleration().x()) >= 0.05) {
      mutable_tractor_state->set_linear_acceleration(localization.linear_acceleration().x());
    } else {
      mutable_tractor_state->set_linear_acceleration(0.0);
    }
  } else {
    AERROR << "Invalid vehicle_speed_info input. Or vehicle_speed_info acceleration is empty.";
    AERROR << "Invalid localization input. localization linear_acceleration is empty.";
    return false;
  }

  // if (localization.has_linear_acceleration()) {
  //   if (std::fabs(localization.linear_acceleration().x()) >= 0.05) {
  //     mutable_tractor_state->set_linear_acceleration(localization.linear_acceleration().x());
  //   } else {
  //     mutable_tractor_state->set_linear_acceleration(0.0);
  //   }
  // } else {
  //   AERROR << "Invalid localization input. localization linear_acceleration is empty.";
  //   if (!chassis_info.has_vehicle_speed_info()) {
  //     AERROR << "Invalid chassis input. chassis vehicle_speed_info is empty.";
  //     return false;
  //   }
  //   if (chassis_info.vehicle_speed_info().has_acceleration()) {
  //     mutable_tractor_state->set_linear_acceleration(
  //         chassis_info.vehicle_speed_info().acceleration());
  //   } else {
  //     AERROR << "Invalid vehicle_speed_info input. vehicle_speed_info acceleration is empty.";
  //     return false;
  //   }
  // }

  if (localization.has_angular_velocity()) {
    mutable_tractor_state->set_angular_velocity(localization.angular_velocity().z());
  } else {
    AERROR << "Invalid localization input. localization angular_velocity is empty.";
    return false;
  }

  if (localization.has_eular_angles()) {
    mutable_tractor_state->set_roll(localization.eular_angles().z());
    mutable_tractor_state->set_pitch(localization.eular_angles().y());
    mutable_tractor_state->set_yaw(localization.eular_angles().x());
  } else {
    AERROR << "Invalid localization input. localization eular_angles is empty.";
    EulerAnglesZXYd euler_angle(orientation.qw(), orientation.qx(),
                                orientation.qy(), orientation.qz());
    mutable_tractor_state->set_roll(euler_angle.roll());
    mutable_tractor_state->set_pitch(euler_angle.pitch());
    mutable_tractor_state->set_yaw(euler_angle.yaw());
  }

  return true;
}

bool TruckStateProvider::ConstructFromChassis(const ChassisInfo& chassis_info) {
  auto mutable_tractor_state = truck_state_.mutable_tractor_state();
  if (chassis_info.has_gear_info() && 
      chassis_info.gear_info().has_gearbox_actual()) {
    mutable_tractor_state->set_gear(chassis_info.gear_info().gearbox_actual());
  } else {
    AERROR << "Invalid chassis input. chassis gear_position is empty.";
    mutable_tractor_state->set_gear(GearPosition::GEAR_UNKNOWN);
    return false;
  }

  if (chassis_info.has_steer_info() && 
      chassis_info.steer_info().has_steer_angle_actual()) {
    mutable_tractor_state->set_steering_angle(
        chassis_info.steer_info().steer_angle_actual());
    double steer_ratio = truck_config_.tractor_config().steer_ratio();
    // Chassis steering wheel angle is already in rad
    mutable_tractor_state->set_front_wheel_angle(steering_angle() / steer_ratio);
  } else {
    AERROR << "Invalid chassis input. chassis steering_angle is empty.";
    return false;
  }

  if (std::fabs(mutable_tractor_state->linear_velocity()) < 0.5) {
    mutable_tractor_state->set_kappa(0.0);
  } else {
    mutable_tractor_state->set_kappa(
        mutable_tractor_state->angular_velocity() / mutable_tractor_state->linear_velocity());
  }

  if (chassis_info.has_vehicle_body_info() &&
      chassis_info.vehicle_body_info().has_is_trailer_jointed()) {
    const bool chassis_jointed =
        chassis_info.vehicle_body_info().is_trailer_jointed();
    bool jointed = chassis_jointed;
    if (hmi_towing_ == kHmiTowing || hmi_towing_ == kHmiNotTowing) {
      jointed = hmi_towing_ == kHmiTowing;
    }
    const bool mismatch = jointed != chassis_jointed;
    if (mismatch && !towing_mismatch_) {
      AERROR << "Trailer jointed from HMI towing=" << hmi_towing_
             << " overrides chassis is_trailer_jointed=" << chassis_jointed;
    }
    towing_mismatch_ = mismatch;
    truck_state_.set_trailer_jointed(jointed);
  } else {
    AERROR << "Invalid chassis input. chassis trailer_jointed is empty.";
    return false;
  }

  // if (chassis_info.has_vehicle_body_info() &&
  //     chassis_info.vehicle_body_info().has_vehicle_mass()) {
  //   truck_state_.set_mass(chassis_info.vehicle_body_info().vehicle_mass());
  // } else {
  //   AERROR << "Invalid chassis input. chassis mass is empty.";
  //   return false;
  // }
  return true;
}

double TruckStateProvider::SmoothTrailerHeadingWithKalman(const double trailer_heading) {
  static auto& tractor_config = truck_config_.tractor_config();
  static auto& trailer_config = truck_config_.trailer_config();

  double lambda = NormalizeAngle(tractor_heading() - last_trailer_heading_);
  
  double ds = std::hypot(localize_pose_.x - last_localize_pose_.x, 
                         localize_pose_.y - last_localize_pose_.y);
  if (ds > 120.0 / 3.6 * 0.1 || ds < kMathEpsilon) {
    ds = 0.0;
  }
  ds = mean_filter_.Update(ds);

  // model
  // double f =
  //     1.0 / trailer_config.wheel_base() *
  //     (std::sin(lambda) - truck_config_.tractor_rear_axle_to_hitch() /
  //                             tractor_config.wheel_base() * std::cos(lambda) *
  //                             std::tan(front_wheel_angle()));

  // Jacobi matrix
  double F = 1 - ds / trailer_config.wheel_base() *
                     (std::cos(lambda) +
                      truck_config_.tractor_rear_axle_to_hitch() /
                          tractor_config.wheel_base() * std::sin(lambda) *
                          std::tan(front_wheel_angle()));

  // predticion
  // double theta_prediction = last_trailer_heading_ + f * ds;
  // predticion variable covariance
  p_ = F * p_ * F + truck_state_config_.process_nosie_covariance();
  double K = p_ / (p_ + truck_state_config_.measure_covariance());
  // double trailer_heading_filter = 
  //     NormalizeAngle(theta_prediction + K * (trailer_heading - theta_prediction));
  p_ = (1.0 - K) * p_;
  return trailer_heading;
}

void TruckStateProvider::UpdataTrailerState(const double trailer_heading) {
  const double tractor_rear_axle_to_hitch = truck_config_.tractor_rear_axle_to_hitch();
  const double hitch_x = tractor_x() - tractor_rear_axle_to_hitch * std::cos(tractor_heading());
  const double hitch_y = tractor_y() - tractor_rear_axle_to_hitch * std::sin(tractor_heading());

  const double trailer_wheel_base = truck_config_.trailer_config().wheel_base();
  const double x = hitch_x - trailer_wheel_base * std::cos(trailer_heading);
  const double y = hitch_y - trailer_wheel_base * std::sin(trailer_heading);
  auto* mutable_trailer_state = truck_state_.mutable_trailer_state();
  mutable_trailer_state->set_x(x);
  mutable_trailer_state->set_y(y);
  mutable_trailer_state->set_heading(trailer_heading);

  const double rear_axle_to_center = truck_config_.trailer_config().rear_axle_to_center();
  mutable_trailer_state->set_center_x(trailer_x() + rear_axle_to_center * std::cos(trailer_heading));
  mutable_trailer_state->set_center_y(trailer_y() + rear_axle_to_center * std::sin(trailer_heading));
}

bool TruckStateProvider::IsTruckGoStraight() {
  double last_speed = last_truck_state_.tractor_state().linear_velocity();
  double last_timestamp = last_truck_state_.timestamp();
  double distance = (speed() + last_speed) * (timestamp() - last_timestamp) / 2.0;
  if (speed() > 0.1 && std::fabs(kappa()) < 0.01) {
    go_straight_distance_ += distance;
  } else {
    go_straight_distance_ -= distance;
  }
  go_straight_distance_ = (go_straight_distance_ > kMathEpsilon)
                              ? go_straight_distance_ : 0;
  go_straight_distance_ = std::fmin(go_straight_distance_, 
                                    truck_state_config_.go_straight_distance() + 20.0);
  return go_straight_distance_ >= truck_state_config_.go_straight_distance();
}

double TruckStateProvider::CalculateTrailerHeadingWithTractor() {
  const double trailer_wb = truck_config_.trailer_config().wheel_base();
  const double tractor_rear_axle_to_hitch = truck_config_.tractor_rear_axle_to_hitch();

  const double pre_tractor_x = last_localize_pose_.x;
  const double pre_tractor_y = last_localize_pose_.y;
  const double pre_tractor_heading = last_localize_pose_.heading;
  const double delta_tractor_heading = AngleDiff(pre_tractor_heading, localize_pose_.heading);
  const double delta_length = std::hypot(localize_pose_.x - pre_tractor_x,
                                         localize_pose_.y - pre_tractor_y);
  
  double trailer_heading = last_trailer_heading_;
  double delta_trailer_heading = 0.0;
  if (std::fabs(delta_tractor_heading) >= 0.01) {
    constexpr int min_num = 3; 
    double arc_length = delta_length / 2.0 / std::sin(delta_tractor_heading / 2.0) * delta_tractor_heading;
    double step_arc_length = 0.1;
    int step_num = static_cast<int>(std::floor(arc_length / step_arc_length)) > min_num 
                       ? static_cast<int>(std::floor(arc_length / step_arc_length)) : min_num;
    step_arc_length = arc_length / step_num;
    double step_delta_heading = delta_tractor_heading / step_num;

    for (int i = 0; i < step_num; ++i) {
      double current_step_heanding = pre_tractor_heading + i * step_delta_heading;
      delta_trailer_heading = step_arc_length / trailer_wb * std::sin(current_step_heanding - trailer_heading) 
          - tractor_rear_axle_to_hitch * step_delta_heading / trailer_wb * std::cos(current_step_heanding - trailer_heading);
      trailer_heading += delta_trailer_heading;
    }
  } else {
    delta_trailer_heading = delta_length / trailer_wb * std::sin(pre_tractor_heading - trailer_heading) - 
        tractor_rear_axle_to_hitch * delta_tractor_heading / trailer_wb * std::cos(pre_tractor_heading - trailer_heading);
    trailer_heading += delta_trailer_heading;
  }

  return NormalizeAngle(trailer_heading);
}

} // namespace pnc
} // namespace deepway
