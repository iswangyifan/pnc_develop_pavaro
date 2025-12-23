/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mass_identification.h"

#include <numeric>  

#include "Eigen/Dense"
#include "common/control_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace control {

MassIdentification::MassIdentification(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {}

MassIdentification::~MassIdentification() {}

bool MassIdentification::Init(const pnc::TaskConfig &config) {
  config_ = config.mass_identification_config();
  // ADEBUG << "MassIdentificationConfig: " << config_.ShortDebugString();

  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  tractor_mass_min_limit_ = truck_param_.tractor_config()
                                .tractor_mass_min_limit();  // tractor min mass
  tractor_mass_max_limit_ = truck_param_.tractor_config()
                                .tractor_mass_max_limit();  // tractor max mass
  tractor_trailer_mass_min_limit_ =
      truck_param_.trailer_config()
          .tractor_trailer_mass_min_limit();  // tractor + empty trailer
  tractor_trailer_mass_max_limit_ =
      truck_param_.trailer_config().tractor_trailer_mass_max_limit();  //
  wheel_radius_ = truck_param_.wheel_rolling_radius();

  const auto &resistance_force_table = config_.resistance_force_table();
  pnc::Interpolation2D::DataType xyz1;
  for (const auto &scheduler : resistance_force_table.scheduler()) {
    xyz1.push_back(std::make_tuple(scheduler.speed_kph(), scheduler.mass_kg(),
                                   scheduler.force_n()));
  }
  resistance_force_interpolation_.reset(new pnc::Interpolation2D);
  if (!resistance_force_interpolation_->Init(xyz1)) {
    AERROR << "Fail to load resistance force table";
    return false;
  }
  digital_filter_acceleration_x_.Init(FLAGS_control_period, 3.0);
  digital_filter_v_mps_.Init(FLAGS_control_period, 2.0);
  digital_filter_whole_force_.Init(FLAGS_control_period, 2.0);
  digital_filter_ay_cal_.Init(FLAGS_control_period, 4.0);

  std::uint_fast8_t filter_window_size = 50;
  acceleration_x_mean_filter_ = pnc::MeanFilter(filter_window_size);
  whole_force_mean_filter_ = pnc::MeanFilter(filter_window_size);

  fai_ = Eigen::MatrixXd::Zero(3, 3);
  state_ = Eigen::MatrixXd::Zero(3, 1);
  y_ = Eigen::MatrixXd::Zero(3, 1);

  return true;
}

bool MassIdentification::Execute(const LocalView &local_view,
                                 ControlCommand *const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  injector_->set_vehicle_mass(
      (tractor_mass_min_limit_ + tractor_mass_max_limit_) /
      2.0);  // default mass, only tractor, 11446kg

  if (config_.is_empty_trailer()) {
    injector_->set_vehicle_mass(
        config_.vehicle_empty_trailer_mass());  // empty trailer 11446 + 6500
  }
  if (config_.is_half_trailer()) {
    injector_->set_vehicle_mass(
        config_.vehicle_half_trailer_mass());  // half trailer 11446 + 22360
  }
  if (config_.is_full_trailer()) {
    injector_->set_vehicle_mass(
        config_.vehicle_full_trailer_mass());  // full trailer, 11446 + 38220
  }

  if (!config_.enable_mass_identification_task()) {
    ADEBUG << "skip mass identification task by config, vehicle mass: "
           << injector_->vehicle_mass() << " kg. ";
    cmd->set_vehicle_mass(injector_->vehicle_mass());
    return true;
  } else {
    ADEBUG << "vehicle mass raw: " << injector_->vehicle_mass() << " kg. ";
  }

  // algorithm begins after 100 control loop
  run_count_++;
  if (run_count_ >= 100) {
    run_count_ = 100;
  }
  ++run_5Hz_count_;
  ++run_1Hz_count_;

  auto *debug = cmd->mutable_debug()->mutable_mass_identification_debug();

  double timestamp_now = pnc::Time::NowInMilliSeconds();
  time_diff_s_ =
      std::max(std::min((timestamp_now - timestamp_last_) / (1e3), 1.0), 0.001);
  ADEBUG << "time_diff_s_ : " << time_diff_s_;

  timestamp_last_ = timestamp_now;
  if (run_count_ >= 100) {
    if (!EstimateVehicleMass(local_view, debug)) {
      AWARN << "estimate vehicle mass failed. ";
    } else {
      injector_->set_vehicle_mass(weight_mean_divide_);
    }
  }
  if (run_5Hz_count_ >= 10) {
    run_5Hz_count_ = 0;
  }
  if (run_1Hz_count_ >= 50) {
    run_1Hz_count_ = 0;
  }

  cmd->set_vehicle_mass(injector_->vehicle_mass());
  pnc::TruckStateProvider::UpdateVehicleMass(injector_->vehicle_mass());
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void MassIdentification::Reset() {}

bool MassIdentification::EstimateVehicleMass(const LocalView &local_view,
                                             MassIdentificationDebug *debug) {
  double v_ego = pnc::TruckStateProvider::speed();
  double steer_angle_deg =
      local_view.chassis_info->steer_info().steer_angle_actual() * 180 / M_PI;
  double wheel_torque =
      local_view.chassis_info->throttle_info().motor_torque_actual();
  double pitch_angle = pnc::TruckStateProvider::pitch();
  // double roll_angle = pnc::TruckStateProvider::roll();
  double total_resistance_force = resistance_force_interpolation_->Interpolate(
      std::make_pair(v_ego * 3.6, weight_mean_divide_));

  // double whole_force = wheel_torque / wheel_radius -
  // total_resistance_force-9.8*(pitch_angle-mean_pitch_)*weight_mean_divide_;
  double whole_force = wheel_torque / wheel_radius_ - total_resistance_force;
  v_ego_filter_ = digital_filter_v_mps_.Filter(v_ego);
  ADEBUG << "v_ego: " << v_ego << ", v_ego_filter_: " << v_ego_filter_;
  double whole_force_filter = digital_filter_whole_force_.Filter(whole_force);

  double acceleration_x = (v_ego_filter_ - v_ego_last_) / time_diff_s_;

  if (FLAGS_enable_simulation_mode) {
    acceleration_x = local_view.chassis_info->vehicle_speed_info()
                         .acceleration();  // for simulation
  }

  double acceleration_x_filter =
      digital_filter_acceleration_x_.Filter(acceleration_x);
  acceleration_x_mf_ = acceleration_x_mean_filter_.Update(acceleration_x);
  whole_force_mf_ = whole_force_mean_filter_.Update(whole_force_filter);

  // 最开始的几帧不进行计算，因为车速不对
  uint16_t data_size = 500;

  if (v_ego < 0.1) {
    stop_count_++;
  } else {
    stop_count_ = 0;
  }

  if (static_cast<double>(stop_count_) * FLAGS_control_period >= 240.0) {
    stop_count_reset_ = data_size_reset_;
    stop_count_ = 15001;  // 300s/0.02+1
  }

  // double deque_size = 0;

  // ??
  if (run_1Hz_count_ == 50) {
    if (std::fabs(acceleration_x_mf_) < 0.3 && v_ego > 2.0 &&
        std::fabs(steer_angle_deg) < 100 && std::fabs(pitch_angle) < 0.0262) {
      sum_pitch_ += pitch_angle * v_ego * FLAGS_control_period * 50;
      sum_pitch_s_ += v_ego * FLAGS_control_period * 50;
      mean_pitch_angle_ = sum_pitch_ / sum_pitch_s_;
    }
  }

  if (whole_force_mf_ > 2000.0 && whole_force_filter > 2000.0 &&
      acceleration_x_mf_ > 0.2 && v_ego < 20.0 && v_ego > 1.0 &&
      std::fabs(steer_angle_deg) < 90.0 && acceleration_x_filter > 0.1 &&
      std::fabs(pitch_angle - mean_pitch_angle_) < 0.0262) {
    ADEBUG << "vehicle mass estimator core logic:";

    if (whole_force_filter / acceleration_x_filter < 0.5 * 11446) {
      ADEBUG << "estimated value too small !!";
      v_ego_last_ = v_ego_filter_;
      return true;
    }

    if (whole_force_filter / acceleration_x_filter > 1.5 * 49666) {
      ADEBUG << "estimated value too big !!";
      v_ego_last_ = v_ego_filter_;
      return true;
    }

    // calculate vehicle mass fast
    if (deque_x_.size() < 50) {
      sum_x_fast_ += acceleration_x_filter;
      sum_y_fast_ += whole_force_filter;
      weight_mean_divide_fast_ = sum_y_fast_ / sum_x_fast_;
      weight_mean_divide_fast_raw_ = weight_mean_divide_fast_;
      ADEBUG << "weight_mean_divide_fast_raw_ : "
             << weight_mean_divide_fast_raw_;
      weight_mean_divide_fast_ = std::max(
          std::min(weight_mean_divide_fast_, tractor_trailer_mass_max_limit_),
          tractor_mass_min_limit_ / 0.96);
      ADEBUG << "weight_mean_divide_fast final : " << weight_mean_divide_fast_;
    }

    // method two
    // if (acceleration_x_mf_ > 0.2 && v_ego < 20.0 && v_ego > 1.0) {
    //   method_two_count_++;
    //   if (method_two_count_ == 3) {
    //     fai_(0, 0) = acceleration_x_filter;
    //     y_(0, 0) = whole_force_filter;
    //     fai_(0, 1) =
    //         pnc::TruckStateProvider::speed() *
    //         pnc::TruckStateProvider::speed();
    //   } else if (method_two_count_ == 6) {
    //     fai_(1, 0) = acceleration_x_filter;
    //     y_(1, 0) = whole_force_filter;
    //     fai_(1, 1) =
    //         pnc::TruckStateProvider::speed() *
    //         pnc::TruckStateProvider::speed();
    //   } else if (method_two_count_ == 9) {
    //     fai_(2, 0) = acceleration_x_filter;
    //     y_(2, 0) = whole_force_filter;
    //     fai_(2, 1) =
    //         pnc::TruckStateProvider::speed() *
    //         pnc::TruckStateProvider::speed();
    //   }
    //   if (method_two_count_ > 10) {
    //     EstimateVehicleMassMethodTwo();
    //     method_two_count_ = 0;
    //   }
    // }

    // method three
    acceleration_x_three_ = acceleration_x_filter;
    whole_force_filter_three_ = whole_force_filter;
    EstimateVehicleMassMethodThree();

    // calculate vehicle mass by rate of 5Hz
    if (run_5Hz_count_ == 10) {
      if (!EstimateVehicleMassSlowly(data_size, acceleration_x_filter,
                                     whole_force_filter)) {
        AWARN << "estimate vehicle mass slowly failed. ";
        v_ego_last_ = v_ego_filter_;
        return false;
      }
    }
  }

  v_ego_last_ = v_ego_filter_;

  // debug info
  debug->set_weight_mean_divide(weight_mean_divide_);
  debug->set_resistance_force_n(total_resistance_force);
  debug->set_whole_force(whole_force);
  debug->set_v_ego_filter(v_ego_filter_);
  debug->set_whole_force_filter(whole_force_filter);
  debug->set_acceleration_x_by_v(acceleration_x);
  debug->set_acceleration_x_mean_filter(acceleration_x_mf_);
  debug->set_whole_force_mean_filter(whole_force_mf_);
  debug->set_deque_size(static_cast<uint>(deque_x_.size()));
  debug->set_weight_mean_divide_fast(weight_mean_divide_fast_raw_);
  debug->set_weight_mean_divide_raw(weight_mean_divide_raw_);
  debug->set_stop_count_reset(stop_count_reset_);
  debug->set_stop_count(static_cast<uint>(stop_count_));
  debug->set_acceleration_x_by_v_filter(acceleration_x_filter);
  return true;
}

bool MassIdentification::EstimateVehicleMassSlowly(uint16_t data_size, double x,
                                                   double y) {
  ADEBUG << "deque_x_.size(): " << deque_x_.size()
         << ",data_size: " << data_size << ",x: " << x << ",sum_x_: " << sum_x_
         << ",sum_x_ / deque_x_.size(): "
         << sum_x_ / static_cast<double>(deque_x_.size());
  if (deque_x_.size() >= data_size &&
      x < (0.7 * sum_x_ / static_cast<double>(deque_x_.size()))) {
    // do not consider this value
    ADEBUG << "do not consider this value, acc :" << x;
    return true;
  }
  if (std::fabs(weight_mean_divide_ - y / x) / weight_mean_divide_ > 0.5 &&
      deque_x_.size() > 50) {
    x *= 0.2;  // 减少异常数据的影响
    y *= 0.2;
    ADEBUG << "aaaa ";
  }
  deque_x_.push_back(x);
  deque_y_.push_back(y);
  sum_x_ += x;
  sum_y_ += y;
  if (stop_count_reset_ > 0) {
    stop_count_reset_--;
    data_size = data_size_reset_;
  } else {
    stop_count_reset_ = 0;
  }

  while (deque_x_.size() > data_size) {
    double removed_x = deque_x_.front();
    double removed_y = deque_y_.front();
    deque_x_.pop_front();
    deque_y_.pop_front();
    sum_x_ -= removed_x;
    sum_y_ -= removed_y;
  }
  if (deque_x_.size() >= 50) {
    weight_mean_divide_ = sum_y_ / sum_x_;
    weight_mean_divide_raw_ = weight_mean_divide_;  // for debug
    ADEBUG << "weight_mean_divide_raw_:" << weight_mean_divide_raw_;
    weight_mean_divide_ =
        std::max(std::min(weight_mean_divide_, tractor_trailer_mass_max_limit_),
                 tractor_mass_min_limit_ / 0.96);
    ADEBUG << "weight_mean_divide_:" << weight_mean_divide_;

  } else {
    weight_mean_divide_ = weight_mean_divide_fast_;
  }
  // 发现计算的车重总是比实际的要稍微大一点，可能是由于轮胎的滑移导致的，所以乘一定的缩放系数
  weight_mean_divide_ *= 0.96;

  ADEBUG << "weight_mean_divide final:" << weight_mean_divide_;

  return true;
}

// method two, calculate mass , air_resistance, rolling_resistance at the same
void MassIdentification::EstimateVehicleMassMethodTwo() {
  fai_(0, 2) = 1.0;
  fai_(1, 2) = 1.0;
  fai_(2, 2) = 1.0;

  // state_ = (fai_.transpose() * fai_)
  //              .colPivHouseholderQr()
  //              .solve(fai_.transpose() * y_);
  // state_ = (fai_.transpose() * fai_).inverse() * fai_.transpose() * y_;
  state_ = fai_.inverse() * y_;  // why this will cause control module core down

  ADEBUG << "fai_: " << fai_;
  ADEBUG << "Y: " << y_;
  ADEBUG << "state_: " << state_;

  double air_coff_est = state_(1, 0);
  double air_coff_real = 0.5 * 0.8 * 8.5 * 1.2258;
  ADEBUG << "air_coff_est: " << air_coff_est << ", mass: " << state_(0, 0)
         << ", rolling resistance: " << state_(2, 0);
  // erro less than 0.3 ?
  ADEBUG << "air_coff_est real_err: " << air_coff_est - air_coff_real;

  if (std::fabs(air_coff_est - air_coff_real) < 0.3) {
    air_coff_buffer_.push_back(air_coff_est);
    vehicle_mass_buffer_.push_back(state_(0, 0));
  }

  if (vehicle_mass_buffer_.size() > 50) {
    air_coff_buffer_.pop_front();
    vehicle_mass_buffer_.pop_front();
  }

  if (vehicle_mass_buffer_.size() > 10) {
    double vehicle_mass_sum = std::accumulate(vehicle_mass_buffer_.begin(),
                                              vehicle_mass_buffer_.end(), 0.0);
    double vehicle_mass_mean =
        vehicle_mass_sum / static_cast<double>(vehicle_mass_buffer_.size());
    ADEBUG << "method vehicle_mass_mean: " << vehicle_mass_mean;

    if (std::fabs(vehicle_mass_mean) < 17946) {
      vehicle_mass_mean = 17946;
    }

    double error_threshold = 0.0;
    for (std::deque<double>::iterator it = vehicle_mass_buffer_.begin();
         it != vehicle_mass_buffer_.end(); it++) {
      error_threshold +=
          std::pow((*it - vehicle_mass_mean) / vehicle_mass_mean, 2);
    }
    ADEBUG << "error_threshold: " << error_threshold;

    if (error_threshold < 4.0) {
      ADEBUG << "mass estimation calculation ended. ";
    }
  }
}

// method three, calculate resistance firstly, then calculate mass
void MassIdentification::EstimateVehicleMassMethodThree() {
  if (pnc::TruckStateProvider::speed() > 1.0 &&
      pnc::TruckStateProvider::speed() < 16.66) {
    if (acceleration_x_three_ > 0.1 && acceleration_x_three_ < 0.5) {
      // calculate resistance
      air_and_rolling_resistance_ =
          whole_force_filter_three_ - origin_mass_ * acceleration_x_three_;
      ADEBUG << "air_and_rolling_resistance_: " << air_and_rolling_resistance_;

      air_and_rolling_resistance_buffer_.push_back(air_and_rolling_resistance_);

      if (air_and_rolling_resistance_buffer_.size() > 50) {
        air_and_rolling_resistance_buffer_.pop_front();
        double air_and_rolling_resistance_sum =
            std::accumulate(air_and_rolling_resistance_buffer_.begin(),
                            air_and_rolling_resistance_buffer_.end(), 0.0);
        double air_and_rolling_resistance_mean =
            air_and_rolling_resistance_sum /
            static_cast<double>(vehicle_mass_buffer_.size());
        AINFO << "air_and_rolling_resistance_mean: "
              << air_and_rolling_resistance_mean;
        air_and_rolling_resistance_ = air_and_rolling_resistance_mean;
      }
    }

    if (acceleration_x_three_ > 0.5 && acceleration_x_three_ < 2.0) {
      // calculate vehicle mass
      origin_mass_ = (whole_force_filter_three_ - air_and_rolling_resistance_) /
                     acceleration_x_three_;
      ADEBUG << "origin_mass_: " << origin_mass_;
      vehicle_mass_buffer_.push_back(origin_mass_);

      if (vehicle_mass_buffer_.size() > 50) {
        vehicle_mass_buffer_.pop_front();
        double vehicle_mass_sum = std::accumulate(
            vehicle_mass_buffer_.begin(), vehicle_mass_buffer_.end(), 0.0);
        double vehicle_mass_mean =
            vehicle_mass_sum / static_cast<double>(vehicle_mass_buffer_.size());
        AINFO << "vehicle_mass_mean: " << vehicle_mass_mean;

        if (std::fabs(vehicle_mass_mean) < 10000) {
          vehicle_mass_mean = 10000;
        }

        double error_threshold = 0.0;
        for (std::deque<double>::iterator it = vehicle_mass_buffer_.begin();
             it != vehicle_mass_buffer_.end(); it++) {
          error_threshold +=
              std::pow((*it - vehicle_mass_mean) / vehicle_mass_mean, 2);
        }
        ADEBUG << "error_threshold: " << error_threshold;

        if (error_threshold < 4.0) {
          ADEBUG << "mass estimation calculation ended. ";
        }
      }
    }
  }
}

}  // namespace control

}  // namespace deepway
