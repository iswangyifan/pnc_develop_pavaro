/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MASS_IDENTIFICATION_H_
#define CONTROL_TASKS_MASS_IDENTIFICATION_H_

#include "Eigen/Core"
#include "common/filter/mean_filter.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/math/interpolation_2d.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {
class MassIdentification : public Task {
 public:
  MassIdentification(const pnc::TaskConfig& config,
                     const std::shared_ptr<DependencyInjector>& injector);
  ~MassIdentification();
  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  bool EstimateVehicleMass(const LocalView& local_view,
                           MassIdentificationDebug* debug);
  bool EstimateVehicleMassSlowly(uint16_t data_size, double x, double y);
  void EstimateVehicleMassMethodTwo();
  void EstimateVehicleMassMethodThree();

 private:
  MassIdentificationConfig config_;
  pnc::TruckConfig truck_param_;

  double tractor_mass_min_limit_ = 0.0;
  double tractor_mass_max_limit_ = 0.0;
  double tractor_trailer_mass_min_limit_ = 0.0;  // tractor + empty trailer
  double tractor_trailer_mass_max_limit_ = 0.0;  // tractor +  full trailer

  pnc::MeanFilter mass_mean_filter_;
  std::unique_ptr<pnc::Interpolation2D> resistance_force_interpolation_;

  // weight estimate
  double weight_mean_divide_ = 17280.0;
  double weight_mean_divide_raw_ = 0.0;
  double weight_mean_divide_fast_ = 17280.0;
  double weight_mean_divide_fast_raw_ = 0.0;

  pnc::SecondOrderLowPassFilter digital_filter_v_mps_;
  pnc::SecondOrderLowPassFilter digital_filter_acceleration_x_;
  pnc::SecondOrderLowPassFilter digital_filter_whole_force_;
  pnc::SecondOrderLowPassFilter digital_filter_ay_cal_;
  pnc::MeanFilter acceleration_x_mean_filter_;
  pnc::MeanFilter whole_force_mean_filter_;
  double timestamp_last_ = 0;
  double time_diff_s_ = 0;
  double v_ego_last_ = 0;
  uint32_t run_count_ = 0;
  int32_t stop_count_reset_ = 0;
  std::deque<double> deque_x_;
  std::deque<double> deque_y_;
  std::deque<double> deque_x_fast_;
  std::deque<double> deque_y_fast_;
  double sum_x_ = 0;
  double sum_y_ = 0;
  double sum_x_fast_ = 0;
  double sum_y_fast_ = 0;
  uint64_t stop_count_ = 0;
  uint16_t data_size_reset_ = 50;

  double mean_pitch_angle_ = 0.0;  // rad
  double sum_pitch_s_ = 5000.0;    // m
  double sum_pitch_ = mean_pitch_angle_ * sum_pitch_s_;

  uint32_t run_5Hz_count_ = 0;  // T=10*0.02=0.2s
  uint32_t run_1Hz_count_ = 0;  // T=50*0.02=1.0s

  Eigen::MatrixXd fai_;
  Eigen::MatrixXd state_;
  Eigen::MatrixXd y_;

  double accleration_x_mf_ = 0.0;
  double v_ego_filter_ = 0.0;
  double whole_force_mf_ = 0.0;

  double previous_acc_;
  double previous_previous_acc_ = 0.0;
  double previous_y_ = 0.0;
  double previous_previous_y_ = 0.0;
  double previous_speed_ = 0.0;
  double previous_previous_speed_ = 0.0;

  std::deque<double> air_coff_buffer_;
  std::deque<double> vehicle_mass_buffer_;

  double accleration_x_three_ = 0.0;
  double whole_force_filter_three_ = 0.0;
  double air_and_rolling_resistance_ = 0.0;

  double origin_mass_ = 11000;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MASS_IDENTIFICATION_H_
