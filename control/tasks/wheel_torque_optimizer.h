/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_
#define CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_

#include "common/filter/first_order_lowpass_filter.h"
#include "common/filter/mean_filter.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/trajectory_analyzer.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {
class WheelTorqueOptimizer : public Task {
 public:
  WheelTorqueOptimizer(const pnc::TaskConfig& config,
                       const std::shared_ptr<DependencyInjector>& injector);
  ~WheelTorqueOptimizer();
  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

  const std::string& Name() const override { return name_; }

 private:
  void InitFilters();
  void CalculateCommandByPathRemain(LongitudinalProcessInfo* const process_info,
                                    double* const brake_acceleration_cmd);
  void GetPathRemain(LongitudinalProcessInfo* const process_info);

  double InverseLongitudinalModel(const double& acceleration_cmd);
  const double CalculateVehicleMass();
  void CalculateGearPositionCommand(ControlCommand* const cmd);

 private:
  WheelTorqueOptimizerConfig control_config_;
  pnc::TruckConfig truck_param_;
  double wheel_rolling_radius_ = 0.0;
  double ts_ = 0.0;
  std::string name_;
  double preview_time_;

  double vehicle_jerk_limit_;
  double max_acceleration_ = 0.0;                // 1.3
  double max_deceleration_ = 0.0;                // -1.5
  double tractor_mass_min_limit_ = 0.0;          // tractor min mass
  double tractor_mass_max_limit_ = 0.0;          // tractor max mass
  double tractor_trailer_mass_min_limit_ = 0.0;  // tractor + empty trailer
  double tractor_trailer_mass_max_limit_ = 0.0;  // tractor +  full trailer

  const planning::ADCTrajectory* trajectory_message_ = nullptr;
  const pnc::Chassis* chassis_ = nullptr;
  double previous_acceleration_cmd_ = 0.0;
  double previous_wheel_torque_cmd_ = 0.0;

  TrajectoryAnalyzer trajectory_analyzer_;

  pnc::FirstOrderLowPassFilter digital_filter_brake_;
  pnc::FirstOrderLowPassFilter digital_filter_acceleration_;
  pnc::FirstOrderLowPassFilter digital_filter_wheel_torque_;
  pnc::FirstOrderLowPassFilter digital_filter_pitch_angle_;

  pnc::MeanFilter mean_filter_vehicle_mass_;

  bool enter_full_stop_ = false;
  bool prepare_for_stop_ = false;
  bool full_stop_ = false;

  uint32_t enter_full_stop_count_ = 0;
  uint32_t quit_full_stop_count_ = 0;
  double acceleration_cmd_kinematic_ = 0;
  int vehicle_acceleration_count_ = 0;
  int vehicle_deceleration_count_ = 0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_