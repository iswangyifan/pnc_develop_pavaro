/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_
#define CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_

#include "common/truck_config/truck_config_provider.h"
#include "control/tasks/task.h"
#include "common/filter/first_order_lowpass_filter.h"

namespace deepway {
namespace control {
class WheelTorqueOptimizer : public Task {
 public:
  WheelTorqueOptimizer(const pnc::TaskConfig &config,
                       const std::shared_ptr<DependencyInjector> &injector);
  ~WheelTorqueOptimizer();
  bool Execute(const LocalView &local_view, ControlCommand *cmd) override;

  bool Init(const pnc::TaskConfig &config) override;
  void Reset() override;

  const std::string& Name() const override { return name_; } 

 private:
  void GetPathRemain(LongitudinalProcessInfo *process_info);


private:
  WheelTorqueOptimizerConfig control_config_;
  double wheel_rolling_radius_ = 0.0;
  double ts_ = 0.0;
  std::string name_;


  const planning::ADCTrajectory *trajectory_message_ = nullptr;
  double previous_acceleration_cmd_ = 0.0;
  double previous_wheel_torque_ = 0.0;

  pnc::FirstOrderLowPassFilter digital_filter_brake_;
  pnc::FirstOrderLowPassFilter digital_filter_acceleration_;
  pnc::FirstOrderLowPassFilter digital_filter_wheel_torque_;
  pnc::FirstOrderLowPassFilter digital_filter_pitch_angle_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_