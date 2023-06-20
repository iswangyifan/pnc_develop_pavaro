/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_
#define CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_

#include "control/tasks/task.h"

#include "common/math/interpolation_1d.h"
#include "common/math/math_utils.h"

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/filter/first_order_lowpass_filter.h"
#include "control/common/leadlag_controller.h"

namespace deepway {
namespace control {
class SteerAngleOptimizer : public Task {
 public:
  SteerAngleOptimizer(const pnc::TaskConfig& config,
                      const std::shared_ptr<DependencyInjector> &injector);
  ~SteerAngleOptimizer();
  bool Execute(const LocalView &local_view, ControlCommand *cmd) override;

  bool Init(const pnc::TaskConfig &config) override;
  void Reset() override;
  const std::string& Name() const override { return name_; }

private: 
  bool LoadSteerLimitTable();

 private:
  std::string name_;
  double ts_;
  SteerAngleOptimizerConfig control_config_;

  double steer_ratio_;
  double steer_single_direction_max_degree_;
  double max_steer_degree_;
  double max_steer_rate_;
  pnc::TruckConfig truck_param_;
  const pnc::Chassis* chassis_ = nullptr;

  pnc::FirstOrderLowPassFilter digital_filter_steer_angle_;
  std::unique_ptr<pnc::Interpolation1D>  steer_angle_limit_table_;
  
  LeadlagController leadlag_controller_;

  double pre_steering_angle_ = 0.0;




};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_