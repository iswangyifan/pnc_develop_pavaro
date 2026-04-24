/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_LON_CONTROLLER_H_
#define CONTROL_TASKS_LON_CONTROLLER_H_

#include "Eigen/Core"
#include "common/dependency_injector.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/mpc_simple_solver.h"
#include "common/mpc_sl_solver.h"
#include "common/mpc_solver.h"
#include "common/pid_controller.h"
#include "common/trajectory_analyzer.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task.h"

namespace deepway {
namespace control {

class LonController : public Task {
 public:
  LonController(const pnc::TaskConfig& config,
                 const std::shared_ptr<DependencyInjector>& injector);
  ~LonController();

  bool Init(const pnc::TaskConfig& config) override;

  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  void Reset() override;

 private:
  bool ComputeControlCommand(const LocalView& local_view,
                             ControlCommand* const cmd);
  
  void ComputeLongitudinalErrors(MpcSlDebug* const debug);

 private:
  LonControllerConfig config_;
  TrajectoryAnalyzer trajectory_analyzer_;
  pnc::TrajectoryPoint matched_position_point_;
  pnc::TrajectoryPoint matched_point_;
  pnc::TrajectoryPoint preview_point_;

  pnc::SecondOrderLowPassFilter digital_filter_station_error_;
  pnc::SecondOrderLowPassFilter digital_filter_speed_error_;
  pnc::SecondOrderLowPassFilter digital_filter_acc_vehicle_x_;

  PIDController station_pid_controller_;
  PIDController speed_pid_controller_;

  double pre_station_error_ = 0.0;
  double speed_offset_ = 0.0;
  double acc_vehicle_x_ = 0.0;
  double pre_acceleration_feedforward_ = 0.0;

  double a_station_blend_weight_ = 0.0;
  double a_speed_blend_weight_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_LON_CONTROLLER_H_