/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LOCP_CONTROLLER_H_
#define SAFETY_LOCP_CONTROLLER_H_

#include "common/cascade_pid.h"
#include "common/local_view.h"
#include "common/locp_state_machine.h"
#include "common/trajectory_planner.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class LocpController {
 public:
  LocpController() = default;
  ~LocpController() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

  pnc::SafetyOutput::RiskLevel ComputeRisk();

  void GenerateTrajectory();

  void Reset();

 private:
  SafetyConfig config_;
  LocalView local_view_;

  LocpInput input_;
  LocpOutput output_;
  LocpStateMachine state_machine_;
  deepway::safety::LocpState last_state_ = deepway::safety::LocpState::OFF;

  int intervention_direction_ = 0;

  TrajectoryPlanner quintic_polynomial_planner_;

  CascadePid cascade_pid_;

  // // 边界
  // BoundaryInfo GetBoundary();
  // // 轨迹
  // QuinticCoeff traj_coeff_;
  // float traj_duration_;
  // float target_offset_;
  // bool has_boundary_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LOCP_CONTROLLER_H_
