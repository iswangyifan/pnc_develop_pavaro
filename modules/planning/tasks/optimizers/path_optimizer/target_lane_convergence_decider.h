/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TARGET_LANE_CONVERGENCE_DECIDER_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TARGET_LANE_CONVERGENCE_DECIDER_H_

#include <string>

#include "common/math/lookup_table_1d.h"

namespace deepway {
namespace planning {

enum class TargetLaneConvergenceMode {
  NONE = 0,
  RAPID_CONVERGENCE_MODE = 1,
  GUIDED_CONVERGENCE_MODE = 2,
  DAMPED_CONVERGENCE_MODE = 3,
};

class TargetLaneConvergenceDecider {
 public:
  struct Input {
    std::string current_reference_line_id;
    bool has_stitching_frenet_l = false;
    double stitching_frenet_l = 0.0;
    double projected_l = 0.0;
    double theta_error = 0.0;
    double kappa = 0.0;
    double speed = 0.0;
  };

  struct Result {
    TargetLaneConvergenceMode mode = TargetLaneConvergenceMode::NONE;
    bool active = false;
    bool reference_line_switched = false;
    bool closing = false;
    bool curvature_direction_match = false;
    double lateral_offset = 0.0;
    double theta_error = 0.0;
    double kappa = 0.0;
    double lateral_speed = 0.0;
    double tlc = 0.0;
    double replan_scale_floor = 0.0;
    double l_convergence_rate = 0.0;
  };

  TargetLaneConvergenceDecider();

  Result Update(const Input& input);

 private:
  bool IsReferenceLineSwitched(
      const std::string& current_reference_line_id) const;
  bool IsRapidConvergence(const Result& result) const;
  bool IsGuidedConvergence(const Result& result) const;
  bool IsCurvatureDirectionMatched(double lateral_offset, double kappa) const;
  void FillCompensation(Result* result) const;
  void UpdateReferenceLineId(const std::string& current_reference_line_id);
  bool GetActiveRapidResult(Result* result) const;

  pnc::LookupTable1D rapid_replan_scale_floor_lut_;
  pnc::LookupTable1D rapid_l_convergence_rate_lut_;
  pnc::LookupTable1D guided_replan_scale_floor_lut_;
  pnc::LookupTable1D guided_l_convergence_rate_lut_;

  std::string last_reference_line_id_;
  bool has_last_reference_line_id_ = false;
  Result active_rapid_result_;
  double active_rapid_mode_end_time_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TARGET_LANE_CONVERGENCE_DECIDER_H_
