/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_

#include "tasks/task.h"
#include "tasks/optimizers/path_optimizer/truck_model_optimizer.h"
#include "tasks/optimizers/path_optimizer/mass_point_model_optimizer.h"
#include "tasks/optimizers/path_optimizer/truck_model_optimizer_osqp.h"
#include "tasks/optimizers/path_optimizer/target_lane_convergence_decider.h"

namespace deepway {
namespace planning {

class PathOptimizer : public Task {
 public:
  PathOptimizer(const pnc::TaskConfig& config, 
                const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
               Frame* const frame) override;

 private:
  bool OptimizeMultiThread();
  bool OptimizeSequence();
  void ConfigurePassThroughTarget(
      const PathBoundary& path_boundary,
      TruckModelOptimizer* const optimizer) const;
  void WriteOcpDebugSnapshot(pnc::Debug* debug_info) const;
  void DrawSLDebugInfo();
  void DrawCartesianDebugInfo();
  void LogPlannedPath();
  void CreateLogFile(std::fstream& log_file, std::string name);
  void LogInfoToFile();
  bool LookupOptimizerWights(const double speed, PathOptimizerWeights* const weights);
  void UpdateReferenceLineSwitchProtection(
      const pnc::PathPoint& planning_start_point,
      const ReferenceLine& reference_line,
      const double ego_speed);
  bool IsReferenceLineSwitchProtectionActive();
  void UpdateLaneCruiseToLeadFollowSwitchProtection(
      const pnc::FrenetFramePoint& current_init_frenet_point,
      const std::string& current_reference_line_id,
      const bool is_allowed_platoon_follow_stage,
      const bool is_lane_change_prepare_or_change,
      const double ego_speed);
  bool AreSwitchReferenceLinesGeometricallySimilar(
      const ReferenceLine& previous, const ReferenceLine& current) const;
  PathOptimizerWeights InterpolateWeights(
      const PathOptimizerWeightsScheduler& ws_0,
      const PathOptimizerWeightsScheduler& ws_1, 
      const double v);

  pnc::FrenetFramePoint CalculateInitFrenetPoint(
      const pnc::PathPoint& planning_start_point,
      const ReferenceLine& reference_line) const;

  bool QueryStitchingFrenetL(const ReferenceLine& reference_line,
                             double* l) const;

 private:
  TruckModelOptimizer truck_model_optimizer_;
  // MassPointModelOptimizer truck_model_optimizer_;
  std::vector<TruckModelOptimizer> 
      truck_model_optimizers_{TruckModelOptimizer(), TruckModelOptimizer()};

  // std::vector<TruckModelOptimizerOSQP> 
  //     truck_model_optimizers_{TruckModelOptimizerOSQP(), TruckModelOptimizerOSQP()};
  std::vector<std::pair<double, double>> smooth_kappas_;
  std::vector<double> target_l_;
  TruckModelOptimizer::OcpDebugSnapshot ocp_debug_snapshot_;
  bool switch_protection_active_{false};
  double switch_protection_end_time_{0.0};
  double debug_switch_line_cross_time_{0.0};
  bool lane_cruise_to_lead_follow_switch_protection_active_{false};
  double lane_cruise_to_lead_follow_switch_protection_end_time_{0.0};
  bool stitching_frenet_l_hit_{false};
  bool similar_reference_line_switch_active_{false};
  double similar_reference_line_switch_end_time_{0.0};
  TargetLaneConvergenceDecider target_lane_convergence_decider_;
  TargetLaneConvergenceDecider::Result target_lane_convergence_result_;
  std::string last_reference_line_id_;
  pnc::FrenetFramePoint last_init_frenet_point_;
  bool has_last_init_frenet_point_{false};
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_
