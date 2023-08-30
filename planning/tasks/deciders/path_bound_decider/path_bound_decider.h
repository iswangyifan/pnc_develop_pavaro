/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_
#include <string>

#include "planning/tasks/task.h"
#include "planning/common/path/path_boundary.h"

namespace deepway {
namespace planning {

class PathBoundDecider : public Task {
 public:
  PathBoundDecider(const pnc::TaskConfig& config, 
                   const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
               Frame* const frame) override;
 private:
  void InitPathBoundDecider(const Frame& frame, 
                            const ReferenceLineInfo& reference_line_info);

  void TrimPathBounds(
      const int path_blocked_idx,
      std::vector<std::tuple<double, double, double>>* const path_boundaries);
  void ADCBoundWithBuffer(const ReferenceLineInfo& reference_line_info, 
                          double* const adc_bound_left, double* const adc_bound_right);
  bool InitLaneBound(
      const ReferenceLineInfo& reference_line_info, 
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  bool InitObstacleBound(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound);

  bool GenerateLaneBound(
      const ReferenceLineInfo& reference_line_info, 
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  bool GenerateObstaclesBound(
      const ReferenceLineInfo& reference_line_info,
      const std::vector<std::tuple<double, double, double>>& lane_bound,
      std::vector<std::tuple<double, double, double>>* const obstacles_bound,
      std::string* const blocking_obstacle_id);

  bool GetBoundaryFromLanesAndADC(
      const ReferenceLineInfo& reference_line_info,
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  bool UpdateObstaclesBoundaryAndCenterLineWithBuffer(
      size_t idx, double left_bound, double right_bound,
      std::vector<std::tuple<double, double, double>>* const path_boundaries, 
      double* const center_line);

  bool GeneratePathBoundary(
      const std::vector<std::pair<double, double>>& lane_bound_pair,
      const std::vector<std::pair<double, double>>& obstacles_bound_pair,
      std::vector<std::pair<double, double>>* const path_bound_pair);

  bool UpdatePathBoundWithBuffer(
      size_t idx, double left_bound, double right_bound,
      std::vector<std::tuple<double, double, double>>* const lane_bound);

  double GetBufferBetweenADCCenterAndEdge();
  
  std::vector<std::tuple<int, double, double, double, std::string>>
  SortObstaclesForSweepLine(
      const IndexedList<std::string, Obstacle>& indexed_obstacles);
  
  void DrawDebugInfo(const PathBoundary& path_bound);
 private:
  double adc_frenet_s_ = 0.0;
  double adc_frenet_sd_ = 0.0;
  double adc_frenet_l_ = 0.0;
  double adc_frenet_ld_ = 0.0;
  double trailer_start_s_ = 0.0;
  double tractor_width_ = 0.0;
  double tractor_length_ = 0.0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_PATH_BOUND_DECIDER_PATH_BOUND_DECIDER_H_
