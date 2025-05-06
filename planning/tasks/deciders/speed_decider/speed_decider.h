/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_

#include "common/cybernetics/continuous_system.h"
#include "common/math/polynomial_x_order.h"
#include "object_decision.pb.h"
#include "common/filter/mean_filter.h"
#include "common/obstacle/obstacle.h"
#include "common/speed/st_boundary.h"
#include "tasks/task.h"
#include "planning_task_config.pb.h"


namespace deepway {
namespace planning {

class SpeedDecider : public Task {
 public:
  SpeedDecider(const pnc::TaskConfig& config,
               const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;

 private:
  enum STLocation {
    ABOVE = 1,
    BELOW = 2,
    CROSS = 3,
  };
  STLocation GetSTLocation(
      const STBoundary& st_boundary,
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);

  bool MakeObjectsDecision(
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);
  
  STLocation GetSTLocation(const STBoundary& st_boundary,
                           const SpeedData* speed_data);
  
  bool MakeObjectsDecision(const SpeedData* speed_data);

  bool ResampleSpeedData(SpeedData* const speed_data);

  bool GenerateLonPolynomial(
      std::shared_ptr<pnc::PolynomialXOrder> final_poly_ptr);

  bool IsFollowTooClose(const Obstacle& obstacle);

  bool UpdateSpeedData(
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);
  
  bool FindTargetObstacle();

  double CalThwRatio(std::string obs_id);

  double GetObsTime(std::string obs_id);

  bool HasKmerge();

  double MinVelocity(const double t, const double init_v, const double init_a);

  bool OnLaneForwardSimulation(SpeedData* const speed_data);

  ObjectFollow GenerateObjectFollowDecision(const STBoundary& st_boundary) const;

  void UpdateObjectStopDecision(
      const STBoundary& st_boundary, ObjectDecisionType* stop_decision) const;

  ObjectOvertake GenerateObjectOvertakeDecision(const STBoundary& st_boundary) const;

  ObjectStop GenerateObjectStopDecision(const STBoundary& st_boundary, const Obstacle& obstacle) const;

  void DrawDebugInfo();

 private:
  SpeedDeciderConfig speed_decider_config_;
  double left_lateral_buffer_ = 1.8;
  double right_lateral_buffer_ = 1.8;

  Obstacle* target_obstacle_ = nullptr;
  bool has_stop_obstacle_ = false;
  Obstacle* stop_obstacle_ = nullptr;

  bool is_simulation_completed_ = false;

  std::string pre_obs_id_ = "";
  double obs_start_time_ = 0.0;

  std::shared_ptr<pnc::SystemModel> longitudinal_dynamics_model_;

  pnc::MeanFilter s_obs_mean_filter_ = pnc::MeanFilter(10);
  pnc::MeanFilter v_obs_mean_filter_ = pnc::MeanFilter(10);
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
