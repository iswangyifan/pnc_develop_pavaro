/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_
#define PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_

#include <unordered_map>
#include <unordered_set>

#include "common/filter/mean_filter.h"
#include "tasks/deciders/eudm/key_scenarios/key_scenarios.h"

namespace deepway {
namespace planning {

class LaneFollowKeyScenarios : public KeyScenarios {
 public:
  enum Direction {
    NONE,
    LEFT,
    RIGHT
  };

 public:
  LaneFollowKeyScenarios(
    const KeyScenariosConfig& config,
    const std::shared_ptr<PlanningInternal>& internal);

  bool Generate(Frame* const frame) override;

 private:
  void CalculateAreaScope(Frame* const frame);

  void FilterObstacles(Frame* const frame);

  void FilterObstaclesBackofEgo(Frame* const frame);

  void FilterObstaclesBackofEgoOnLane(
      const std::string& lane_id);

  void FilterObstaclesBackofEgoOnNoLane(
      const std::string& lane_id,
      const Direction& direction);

  bool IsOnAttentionLanes(
      const Obstacle* obstacle,
      const std::vector<ProjectInfo>& project_infos,
      const std::unordered_set<std::string>& attention_lane_ids,
      Frame* const frame);

  bool IsObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos);

  bool PositionObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos,
    double* const s);

  bool PickEgoPolicy(
      Frame* const frame,
      std::tuple<bool, bool, bool, bool>* const ego_policy);

  bool GetLaneKeepScenarios(Frame* const frame);

  bool GetLaneChangeLeftScenarios(Frame* const frame);

  bool GetLaneChangeRightScenarios(Frame* const frame);

  bool IsAttentionONLeftLeftLane(
      Frame* const frame,
      const Obstacle* const obstacle);

  bool IsAttentionONRightRightLane(
      Frame* const frame,
      const Obstacle* const obstacle);

  bool IsAttentionONNoLane(
      Frame* const frame,
      const Obstacle* const obstacle);

  KeyObstacle ConstructKeyObstacle(
      Frame* const frame,
      const Obstacle* const obstacle);

  std::string ObstacleTargetLaneID(
      Frame* const frame,
      const Obstacle* const obstacle);

  void CalculateDesiredSpeed(Frame* const frame);

  double CalMaxCentricAccelerationLimit(const double min_radius);

  // Estimate the current longitudinal acceleration of a key obstacle by
  // velocity difference over consecutive frames, smoothed with a mean filter
  // (ported from SpeedDecider::GetTargetObstacleAcc).  Only called for
  // obstacles that are in filtered_obstcles_.
  double EstimateKeyObstacleAcc(const Obstacle* obstacle, double frame_time);

  bool IsAttentionONRightLane(Frame* const frame,
        const Obstacle* const obstacle);

  bool IsAttentionONLeftLane(Frame* const frame,
        const Obstacle* const obstacle);

  bool GetPlatoonFollowScenarios(Frame* const frame);

  bool GetPlatoonFollowScenariosByLeaderRefLine(Frame* const frame, int mode);


 private:
  double s_front_;
  double s_back_;
  double ego_back_edge_to_center_;
  std::unordered_map<std::string, double> ego_s_on_lanes_;
  std::unordered_set<std::string> filtered_lane_ids_;
  std::unordered_map<std::string, const Obstacle*> filtered_obstcles_;
  std::unordered_map<std::string, double> desired_speed_;

  // Per-obstacle acceleration estimator state (velocity-diff + mean filter),
  // keyed by obstacle id.  Only maintained for obstacles in filtered_obstcles_.
  struct ObstacleAccEstimator {
    std::string pre_obs_id_ = "";
    double pre_obs_v_ = 0.0;
    double pre_time_ = 0.0;
    pnc::MeanFilter acc_mean_filter_ = pnc::MeanFilter(5);
  };
  std::unordered_map<std::string, ObstacleAccEstimator>
      obstacle_acc_estimators_;
  // Pre-computed estimated acceleration per filtered obstacle, refreshed once
  // per frame at the end of FilterObstacles.  ConstructKeyObstacle only reads
  // it, so the estimator state is not corrupted by multiple constructions of
  // the same obstacle (one per scenario).
  std::unordered_map<std::string, double> estimated_obstacle_acc_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_