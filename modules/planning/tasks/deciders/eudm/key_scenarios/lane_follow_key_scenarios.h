/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_
#define PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_

#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <utility>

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

  // 领航车历史轨迹平滑曲率表：窗口均值 + dkappa 斜率限(0.001/m) + 幅值限(|k|<=0.03)。
  bool SmoothKappaLocal(const std::vector<pnc::PathPoint>& path_points,
                        std::vector<std::pair<double, double>>* const smooth_kappas);

  double CalMaxCentricAccelerationLimit(const double min_radius);

  // Least-squares fit of recent speeds against measurement time; the slope is
  // the longitudinal acceleration. Only called for filtered_obstcles_.
  double EstimateKeyObstacleAcc(const Obstacle* obstacle, double measure_time);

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

  // Recent (measurement time, de-jumped speed) samples per obstacle id. Only
  // obstacles in filtered_obstcles_ are kept.
  struct ObstacleAccEstimator {
    std::deque<std::pair<double, double>> samples;
    double first_time = 0.0;  // when estimation started, for warm-up
    double last_raw_v = 0.0;  // previous raw speed
    double last_acc = 0.0;    // previous fitted value (clamped)
    bool has_acc = false;
  };

  // 0.8 s window, at least 0.4 s span, and output only after 1 s of estimation:
  // a new track's speed has not converged, so use the perceived acceleration
  // during warm-up.
  static constexpr double kAccWindow = 0.8;
  static constexpr double kAccMinSpan = 0.4;
  static constexpr double kAccWarmUp = 1.0;
  // A change between consecutive speeds above this that also differs from the
  // expected change by as much is treated as a perception jump.
  static constexpr double kAccJumpSpeed = 0.8;
  // Below this speed the magnitude makes speed noise all positive, so a
  // positive fitted acceleration is unreliable.
  static constexpr double kAccStaticSpeed = 1.0;

  static double FitSlope(const std::deque<std::pair<double, double>>& samples);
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