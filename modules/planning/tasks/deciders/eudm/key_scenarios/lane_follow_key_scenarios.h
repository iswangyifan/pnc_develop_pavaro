/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_
#define PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_

#include <array>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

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

  // 对逐帧 argmin 出的最近车道做跨帧非对称迟滞锁定，避免跨线车在两条车道间来回跳。
  std::string LatchTargetLane(
      const std::string& obs_id,
      const std::string& argmin_lane_id,
      const std::unordered_map<std::string, double>& cand_l);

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

  // Recent (measurement time, speed) samples per obstacle id, perception
  // glitches left out. Only obstacles in filtered_obstcles_ are kept.
  struct ObstacleAccEstimator {
    std::deque<std::pair<double, double>> samples;
    // Consecutive speeds off the fitted line on one side: time, speed, residual
    std::vector<std::array<double, 3>> outliers;
    double last_acc = 0.0;  // previous fitted value (clamped)
    bool has_acc = false;
  };

  // 0.8 s window; fit once 3 samples span 0.3 s, constant speed before that
  // (a new track's perceived acceleration is too noisy to use)
  static constexpr double kAccWindow = 0.8;
  static constexpr double kAccMinSpan = 0.3;
  // A speed this far off the fitted line is a perception glitch; this many in
  // a row on one side is a real level change
  static constexpr double kAccOutlierSpeed = 0.8;
  static constexpr int kAccOutlierConfirm = 3;
  // Below this speed the magnitude makes speed noise all positive, so a
  // positive fitted acceleration is unreliable.
  static constexpr double kAccStaticSpeed = 1.0;

  static double FitSlope(const std::deque<std::pair<double, double>>& samples,
                         double* mean_t = nullptr, double* mean_v = nullptr);
  // Speed expected at time t from the samples so far
  static double ExpectedSpeed(const ObstacleAccEstimator& est, double t);
  std::unordered_map<std::string, ObstacleAccEstimator>
      obstacle_acc_estimators_;
  // Pre-computed estimated acceleration per filtered obstacle, refreshed once
  // per frame at the end of FilterObstacles.  ConstructKeyObstacle only reads
  // it, so the estimator state is not corrupted by multiple constructions of
  // the same obstacle (one per scenario).
  std::unordered_map<std::string, double> estimated_obstacle_acc_;

  // 每个障碍锁定的目标车道，随 filtered_obstcles_ 一起清理。跨线车到两条参考线几乎等距，
  // 逐帧 argmin 会来回翻，靠 LatchTargetLane 的非对称阈值抑制。
  struct TargetLaneLatch {
    std::string lane_id;   // lane currently in effect
    std::string left_lane;  // lane abandoned when lane_id was entered
  };
  std::unordered_map<std::string, TargetLaneLatch> target_lane_latches_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_LANE_FOLLOW_KEY_SCENARIOS_H_