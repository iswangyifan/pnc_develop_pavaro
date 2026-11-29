/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_

#include <memory>

#include "tasks/task.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "common/obstacle/obstacle.h"
#include "common/trajectory/discretized_trajectory.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace planning {

class TrajectoryEvaluator {
 public:
  TrajectoryEvaluator() = default;
  ~TrajectoryEvaluator() = default;

  void Init(const MultiCandiTrajOptimizerConfig& task_config);

  // Returns the index of the best trajectory. Returns -1 if no valid trajectory
  // found. prev_trajectory 是上一帧发布、已变换到本帧坐标的轨迹，可为空。
  // is_lane_cruise：车道巡航（PLATOON_AUTONOMOUS_FOLLOW_STAGE），关闭编队黏性项。
  int Evaluate(Frame* const frame,
               std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               const std::vector<const Obstacle*>& obstacles,
               const std::string& last_best_lane_id, double target_speed,
               const DiscretizedTrajectory* prev_trajectory,
               bool is_lane_cruise,
               std::vector<EvaluatorCandidate>* const candidates);

  static std::vector<double> LateralProfile(const ReferenceLine& ref_line,
                                            const std::vector<State>& states);

 private:
  // 领航车未变道且与自车同车道：此时车道中心线与领航车线差别很小，选择偏向跟随
  // 领航车。
  static bool FollowingLeaderInLane(Frame* frame);

  // 上一帧跟着领航车、本候选换到别的线时多付的门槛，条件见 FollowingLeaderInLane。
  // 车道巡航下不生效（返回 0）：LK 优先由 EUDM 决策传递，且该门槛会堵住"跟随变道
  // 完成后回到车道中心线候选"。
  static double LeaveLeaderCost(Frame* frame, const std::string& candi_lane_id,
                                const std::string& last_best_lane_id,
                                bool is_lane_cruise);

  // 领航车没在变道、自车起点在领航车路径上：自车正跟着领航车走
  static bool OnLeaderPath(Frame* frame,
                           const std::vector<EvaluatorCandidate>& candidates);

  // 候选既不是领航车线，也不在领航车所在车道
  static bool LeavesLeader(Frame* frame, const std::string& candi_lane_id);

  double EvaluateSingleTrajectory(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<const Obstacle*>& obstacles,
      const EudmScenario* scenario, const std::string& last_best_lane_id,
      double best_eudm_cost, double target_speed,
      const DiscretizedTrajectory* prev_trajectory, bool is_lane_cruise,
      EvaluatorCandidate* const candidate);

  // ref_line_info 是候选所在参考线，用来判哪些目标只算前一段预测，可为空。
  double ComputeSafetyCost(const std::vector<State>& states,
                           const std::vector<const Obstacle*>& obstacles,
                           const EudmScenario* scenario,
                           const ReferenceLineInfo* ref_line_info);

  double ComputeProgressCost(const std::vector<State>& states,
                             double target_speed);

  double ComputeComfortCost(const std::vector<Control>& controls);

  static bool HasValidLaneOrder(const ReferenceLine& ref_line);

  double ComputeConsistencyCost(Frame* const frame,
                                const std::string& candi_lane_id,
                                const std::string& last_best_lane_id);

  // 相对上一帧发布轨迹的最大横向偏离（m），扣死区并封顶；作为切换门槛抑制来回
  // 切换，不阻止真正的变道和避让。
  static double ComputeLateralConsistencyCost(
      const std::vector<State>& states,
      const DiscretizedTrajectory* prev_trajectory);

  double ComputePlatoonFollowCost(Frame* const frame,
                                  const std::vector<State>& states,
                                  bool is_lane_cruise);

  double ComputeEudmPreferenceCost(double eudm_cost, double best_eudm_cost);

  double ComputeReferenceCost(
      Frame* const frame, const std::string& candi_lane_id,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  double ComputeTrajectoryDeviationCost(Frame* const frame,
                                        const std::string& candi_lane_id,
                                        const std::vector<double>& lateral);

    double ComputeIllegalLaneChangeCost(
      Frame* const frame, const std::string& candi_lane_id,
      std::shared_ptr<ReferenceLineInfo> const cur_reference_line_info);

  bool CheckCollision(const std::vector<State>& states,
                      const std::vector<const Obstacle*>& obstacles,
                      const EudmScenario* scenario);

  // ref_line 为空时退回按起点航向判朝后。
  bool CheckTrajectoryValid(const std::vector<State>& states,
                            const ReferenceLine* ref_line);

  // 按候选筛选：后方障碍物只有该候选拿得到 EUDM 推演时才保留。
  std::vector<const Obstacle*> FilterObstacles(
      Frame* const frame, const std::vector<const Obstacle*>& obstacles,
      const EudmScenario* scenario);

  // 该障碍物在 scenario 中的推演轨迹，覆盖不到远端截断点或为 OCC 时返回 nullptr。
  const EudmTrajectory* FindPrediction(const EudmScenario* scenario,
                                       const Obstacle* obs) const;

  // 与 obstacles 平行的推演数组，避免在时间循环里反复线性查找。
  std::vector<const EudmTrajectory*> ResolvePredictions(
      const std::vector<const Obstacle*>& obstacles,
      const EudmScenario* scenario) const;

  // 第 step 步的障碍物位姿：有 EUDM 推演就用推演位姿，否则回退原始预测。
  pnc::PathPoint ObstaclePointAt(const Obstacle* obs, const EudmTrajectory* traj,
                                 double eudm_t0, int step, double time) const;

  // 第 step 步的障碍物包围盒，位姿同 ObstaclePointAt。
  pnc::Box2d ObstacleBoxAt(const Obstacle* obs, const EudmTrajectory* traj,
                           double eudm_t0, int step, double time) const;

 private:
  MultiCandiTrajOptimizerConfig task_config_;
  EvaluateWeights weights_;
  pnc::TruckConfig truck_config_;

  double truck_length_ = 0.0;
  double truck_width_ = 0.0;
  double rear_axle_to_center_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_