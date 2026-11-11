/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_decider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_walls.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/step_walls.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

#include <limits>

namespace deepway {
namespace planning {

// 一个候选的约束：编排建墙（障碍物决策 ObstacleDecider、障碍物墙 ObstacleWalls、
// 道路 RoadCorridor），并做 ADMM 的 z 投影、不可行让步和种子整形。
class ConstraintProjection {
 public:
  using PenetrationCheck = ObstacleWalls::PenetrationCheck;
  using ObstacleBoundInfo = ObstacleWalls::ObstacleBoundInfo;
  using RoadCheck = RoadCorridor::RoadCheck;
  using StepBoundInfo = RoadCorridor::StepBoundInfo;

  ConstraintProjection() = default;
  ~ConstraintProjection() = default;

  void Init(const MultiCandiTrajOptimizerConfig& config);

  // 本候选的 EUDM 决策，CollectObstacles 之前调用。allow_cross_lane 为 false
  // 时参考点不得越出车道线。
  void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
    obstacle_walls_.SetEudmScenario(scenario);
    road_.SetEudmDecision(scenario != nullptr, allow_cross_lane);
  }

  // 持续向自车横移的车辆，BuildStepConstraints 前调用
  void SetClosingVehicles(const ClosingVehicles* closing) {
    decider_.SetClosingVehicles(closing);
  }

  // 持续向各参考线横移的车辆，BuildStepConstraints 前调用
  void SetApproachingVehicles(const ApproachingVehicles* approaching) {
    decider_.SetApproachingVehicles(approaching);
  }

  // 各障碍物连续出现的帧数，BuildStepConstraints 前调用
  void SetTrackAges(const TrackAges* ages) { decider_.SetTrackAges(ages); }

  // 上一帧判 kSlowOvertake 的障碍物，BuildStepConstraints 前调用
  void SetSlowOvertakers(const SlowOvertakers* prev) {
    decider_.SetSlowOvertakers(prev);
  }

  // 本次 BuildStepConstraints 判 kSlowOvertake 的障碍物
  const std::vector<std::string>& slow_overtakers() const {
    return slow_overtakers_;
  }

  // ApproachingVehicles 的键
  static std::string ApproachKey(const std::string& ref_id,
                                 const std::string& obs_id) {
    return ObstacleDecider::ApproachKey(ref_id, obs_id);
  }

  // 选出本候选需建约束的障碍物并采样逐步预测
  bool CollectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref) {
    return obstacle_walls_.CollectObstacles(frame, reference_line_info, X_ref);
  }

  // 建本候选的碰撞多边形及障碍物、路沿的墙。墙在 ADMM 内不变，迭代中改变绕行侧
  // 或线性化点会产生极限环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 按 X 的位姿重建硬边界墙：牵引车四角对真实边界折线逐点线性化，求解器前几轮
  // 按当前轨迹调用。
  void UpdateHardBoundaryPlanes(const std::vector<State>& X) {
    road_.UpdateHardBoundaryPlanes(X, &steps_);
  }

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  // 一步控制的上下限：幅值、a >= -v/dt 及相对上一步的转角速率；v 为该步起点车速
  void ControlBounds(const Control& u_prev, double v, Control* const lo,
                     Control* const hi) const;

  bool ProjectState(const std::vector<State>& X_traj,
                    const std::vector<State>& X_ref,
                    AdmmData* const admm_data);

  // X 对碰撞多边形（按 X_ref 航向缓存）的最大穿透（m），供诊断；被剪枝但 X 可能
  // 触及的步会补建多边形。
  double MaxPenetration(const std::vector<State>& X) {
    return obstacle_walls_.MaxPenetration(X);
  }

  // 将种子投影到挤压车墙内和硬边界内，速度不变、航向按新位置重算：种子偏离过远
  // 时 ADMM 拉不回来。BuildStepConstraints 后调用，无需整形时返回 false。
  bool ShapeReference(std::vector<State>* X_ref) const;

  // X 越过障碍物墙（含退让后）的最大量（m），用于判收敛：墙会封顶、退让，按含
  // 余量多边形量的穿透降不到 0。step_viol 非空时回传每步越界量。
  double MaxWallViolation(const std::vector<State>& X,
                          std::vector<double>* const step_viol = nullptr) const;

  // 出口验收：障碍物穿透，见 ObstacleWalls::PenetrationCheck
  PenetrationCheck CheckOutputPenetration(const std::vector<State>& X) const {
    return obstacle_walls_.CheckOutputPenetration(X, stop_ids_);
  }

  // 出口验收：横向边界越界，见 RoadCorridor::CheckRoadViolation
  RoadCheck CheckRoadViolation(const std::vector<State>& X,
                               bool exact_hard = false) const {
    return road_.CheckRoadViolation(X, exact_hard, steps_);
  }

  // 上一次 z-update 中墙的交集为空的步数。
  int infeasible_steps() const { return infeasible_steps_; }
  // 路宽不足车身、边界退化为一条线的步数
  int road_too_narrow_steps() const { return road_.road_too_narrow_steps(); }
  // 种子出界、边界从第几步起被停用；没停用返回 -1。
  int lane_dropped_step() const { return road_.lane_dropped_step(); }
  int road_dropped_step() const { return road_.road_dropped_step(); }
  // 取不到可信边界（如掉头时参考线与车道近乎正交）而没建约束的步数。
  int bound_missing_steps() const { return road_.bound_missing_steps(); }
  double worst_infeasibility() const { return worst_infeasibility_; }
  // 需停在其后方的目标（横穿、绕不过去），非空时求解器不进 ADMM
  const std::vector<std::string>& stop_ids() const { return stop_ids_; }
  // 加速度下限，即最大减速度（负值）。
  double acc_min() const { return u_min_(0); }
  // 刹车时减速度爬升的 jerk（负值，-inf 表示瞬间到位）。
  double brake_jerk() const { return brake_jerk_; }

  // 每步横向边界数据，用于可视化
  std::vector<StepBoundInfo> GetStepBounds() const {
    return road_.GetStepBounds();
  }

  // 障碍物边界数据，用于可视化
  std::vector<ObstacleBoundInfo> GetObstacleBounds() const {
    return obstacle_walls_.GetObstacleBounds();
  }

 private:
  // 某步交集为空时，把障碍物墙从"含舒适余量"逐级退向"车身 + 硬间距"。
  void RelaxInfeasibleSteps(const std::vector<State>& X_ref);

  // 把 z_x 的 xy 分量投到每步墙的交集上
  void ProjectXyHalfPlanes(AdmmData* const admm_data);

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  // 打满方向时的曲率
  double kappa_max_ = 0.0;
  double brake_jerk_ = -std::numeric_limits<double>::infinity();
  int horizon_;
  double dt_;

  ObstacleDecider decider_;
  ObstacleWalls obstacle_walls_;
  RoadCorridor road_;

  std::vector<std::string> stop_ids_;
  std::vector<std::string> slow_overtakers_;

  // 每步的墙。障碍物墙的退让下界取车身 + 硬间距，路沿和硬边界不退。
  std::vector<StepWalls> steps_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
