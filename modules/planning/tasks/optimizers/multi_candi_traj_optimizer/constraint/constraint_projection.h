/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

#include <unordered_map>

namespace deepway {
namespace planning {

class ConstraintProjection {
 public:
  ConstraintProjection() = default;
  ~ConstraintProjection() = default;

  void Init(const std::shared_ptr<PlanningInternal>& internal,
            const MultiCandiTrajOptimizerConfig& config);

  // 本候选的 EUDM 决策，GenerateObstacleEllipsePlatoon 之前调用。scenario 非空时
  // 命中的障碍物改用 EUDM 推演的轨迹并放行后方目标；allow_cross_lane 为 false
  // 时自车参考点不得越出车道线。
  void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
    eudm_scenario_ = scenario;
    has_eudm_decision_ = scenario != nullptr;
    eudm_allow_cross_lane_ = allow_cross_lane;
  }

  bool GenerateObstacleEllipsePlatoon(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  // 建本候选的空间约束：每步的碰撞多边形，以及由它们和路沿导出的安全半平面。
  // 半平面在 ADMM 内不变，迭代中改绕行方向或线性化点会产生极限环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  void ClampControls(std::vector<Control>* const U) const;

  bool ProjectState(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_traj, const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  // X 相对碰撞多边形的最大穿透深度（米）
  double MaxPenetration(const std::vector<State>& X, bool geo = false) const;

  static constexpr double kMaxBodyOverlap = 0.02;

  // 上一次 z-update 中半平面交集为空的步数（左右两侧同时受限等真正的无解）。
  int infeasible_steps() const { return infeasible_steps_; }
  double worst_infeasibility() const { return worst_infeasibility_; }

 private:
  // 障碍物预测的有效末点
  int PredictionCapIndex() const {
    return std::min(static_cast<int>(horizon_ * 0.7), horizon_);
  }

  // 每步的 Minkowski 碰撞多边形，自车轮廓按 X_ref 的航向摆放。
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 障碍物的处理方式
  enum class PassDecision {
    kNoConflict,  // 参考轨迹与它时空上不冲突，本候选不约束它
    kEvadeLeft,
    kEvadeRight,
    kBlocked,     // 冲突但两侧都绕不过去，交给纵向半平面
  };

  // 按 direction（1 左绕 / -1 右绕 / 0 两侧均不可行，改为纵向跟车）在冲突窗口内产生安全半平面。
  void AppendObstacleHalfPlanes(const ObstacleEllipse& obs,
                                const std::vector<State>& X_ref,
                                double direction);

  // 某步半平面交集为空时，把障碍物那几条从"含舒适余量"退向"车身 + 硬间距"，
  // 退到可行为止。路沿不退：驶出道路比贴近车身更糟。
  void RelaxInfeasibleSteps(const std::vector<State>& X_ref);

  // 路沿左右两条半平面，在 X_ref[i] 的参考线投影点处线性化。
  void AppendRoadHalfPlanes(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 把 z_x 的 xy 分量投到每步半平面的交集上
  void ProjectXyHalfPlanes(AdmmData* const admm_data);

  HalfPlane ReachableHalfPlane(const Position& n, double b_full,
                               const Position& p_ref, int i,
                               double accel_limit) const {
    const double t = i * dt_;
    return {n, std::min(b_full, n.dot(p_ref) + 0.5 * accel_limit * t * t)};
  }

  void ProjectRoadBound(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      AdmmData* const admm_data);

  bool ProjectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref, const std::vector<Position>& X_targets,
      AdmmData* const admm_data);

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  void DetermineObstaclePassDirection(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ObstacleEllipse& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref);

  // 离 xy_point 最近的车道中心线参考线；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point) const;

  // 自车参考点在路内可用的横向区间 [min_l, max_l]，已扣掉车身半宽和硬间距。
  bool GetLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double* const min_l,
      double* const max_l) const;

  // 在 GetLateralBounds 之上，决策层没让变道时把参考点收进车道线以内：车身仍可
  // 压线避让，整车挪过去才算变道。绕行方向判据与路沿半平面共用它。
  bool GetMotionBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double* const min_l,
      double* const max_l) const;

  // 横向安全余量：30km/h 以下取 base，60km/h 以上 base + 0.4，中间线性插值。
  double SpeedDependentLatMargin(double ego_speed) const;

  // 前向安全余量：本质是跟车距离，理应随速度走。固定值在低速密集车流里比真实
  // 车距还大，多个碰撞多边形会同时罩住自车参考点，把半平面交集压空。30km/h 以
  // 上取配置值，静止时退到停车间距，中间线性插值。
  double SpeedDependentLonMargin(double ego_speed) const;

  // 该障碍物在 eudm_scenario_ 里的推演轨迹，没有则 nullptr。OCC 不读 prediction，
  // EUDM 也不推演它们，直接挡掉。
  const EudmTrajectory* FindEudmPrediction(const Obstacle* obs_ptr) const;

 private:
  std::shared_ptr<PlanningInternal> internal_;
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  int horizon_;
  double dt_;

  const EudmScenario* eudm_scenario_ = nullptr;
  // eudm_scenario_ 的时间原点，GenerateObstacleEllipsePlatoon 入口处解析。
  double eudm_t0_ = 0.0;
  // 单独记一份：eudm_scenario_ 会在时间原点解析失败时被置空，但决策仍然有效。
  bool has_eudm_decision_ = false;
  bool eudm_allow_cross_lane_ = true;
  // 自车在本候选参考线上的横向位置，BuildStepConstraints 入口处刷新。
  double ego_l_ = 0.0;

  std::vector<ObstacleEllipse> obstacle_ellipses_;
  std::unordered_map<std::string, PassDecision> pass_decisions_;

  // 每步的安全半平面 n·x >= b（障碍物 + 路沿）。BuildStepConstraints 建一次，
  // ADMM 迭代内只读。
  std::vector<std::vector<HalfPlane>> step_half_planes_;
  // 与 step_half_planes_ 一一对应的退让下界：障碍物条目是"车身 + 硬间距"的支撑
  // 值，路沿条目等于原值。只在 RelaxInfeasibleSteps 里用。
  std::vector<std::vector<double>> step_relaxed_b_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
