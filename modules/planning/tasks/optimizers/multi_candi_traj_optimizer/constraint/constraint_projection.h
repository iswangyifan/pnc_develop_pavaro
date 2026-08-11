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

  // 本候选对应的 EUDM 推演。非空时，命中的障碍物用 EUDM 的交互感知轨迹替代
  // Obstacle 自带的原始预测，同时放行后方障碍物。GenerateObstacleEllipsePlatoon
  // 之前调用。
  void SetEudmScenario(const EudmScenario* scenario) {
    eudm_scenario_ = scenario;
  }

  bool GenerateObstacleEllipsePlatoon(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  // 建立本候选的全部空间约束：每步的 Minkowski 碰撞多边形，以及由它们和路沿
  // 导出的安全半平面。GenerateObstacleEllipsePlatoon 之后、ADMM 之前调用一次。
  //
  // 半平面在整个 ADMM 内保持不变——绕行方向和线性化点若在迭代中变动，凸子问题
  // 每轮都不一样，会产生极限环。要更新只能放到外层 SCP 循环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  bool ProjectState(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_traj, const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  // X 相对碰撞多边形的最大穿透深度（米），0 表示全程无碰撞。多边形已含安全
  // 余量，所以穿透 > 0 不等于真撞上。
  double MaxPenetration(const std::vector<State>& X) const;

  // 上一次 z-update 中半平面交集为空的步数（左右夹死等真正的无解）。
  int infeasible_steps() const { return infeasible_steps_; }
  double worst_infeasibility() const { return worst_infeasibility_; }

  // 逐障碍物打印 X 的穿透步数 / 首个穿透步 / 最深穿透，用于对比 X_ref 与 X_out。
  void DebugPenetration(const std::vector<State>& X, const char* tag) const;

 private:
  // Per-step Minkowski collision polygons for every obstacle in
  // obstacle_ellipses_, using X_ref headings to orient the ego footprint.
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 障碍物 obs 按 direction（1 左绕 / -1 右绕 / 0 两侧夹死改为跟在后面）在冲突
  // 窗口内产生的安全半平面，追加进 step_half_planes_。
  void AppendObstacleHalfPlanes(const ObstacleEllipse& obs,
                                const std::vector<State>& X_ref,
                                double direction);

  // 路沿左右两条半平面，在 X_ref[i] 的参考线投影点处线性化。
  void AppendRoadHalfPlanes(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 把 z_x 的 xy 分量投到每步半平面的交集上。障碍物与路沿在同一个交集里解，
  // 不再是"先推出障碍物、再被路沿钳回去"两次串行覆盖。
  void ProjectXyHalfPlanes(AdmmData* const admm_data);

  // 半平面 n·x >= b_full，但 b 不超过 X_ref[i] 在该步的动力学可达范围。
  //
  // 自车不能横向瞬移：第 i 步相对 X_ref 最多偏出 0.5*a*t^2。照搬 b_full 会让 z
  // 提出 x 永远追不上的目标，残差降不下去、λ 线性增长、ADMM 必然跑满迭代，而
  // 这与投影本身对不对无关。约束因此在 ~0.7s 内平滑生效，之后不再是限制。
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
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref,
      double truck_width_half);

  // 离 xy_point 最近的车道中心线参考线；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point) const;

  // 参考线 xy_point 处自车参考点可用的横向区间 [min_l, max_l]。绕行方向可行性
  // 判据与 ProjectRoadBound 的钳制必须共用它，否则两者口径不一致。
  bool GetLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double* const min_l,
      double* const max_l) const;

  // Speed-dependent lateral safety margin: base below 30 km/h, base + 0.4 above
  // 60 km/h, linearly interpolated in between (continuous at both breakpoints).
  double SpeedDependentLatMargin(double ego_speed) const;

  // 该障碍物在 eudm_scenario_ 中的推演轨迹，没有则 nullptr。OCC 障碍物走世界系
  // 固定多边形、不读 prediction，EUDM 也不推演它们，这里直接挡掉。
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

  std::vector<ObstacleEllipse> obstacle_ellipses_;
  // Persistent state for topological decisions (1: Left, -1： Right, 0: 两侧
  // 都绕不过去，改为纵向"跟在后面"）。
  std::unordered_map<std::string, double> target_directions_;

  // 每步的安全半平面 n·x >= b（障碍物 + 路沿）。BuildStepConstraints 建一次，
  // ADMM 迭代内只读。
  std::vector<std::vector<HalfPlane>> step_half_planes_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;

  int CountPenetration(const std::vector<State>& X, double* max_depth) const;

  // GetLateralBounds 取到的路宽来源，供绕行方向决策的日志定位口径问题。
  mutable bool dbg_bound_from_lane_ = false;
  mutable double dbg_bound_left_w_ = 0.0;
  mutable double dbg_bound_right_w_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
