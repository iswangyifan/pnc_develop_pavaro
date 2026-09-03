/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

namespace deepway {
namespace planning {

class ConstraintProjection {
 public:
  ConstraintProjection() = default;
  ~ConstraintProjection() = default;

  void Init(const std::shared_ptr<PlanningInternal>& internal,
            const MultiCandiTrajOptimizerConfig& config);

  // 本候选的 EUDM 决策，CollectObstacles 之前调用。命中的障碍物改用 EUDM 推演的
  // 轨迹并放行后方目标；allow_cross_lane 为 false 时参考点不得越出车道线。
  void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
    selector_.SetEudmScenario(scenario);
    has_eudm_decision_ = scenario != nullptr;
    eudm_allow_cross_lane_ = allow_cross_lane;
  }

  // 挑出本候选需要建约束的障碍物，并采样它们的逐步预测。
  bool CollectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 建本候选的空间约束：每步的碰撞多边形，以及由它们和路沿导出的安全半平面。
  // 半平面 ADMM 内不变——迭代中改绕行侧别或线性化点会产生极限环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  void ClampControls(std::vector<Control>* const U) const;

  bool ProjectState(const std::vector<State>& X_traj,
                    const std::vector<State>& X_ref,
                    AdmmData* const admm_data);

  // X 相对碰撞多边形的最大穿透深度（米）
  // 逐步剪枝是按 X_ref 判的，这里查的却是优化解 X_：对被剪掉的步补一次 O(1) 圆
  // 判据，够得着就把那一步的多边形补建出来，保证碰撞闸门不会因为剪枝而漏。
  double MaxPenetration(const std::vector<State>& X, bool geo = false);

  static constexpr double kMaxBodyOverlap = 0.02;

  // 上一次 z-update 中半平面交集为空的步数（左右两侧同时受限等真正的无解）。
  int infeasible_steps() const { return infeasible_steps_; }
  double worst_infeasibility() const { return worst_infeasibility_; }

 private:
  // 每步的 Minkowski 碰撞多边形，自车轮廓按 X_ref 的航向摆放。
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 障碍物的处理方式
  enum class PassDecision {
    kNoConflict,  // 参考轨迹与它时空上不冲突，本候选不约束它
    kEvadeLeft,
    kEvadeRight,
    kBlocked,     // 冲突但两侧都绕不过去，交给纵向半平面
  };

  // 按 direction（1 左绕 / -1 右绕 / 0 纵向跟车）在冲突窗口内产生安全半平面。
  void AppendObstacleHalfPlanes(const ConstraintObstacle& obs,
                                const std::vector<State>& X_ref,
                                double direction);

  // 某步交集为空时，把障碍物半平面从"含舒适余量"逐级退向"车身 + 硬间距"。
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

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  // 本候选怎么处理这个障碍物。读不到几何信息时返回 kBlocked，不能一条都不加。
  PassDecision DetermineObstaclePassDirection(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const;

  // 参考轨迹陷进 polys 最深的那一步，没有则 -1。累计侵入步数不足 min_steps 时
  // 同样返回 -1：短暂的擦碰横向躲不掉。i=0 是固定初始状态，不参与判定。
  int WorstConflictStep(const std::vector<ConvexCollisionPoly>& polys,
                        const std::vector<State>& X_ref, const int min_steps,
                        double* const worst_penetration,
                        const std::vector<char>* const skip = nullptr) const;

  // 离 xy_point 最近的车道中心线参考线；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point) const;

  // 横向可行区间：road 车身不出路，motion 再收进车道线，可让位给障碍物。
  struct LateralBounds {
    double road_min = 0.0;
    double road_max = 0.0;
    double motion_min = 0.0;
    double motion_max = 0.0;
  };

  // 一次解析出两组边界。step 用来把自车当前的压线量按时间收回。
  bool ComputeLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, int step, LateralBounds* const bounds) const;

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  int horizon_;
  double dt_;

  ObstacleSelector selector_;
  bool has_eudm_decision_ = false;
  bool eudm_allow_cross_lane_ = true;
  // 自车在本候选参考线上的横向位置，BuildStepConstraints 入口处刷新。
  double ego_l_ = 0.0;

  // 建一步的碰撞多边形。BuildCollisionPolygons 与 MaxPenetration 的惰性补建共用。
  void BuildPolyAt(ConstraintObstacle* const obs, int i,
                   const EgoFootprints& fp, std::vector<PolyPoint>* const body);

  std::vector<ConstraintObstacle> obstacles_;

  // BuildCollisionPolygons 留下的逐步自车轮廓与外接距离，供惰性补建复用。
  EgoFootprints ego_footprints_;
  EgoFootprints occ_footprints_;
  double ego_reach_ = 0.0;
  double occ_reach_ = 0.0;

  // 每步的安全半平面 n·x >= b。BuildStepConstraints 建一次，ADMM 内只读。
  std::vector<std::vector<HalfPlane>> step_half_planes_;
  // 与 step_half_planes_ 对应的退让下界：障碍物取车身 + 硬间距，路沿等于原值。
  std::vector<std::vector<double>> step_relaxed_b_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
