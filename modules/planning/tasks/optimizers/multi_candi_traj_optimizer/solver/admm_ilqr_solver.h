/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ADMM_ILQR_SOLVER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ADMM_ILQR_SOLVER_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/bicycle_model.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/cost_function.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "common/frame/frame.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace planning {

class AdmmIlqrSolver {
public:
    AdmmIlqrSolver() = default;
    ~AdmmIlqrSolver() = default;

    void Init(const std::shared_ptr<PlanningInternal>& internal,
              const MultiCandiTrajOptimizerConfig& config);

    // 本候选对应的 EUDM 决策，Solve 前设置，转给约束层；nullptr 表示无 EUDM 输出
    void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
      constraints_.SetEudmDecision(scenario, allow_cross_lane);
    }

    // 持续向自车横移的车辆，转给约束层
    void SetClosingVehicles(const ClosingVehicles* closing) {
      constraints_.SetClosingVehicles(closing);
    }

    // 持续向各参考线横移的车辆，转给约束层
    void SetApproachingVehicles(const ApproachingVehicles* approaching) {
      constraints_.SetApproachingVehicles(approaching);
    }

    // 各障碍物连续出现的帧数，转给约束层
    void SetTrackAges(const TrackAges* ages) { constraints_.SetTrackAges(ages); }

    // 上一帧守位超过的慢车，转给约束层；slow_overtakers 返回本次判定的
    void SetSlowOvertakers(const SlowOvertakers* prev) {
      constraints_.SetSlowOvertakers(prev);
    }
    const std::vector<std::string>& slow_overtakers() const {
      return constraints_.slow_overtakers();
    }

    // 帧间一致性开关；used_consistency 表示本次求解实际启用
    void set_use_consistency(bool use) { use_consistency_ = use; }
    bool used_consistency() const { return !prev_path_.empty(); }

    bool Solve(const State& x0, const Control& u_prev_init,
               const std::vector<Control>& U_init,
               const std::vector<State>& reference, Frame* const frame,
               std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               std::vector<State>* const opt_X,
               std::vector<Control>* const opt_U);

    double GetFinalCost() const;

    // 送出口检查的轨迹，被拒也保留，供全部候选被拒时选制动最强的输出；求解中途
    // 失败时返回 false。
    bool GetCheckedTrajectory(std::vector<State>* const X,
                              std::vector<Control>* const U) const {
      if (!checked_) {
        return false;
      }
      *X = X_;
      *U = U_;
      return true;
    }

    // 获取约束边界数据，用于可视化
    std::vector<ConstraintProjection::StepBoundInfo> GetStepBounds() const {
      return constraints_.GetStepBounds();
    }

    // 获取障碍物边界数据，用于可视化
    std::vector<ConstraintProjection::ObstacleBoundInfo> GetObstacleBounds() const {
      return constraints_.GetObstacleBounds();
    }

private:
    // Core iLQR methods
    bool BackwardPass();
    
    bool ForwardPass();
    
    // ADMM specific methods.
    // X_hat/U_hat are the over-relaxed primal iterates:
    //   X_hat = alpha_or * X + (1 - alpha_or) * z_x_old
    //   U_hat = alpha_or * U + (1 - alpha_or) * z_u_old
    // Both projection (z-update) and multiplier (lambda-update) use X_hat/U_hat
    // instead of X_/U_. With alpha_or = 1.0 this reduces to standard ADMM.
  void UpdateMultipliers(const std::vector<State>& X_hat,
                           const std::vector<Control>& U_hat);

    bool UpdateProjection(const std::vector<State>& X_hat,
                          const std::vector<Control>& U_hat);

    // 第 k 步控制的上下限，只读 U[k-1]，v 为该步起点车速；前推限幅与反推共用
    void StepBounds(int k, const std::vector<Control>& U, double v,
                    Control* const lo, Control* const hi) const;

    // 前推时按 StepBounds 限幅第 k 步控制
    Control ClampStep(int k, Control u, const std::vector<Control>& U,
                      double v) const;

    void ScheduleWeights(
        double v, std::shared_ptr<ReferenceLineInfo> const reference_line_info);

    // 横穿目标让行，不进 ADMM：EUDM 种子无碰撞则直接采用，否则沿种子路径以刚好
    // 停在目标前的最小减速度刹停，最大减速度也停不住时按最大减速度。
    void SolveCrossingYield(const State& x0, const std::vector<Control>& U_init,
                            const std::string& lane_id);

    // 沿种子路径刹停，减速度按 jerk 限制增至 decel，结果写入 X_/U_
    void BrakeAlongSeed(const State& x0, const std::vector<Control>& U_seed,
                        double decel);

    // 种子整形后重做热启动：朝新种子前方 2 s 处的点转向前推，加速度沿用原控制
    // （原控制前推会回到原种子，iLQR 难以拉回）。
    void RolloutTowardReference(const std::vector<Control>& U_seed);

    // 帧间一致性：取上一帧发布轨迹起点之后的部分；功能关闭、重规划或起点偏离
    // 过远时留空。
    void PreparePrevPath(Frame* const frame, const State& x0);

    // 将 X_ 在 consistency_time 内各步投影到上一帧轨迹，每轮 iLQR 线性化前重算
    void UpdateAnchors();

    LateralAnchor AnchorAt(int k) const {
      return anchors_.empty() ? LateralAnchor() : anchors_[k];
    }

   private:
    std::shared_ptr<PlanningInternal> internal_;
    MultiCandiTrajOptimizerConfig config_;


    BicycleModel dynamics_;
    CostFunction cost_func_;
    ConstraintProjection constraints_;

    // Horizon length
    int horizon_;

    // Current Trajectories
    std::vector<State> X_;
    std::vector<Control> U_;
    // X_/U_ 已限幅、重新前推并送出口检查
    bool checked_ = false;

    // Reference Trajectory
    std::vector<State> X_ref_;

    // Pre-allocated Memory (Workspace) for iLQR
    std::vector<MatrixA> A_vec_;
    std::vector<MatrixB> B_vec_;
    std::vector<MatrixK> K_vec_;   // Feedback gains, K
    std::vector<VectorD> d_vec_;   // Feedforward terms, k
    
    // Derivatives Storage
    std::vector<GradientX> lx_;
    std::vector<GradientU> lu_;
    std::vector<HessianXX> lxx_;
    std::vector<HessianUU> luu_;
    std::vector<HessianUX> lux_;

    // ADMM Variables
    AdmmData admm_data_;

    // Previous-step control for U[0] continuity (acc, steer from
    // planning_start_point). Used in delta_u (control-rate) cost so that the
    // first step is not pulled toward zero.
    Control u_prev_init_ = Control::Zero();

    bool use_consistency_ = true;
    // 上一帧发布轨迹（当前车体系），从起点所在线段开始
    std::vector<pnc::Vec2d> prev_path_;
    std::vector<double> prev_kappa_;
    std::vector<LateralAnchor> anchors_;  // 空表示不做帧间一致性

    double current_cost_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ADMM_ILQR_SOLVER_H_