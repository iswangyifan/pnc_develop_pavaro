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

    // 本候选对应的 EUDM 决策，Solve 前调用，直接转给约束层；scenario 为 nullptr
    // 表示无 EUDM 输出。求解器本身不解释这份数据。
    void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
      constraints_.SetEudmDecision(scenario, allow_cross_lane);
    }

    // 持续往自车这边横移的车，Solve 前调用，转给约束层。
    void SetClosingVehicles(const ClosingVehicles* closing) {
      constraints_.SetClosingVehicles(closing);
    }

    // 持续往各参考线横移的车，Solve 前调用，转给约束层。
    void SetApproachingVehicles(const ApproachingVehicles* approaching) {
      constraints_.SetApproachingVehicles(approaching);
    }

    // 帧间一致性开关，Solve 前设。used_consistency 表示这次求解真的用上了。
    void set_use_consistency(bool use) { use_consistency_ = use; }
    bool used_consistency() const { return !prev_path_.empty(); }

    bool Solve(const State& x0, const Control& u_prev_init,
               const std::vector<Control>& U_init,
               const std::vector<State>& reference, Frame* const frame,
               std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               std::vector<State>* const opt_X,
               std::vector<Control>* const opt_U);

    double GetFinalCost() const;

    // 走到出口检查的那条轨迹，被拒也留着，候选全被拒时挑刹得最狠的输出。求解
    // 中途失败、没前推出完整轨迹时返回 false。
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

    // 第 k 步控制的上下限，U 只读 U[k-1]，v 是这一步起点车速。前推限幅和反推
    // 共用，两边对约束的认识一致。
    void StepBounds(int k, const std::vector<Control>& U, double v,
                    Control* const lo, Control* const hi) const;

    // 前推时按 StepBounds 限幅第 k 步控制，U 是正在前推的控制序列。
    Control ClampStep(int k, Control u, const std::vector<Control>& U,
                      double v) const;

    void ScheduleWeights(
        double v, std::shared_ptr<ReferenceLineInfo> const reference_line_info);

    // 横穿目标让行，不进 ADMM：EUDM 种子不撞就用它；否则沿种子路径，用刚好
    // 停在目标前面的最小减速度刹停，最大减速度也停不住就照样用最大的。
    void SolveCrossingYield(const State& x0, const std::vector<Control>& U_init,
                            const std::string& lane_id);

    // 沿种子路径刹停，减速度按 jerk 爬到 decel，结果写进 X_/U_。
    void BrakeAlongSeed(const State& x0, const std::vector<Control>& U_seed,
                        double decel);

    // 种子被挪过后重做热启动：朝新种子前方 2s 的点打方向前推，加速度沿用
    // 原控制。原控制前推会回到原种子上，iLQR 从那里拉不回来。
    void RolloutTowardReference(const std::vector<Control>& U_seed);

    // 帧间一致性：取上一帧发布轨迹从起点往后的部分。功能关闭、重规划、起点
    // 离它太远时留空，这一项就不起作用。
    void PreparePrevPath(Frame* const frame, const State& x0);

    // 把当前 X_ 在 consistency_time 内的每一步投到上一帧轨迹上。投影随 X_
    // 变，每轮 iLQR 线性化前重算。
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