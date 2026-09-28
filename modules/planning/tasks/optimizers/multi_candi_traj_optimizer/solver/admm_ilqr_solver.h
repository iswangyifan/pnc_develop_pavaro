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

    bool Solve(const State& x0, const Control& u_prev_init,
               const std::vector<Control>& U_init,
               const std::vector<State>& reference, Frame* const frame,
               std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               std::vector<State>* const opt_X,
               std::vector<Control>* const opt_U);

    double GetFinalCost() const;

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

    // 前推时限幅第 k 步控制，U 是正在前推的控制序列（只读 U[k-1]），v 是这一步
    // 起点车速。
    Control ClampStep(int k, Control u, const std::vector<Control>& U,
                      double v) const;

    void ScheduleWeights(
        double v, std::shared_ptr<ReferenceLineInfo> const reference_line_info);

    // 横穿目标让行，不进 ADMM：EUDM 种子不撞就用它；否则沿种子路径，用刚好
    // 停在目标前面的最小减速度刹停，最大减速度也停不住就照样用最大的。
    void SolveCrossingYield(const State& x0, const std::vector<Control>& U_init,
                            const std::string& lane_id);

    // 沿种子路径以 decel 刹停，结果写进 X_/U_。
    void BrakeAlongSeed(const State& x0, const std::vector<Control>& U_seed,
                        double decel);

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

    double current_cost_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ADMM_ILQR_SOLVER_H_