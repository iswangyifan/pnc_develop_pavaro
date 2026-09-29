/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COST_FUNCTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COST_FUNCTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class CostFunction {
 public:
  CostFunction() = default;
  ~CostFunction() = default;

  void Init(const TrajectoryWeights& weights);

  // anchors 为空表示不做帧间一致性，否则 size == horizon + 1。
  bool ComputeTotalCost(const std::vector<State>& X,
                          const std::vector<State>& X_ref,
                          const std::vector<Control>& U,
                          const Control& u_prev_init,
                          const AdmmData& admm_data, int horizon,
                          const std::vector<LateralAnchor>& anchors,
                          double* const cost);

  void ComputeDerivatives(const State& x, const State& x_ref, const Control& u,
                          const Control& u_prev,
                          const StepAdmmData& step_admm_data,
                          const LateralAnchor& anchor,
                          GradientX* const lx, GradientU* const lu,
                          HessianXX* const lxx, HessianUU* const luu,
                          HessianUX* const lux);

  void ComputeTerminalDerivatives(const State& x, const State& x_ref,
                                  const StepAdmmData& step_admm_data,
                                  GradientX* const lx, HessianXX* const lxx);

 private:
  // 航向差取最短弧：参考航向是归一化过的，前推出来的不是。
  State TrackingError(const State& x, const State& x_ref) const;

  double ComputeStageCost(const State& x, const State& x_ref, const Control& u,
                          const Control& u_prev,
                          const StepAdmmData& step_admm_data,
                          const LateralAnchor& anchor);

  // 到上一帧轨迹的法向距离及其权重、转角差的权重，权重为 0 时这一项不存在。
  double AnchorDistance(const State& x, const LateralAnchor& anchor) const;
  double AnchorWeight(const LateralAnchor& anchor) const;
  double AnchorSteerWeight(const LateralAnchor& anchor) const;

  double ComputeTerminalCost(const State& x, const State& x_ref,
                             const StepAdmmData& step_admm_data);

  void CalculateGradients(const State& x, const State& x_ref, const Control& u,
                          const Control& u_prev,
                          const StepAdmmData& step_admm_data,
                          GradientX* const lx, GradientU* const lu);

  void CalculateHessians(double sigma, HessianXX* const lxx,
                         HessianUU* const luu, HessianUX* const lux);

 private:
  TrajectoryWeights weights_;
  
  // --- Weight Matrices ---
  HessianXX Q_;   // State cost weight
  HessianXX Qf_;  // Terminal state cost weight
  HessianUU R_;   // Control cost weight
  HessianUU Rd_;  // Control rate cost weight
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COST_FUNCTION_H_
