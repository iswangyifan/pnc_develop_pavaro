/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_SELECTOR_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_SELECTOR_H_

#include <memory>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

namespace deepway {
namespace planning {

// 挑出本候选需要建约束的障碍物，并采样它们的逐步预测。先过语义规则（领航车、
// 已决策跟停、对向车…）再过几何规则，几何这层只丢能证明够不着的，判不准就放行。
class ObstacleSelector {
 public:
  ObstacleSelector() = default;
  ~ObstacleSelector() = default;

  void Init(const std::shared_ptr<PlanningInternal>& internal,
            const MultiCandiTrajOptimizerConfig& config);

  // scenario 非空时命中的障碍物改用 EUDM 推演的轨迹，并放行后方目标。
  void SetEudmScenario(const EudmScenario* scenario) {
    eudm_scenario_ = scenario;
  }

  // conflict_range 由调用方给：预筛半径从下游建墙窗口反推，同源才不会漏。
  bool Select(Frame* const frame,
              std::shared_ptr<ReferenceLineInfo> const reference_line_info,
              const std::vector<State>& X_ref, double conflict_range,
              std::vector<ConstraintObstacle>* const selected);

 private:
  // 该障碍物在 eudm_scenario_ 里的推演轨迹。OCC 不读 prediction，直接挡掉。
  const EudmTrajectory* FindEudmPrediction(const Obstacle* obs_ptr) const;

  // 这个障碍物在整个 horizon 内是否可能约束到本候选。
  bool IsRelevant(const ConstraintObstacle& obs, const std::vector<State>& X_ref,
                  double conflict_range) const;

  // 逐步填 is_lead，取所有候选推演的并集。
  void FillLeadFlags(Frame* const frame, const std::string& id,
                     std::vector<char>* const out) const;

 private:
  std::shared_ptr<PlanningInternal> internal_;
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  int horizon_ = 0;
  double dt_ = 0.0;

  const EudmScenario* eudm_scenario_ = nullptr;
  // eudm_scenario_ 的时间原点，Select 入口处解析。
  double eudm_t0_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_SELECTOR_H_
