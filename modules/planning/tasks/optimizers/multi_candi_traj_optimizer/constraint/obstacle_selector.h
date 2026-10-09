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

  // 没有车道线把自车和旁车隔开：找不到自车车道、自车已驶出它、或它和领航车
  // 线分岔（沿它走就离队）。约束、评价、急停的 no_lane 都按这个判。
  static bool NoSeparatingLane(Frame* frame);

  // 车头在自车后轴之后（no_lane 时改为挂车尾之后），或起始横向离自车超过 9 m
  // 的目标，预测只信前一段。obs 须取自 ref_line_info 的 path_decision；约束和
  // 评价都按这个判。
  static bool UseShortPrediction(const ReferenceLineInfo& ref_line_info,
                                 const Obstacle& obs, const State& ego,
                                 bool no_lane);

  // 原始预测第 t 秒的位姿。超过预测末点 pred_end 后，从上一步 prev 按它的速度
  // 匀速外推 dt。
  static State RawPredictionAt(const Obstacle& obs, double t, double dt,
                               double pred_end, const State* prev);

 private:
  // path_decision 的领航车是预测流拷贝，is_lead_vehicle_ 为 false，只能按 id 比。
  static bool IsPlatoonLeader(const Obstacle* obs_ptr);

  // occ 的本体轮廓，取融合多边形。原点取轮廓重心，pose 航向取 0。
  static bool OccBodyOutline(const Obstacle& obs,
                             std::vector<PolyPoint>* const local,
                             State* const pose);

  // 融合多边形转到障碍物自身位姿（position/heading）的局部系
  static bool PolygonBodyLocal(const Obstacle& obs,
                               std::vector<PolyPoint>* const local);

  // 该障碍物在 eudm_scenario_ 里的推演轨迹。OCC 不读 prediction，直接挡掉。
  const EudmTrajectory* FindEudmPrediction(const Obstacle* obs_ptr) const;

  // 前 kStraightTime 内，每步在预测和按当前航向、速度的直线外推里取横向离
  // 种子近的那个。无车道线时预测靠车道形状推，往外拐得早会吃掉并排余量。
  void PreferStraightNearTerm(const Obstacle& obs,
                              const std::vector<State>& X_ref,
                              std::vector<State>* const prediction) const;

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
