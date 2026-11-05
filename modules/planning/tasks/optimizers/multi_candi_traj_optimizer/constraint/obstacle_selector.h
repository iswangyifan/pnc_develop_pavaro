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

// 选出本候选需建约束的障碍物并采样逐步预测。先按语义规则（领航车、对向车等）
// 筛选，再按几何规则剔除确定不相关的，无法判定的保留。
class ObstacleSelector {
 public:
  ObstacleSelector() = default;
  ~ObstacleSelector() = default;

  void Init(const MultiCandiTrajOptimizerConfig& config);

  // scenario 非空时命中的障碍物改用 EUDM 推演的轨迹，并放行后方目标。
  void SetEudmScenario(const EudmScenario* scenario) {
    eudm_scenario_ = scenario;
  }

  // conflict_range 由调用方按建墙窗口给出，保证预筛与建墙同源
  bool Select(Frame* const frame,
              std::shared_ptr<ReferenceLineInfo> const reference_line_info,
              const std::vector<State>& X_ref, double conflict_range,
              std::vector<ConstraintObstacle>* const selected);

  // 车头在自车后轴之后或起始横向距离超过 9 m 的目标，只信前一段预测。obs 须取自
  // ref_line_info 的 path_decision。
  static bool UseShortPrediction(const ReferenceLineInfo& ref_line_info,
                                 const Obstacle& obs, const State& ego);

  // 原始预测第 t 秒的位姿，超过末点 pred_end 后从 prev 按其速度匀速外推 dt
  static State RawPredictionAt(const Obstacle& obs, double t, double dt,
                               double pred_end, const State* prev);

  // 原始预测末点前的最后一步，之后的外推状态不建约束；末点已停住的不截断
  static int RawPredictionLastStep(const Obstacle& obs, double t0, double dt,
                                   int horizon);

  // X_ref 第 0 步（拼接起点）在原始预测里的时刻，Select 入口处刷新
  double pred_t0() const { return pred_t0_; }

 private:
  // path_decision 中的领航车是预测流拷贝，is_lead_vehicle_ 为 false，只能按 id 判断
  static bool IsPlatoonLeader(const Obstacle* obs_ptr);

  // occ 的本体轮廓，取融合多边形。原点取轮廓重心，pose 航向取 0。
  static bool OccBodyOutline(const Obstacle& obs,
                             std::vector<PolyPoint>* const local,
                             State* const pose);

  // 融合多边形转到障碍物自身位姿（position/heading）的局部系
  static bool PolygonBodyLocal(const Obstacle& obs,
                               std::vector<PolyPoint>* const local);

  // 该障碍物在 eudm_scenario_ 中的推演轨迹，OCC 不查
  const EudmTrajectory* FindEudmPrediction(const Obstacle* obs_ptr) const;

  // 这个障碍物在整个 horizon 内是否可能约束到本候选。
  bool IsRelevant(const ConstraintObstacle& obs, const std::vector<State>& X_ref,
                  double conflict_range) const;

  // 逐步填 is_lead，取所有候选推演的并集。
  void FillLeadFlags(Frame* const frame, const std::string& id,
                     std::vector<char>* const out) const;

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  int horizon_ = 0;
  double dt_ = 0.0;

  const EudmScenario* eudm_scenario_ = nullptr;
  // eudm_scenario_ 的时间原点，Select 入口处解析。
  double eudm_t0_ = 0.0;
  // 原始预测以规划时刻为零点，X_ref 从拼接起点开始，第 i 步取 pred_t0_ + i·dt
  double pred_t0_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_SELECTOR_H_
