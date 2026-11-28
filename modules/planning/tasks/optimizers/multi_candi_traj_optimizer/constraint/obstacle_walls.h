/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_WALLS_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_WALLS_H_

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/step_walls.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

namespace deepway {
namespace planning {

// 一个候选的障碍物约束：选障碍物、逐步碰撞多边形、按处理结论建墙、穿透验收。
class ObstacleWalls {
 public:
  // 出口验收：按输出航向和速度重建自车轮廓后的穿透量。full 含安全余量，body 仅
  // 车身，body 超过硬间距即拒；数据非法时置 inf 并拒。自车已停住的步不查。
  struct PenetrationCheck {
    double full = 0.0;
    double body = 0.0;
    // 停车让行目标的含余量穿透
    double stop_full = 0.0;
    bool rejected = false;
  };

  // 障碍物边界数据，用于可视化；处理结论供制动预充压判断用
  struct ObstacleBoundInfo {
    std::string obstacle_id;                 // 障碍物 ID
    std::vector<std::vector<Position>> polygons_per_step;  // 每步的碰撞多边形顶点
    ObstacleTreatment::Action action = ObstacleTreatment::Action::kGuard;
    ObstacleTreatment::Reason reason = ObstacleTreatment::Reason::kClear;
    int first_step = -1;  // 首个冲突步，-1 为没有
  };

  // kappa_max 为打满方向时的曲率
  void Init(const MultiCandiTrajOptimizerConfig& config, double kappa_max);

  // scenario 非空时命中的障碍物改用 EUDM 推演的轨迹
  void SetEudmScenario(const EudmScenario* scenario) {
    selector_.SetEudmScenario(scenario);
  }

  // 选出本候选需建约束的障碍物并采样逐步预测
  bool CollectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  std::vector<ConstraintObstacle>& obstacles() { return obstacles_; }
  // 逐步的自车轮廓（纯车身），按 X_ref 的航向摆放
  const std::vector<std::vector<PolyPoint>>& ego_geo() const {
    return ego_geo_;
  }
  // X_ref 第 0 步在原始预测里的时刻
  double pred_t0() const { return selector_.pred_t0(); }

  // 每步的 Minkowski 碰撞多边形（纯车身），自车轮廓按 X_ref 的航向摆放；余量
  // 记在 obs.clearance。
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 标记挤压车：有车道线、与自车车身纵向重叠、净距小于横向余量；改用原始预测、
  // 取满时域。
  void MarkSqueezing(Frame* const frame, const std::vector<State>& X_ref);

  // 让行时换回原始预测并重建碰撞多边形：EUDM 推演假设对方让自车，自车让行时
  // 该前提不成立。
  void UseRawPrediction(ConstraintObstacle* const obs);

  // 按 obs.treatment 在冲突窗口内建墙；纵向墙能退到其后方的步不再建横向墙
  // （lat.hold 除外）。
  void AppendObstacleHalfPlanes(const ConstraintObstacle& obs,
                                const std::vector<State>& X_ref,
                                const RoadCorridor& road,
                                std::vector<StepWalls>* const walls) const;

  // X 对碰撞多边形（按 X_ref 航向缓存）的最大穿透（m），供诊断；被剪枝但 X 可能
  // 触及的步会补建多边形。
  double MaxPenetration(const std::vector<State>& X);

  // stop_ids 为需停在其后方的目标
  PenetrationCheck CheckOutputPenetration(
      const std::vector<State>& X,
      const std::vector<std::string>& stop_ids) const;

  std::vector<ObstacleBoundInfo> GetObstacleBounds() const;

  // 静止的路障、指示牌、杆子等小目标，横向余量比车辆小
  static bool IsStaticSmall(const ConstraintObstacle& obs);
  // 预测全程几乎不动
  static bool IsStationary(const ConstraintObstacle& obs);

 private:
  // 侧向护栏：种子完全在其一侧且余量足够的步，加一道净距不小于种子的墙，只限制
  // 被其他障碍物推过来的横移。建了返回 true。
  bool AppendGuardPlane(int step, const InflatedPoly& full,
                        const ConvexCollisionPoly& geo, const Position& p_ref,
                        const Position& n_ego,
                        std::vector<StepWalls>* const walls) const;

  // 一条障碍物墙。量都沿法向 n（n·x）：full 含余量的位置，hard 车身 + 硬间距的
  // 位置，seed 种子位置，reach 种子沿法向最多能挪多远。
  static Wall ObstacleWall(const Position& n, double full, double hard,
                           double seed, double reach);

  // 并排守位墙的附加限制，均为沿墙法向的位置，不用的保持默认值
  struct HoldLimits {
    // 不比当前净距更近
    double floor = -std::numeric_limits<double>::infinity();
    // 按其横速外推后的位置
    double pushed = -std::numeric_limits<double>::infinity();
    // 至多保持自车当前横向位置
    double cap = std::numeric_limits<double>::infinity();
  };
  // 依次按 floor、pushed 抬高，再按 cap 封顶
  static void ApplyHoldLimits(const HoldLimits& lim, Wall* const wall);

  // 对该障碍物要留的余量，按起点车速 v0 取。with_small 为 false 时静止小目标按
  // 车辆计（出口验收口径）。
  Clearance ClearanceOf(const ConstraintObstacle& obs, double v0,
                        bool with_small = true) const;
  // 参考点到含余量自车轮廓最远角点的距离，剪枝用
  double ClearanceReach(const Clearance& clr) const {
    return EgoCollisionReach(truck_config_, clr.front, clr.lat);
  }

  // A side-by-side squeezing car keeps its lateral position in the ego lane for
  // kSqueezeHoldTime: a heading error can bend its prediction away, leaving a
  // margin conflict of one or two steps (L4-47868). Returns the drift dropped.
  double HoldSqueezeLateral(const ReferenceLine& lane, const Position& ego,
                            ConstraintObstacle* const obs);

  // 建一步的碰撞多边形。BuildCollisionPolygons 与 MaxPenetration 的补建共用。
  void BuildPolyAt(ConstraintObstacle* const obs, int i,
                   std::vector<PolyPoint>* const body);
  // 含余量多边形的顶点，可视化用
  static std::vector<PolyPoint> InflatedVertices(const InflatedPoly& poly);

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  // 打满方向时的曲率
  double kappa_max_ = 0.0;
  int horizon_ = 0;
  double dt_ = 0.0;

  ObstacleSelector selector_;
  std::vector<ConstraintObstacle> obstacles_;

  // BuildCollisionPolygons 留下的逐步自车轮廓（纯车身）和切向，供补建复用。
  std::vector<std::vector<PolyPoint>> ego_geo_;
  std::vector<Position> ego_axis_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_WALLS_H_
