/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_

#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {

// 自车尾部的纵向硬间距。只用于"车尾是否已越过对方车头"，不含跟车距离。
constexpr double kRearClearBuffer = 0.5;  // m

// 横向安全余量：30km/h 以下取 base，60km/h 以上 base + 0.4，中间线性插值。
double SpeedDependentLatMargin(const ConstraintConfig& config,
                               double ego_speed);

// 前向安全余量（跟车距离）：30km/h 以上取配置值，静止退到停车间距，其间线性插值。
double SpeedDependentLonMargin(const ConstraintConfig& config,
                               double ego_speed);

// 自车参考点到含余量轮廓最远角点的距离，即碰撞多边形外接圆里的自车分量。
double EgoCollisionReach(const pnc::TruckConfig& truck, double lon_margin,
                         double lat_margin);

// 逐步的自车反射轮廓。只跟航向和余量有关，与障碍物无关，故按步共用。
struct EgoFootprints {
  std::vector<std::vector<PolyPoint>> full;  // 含安全余量
  std::vector<std::vector<PolyPoint>> geo;   // 纯车身
};

EgoFootprints MakeEgoFootprints(const pnc::TruckConfig& truck,
                                const std::vector<State>& X_ref,
                                double lon_margin, double lat_margin);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_
