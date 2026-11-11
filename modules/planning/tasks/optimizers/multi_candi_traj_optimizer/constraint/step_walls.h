/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_STEP_WALLS_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_STEP_WALLS_H_

#include <algorithm>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"

namespace deepway {
namespace planning {

// 一条安全半平面 n·x >= b
struct Wall {
  Position n = Position::Zero();  // 指向安全侧的单位法向
  double b = 0.0;
  // 该步交集为空时最多退到这，不退的等于 b
  double b_floor = 0.0;
  // 障碍物的墙，其余是路沿
  bool obstacle = false;
  // 并排守位的横向墙，种子整形时先投到墙内
  bool hold = false;
};

// 一步的全部墙
struct StepWalls {
  // 障碍物墙在前、路沿两条在后；建一次，ADMM 内只读
  std::vector<Wall> fixed;
  // 硬边界，求解前几轮按当前轨迹重建
  std::vector<Wall> hard;
  // 该步路沿不多留
  bool no_edge_extra = false;

  // 把 p 循环投影到 a、b 两组墙的交集上，返回残余违反量，> 0 表示交集为空。
  // 结果与墙的顺序有关：先 a 后 b。
  static double Project(const std::vector<Wall>& a, const std::vector<Wall>& b,
                        const int max_sweeps, Position* const p) {
    constexpr double kSweepTol = 1e-4;
    for (int s = 0; s < max_sweeps; ++s) {
      double worst = 0.0;
      for (const std::vector<Wall>* walls : {&a, &b}) {
        for (const Wall& w : *walls) {
          const double v = w.b - w.n.dot(*p);
          if (v > 0.0) {
            *p += v * w.n;
            worst = std::max(worst, v);
          }
        }
      }
      if (worst <= kSweepTol) {
        break;
      }
    }
    // 最后一次位移之后重新核对，才是真正的残余违反量
    double residual = 0.0;
    for (const std::vector<Wall>* walls : {&a, &b}) {
      for (const Wall& w : *walls) {
        residual = std::max(residual, w.b - w.n.dot(*p));
      }
    }
    return residual;
  }

  // 只有一组墙
  static double Project(const std::vector<Wall>& walls, const int max_sweeps,
                        Position* const p) {
    return Project(walls, std::vector<Wall>(), max_sweeps, p);
  }
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_STEP_WALLS_H_
