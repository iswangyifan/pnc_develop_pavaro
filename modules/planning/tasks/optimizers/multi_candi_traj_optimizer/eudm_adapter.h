/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EUDM_ADAPTER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EUDM_ADAPTER_H_

#include <string>

#include "eudm.pb.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"

namespace deepway {
namespace planning {

// EUDM 轨迹重采样到 MCTO 步长，约束层、评价器、初始解生成共用。

using EudmTrajectory =
    google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>;

// t 处线性插值（航向走最短弧）。早于首点取首点，晚于末点返回 false。
bool InterpolateEudmState(const EudmTrajectory& traj, double t,
                          State* const out);

// 控制量步内是常值，第 k 点存的是 k-1→k 那步的控制，所以按零阶保持取样。
void SampleEudmControl(const EudmTrajectory& traj, double t_mid,
                       Control* const out);

// t 时刻 EUDM 是否把它当自车前车。取样口径同 SampleEudmControl。
bool SampleEudmIsLead(const EudmTrajectory& traj, double t);

// scenario 时间原点（自车轨迹首点）。障碍物与自车共用，保证第 k 步同一时刻。
bool EudmTimeOrigin(const EudmScenario* scenario, double* const t0);

// 取该 id 的推演轨迹，覆盖不到 t_end 返回 nullptr——半段 EUDM 半段原始预测会跳变。
const EudmTrajectory* FindEudmTrajectory(const EudmScenario* scenario,
                                         const std::string& id, double t_end);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EUDM_ADAPTER_H_
