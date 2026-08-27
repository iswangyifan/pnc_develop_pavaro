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

// EUDM 输出轨迹（步长 sim_time_step）→ MCTO 步长（time_step）的采样工具。
// 自车轨迹与关键障碍物轨迹是同一个 CandidateTrajectoryPoint 序列类型，
// 所以约束层、评价器和初始解生成共用这组函数。

using EudmTrajectory =
    google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>;

// 在 t 处线性插值（航向按最短弧）。t 早于首点时取首点，晚于末点返回 false，
// 由调用方决定外推还是回退。
bool InterpolateEudmState(const EudmTrajectory& traj, double t,
                          State* const out);

// EUDM 每个仿真步内控制量为常值，且第 k 个点携带的是把 k-1 推到 k 所用的控制，
// 因此按零阶保持取样：找到入边覆盖 t_mid 的那个采样点。
void SampleEudmControl(const EudmTrajectory& traj, double t_mid,
                       Control* const out);

// scenario 的时间原点，取自车轨迹首点的 relative_time。障碍物与自车共用它，
// 保证第 k 步指的是同一时刻。
bool EudmTimeOrigin(const EudmScenario* scenario, double* const t0);

// 取该 id 在 scenario 中的推演轨迹。要么整条可用要么当作没有——覆盖不到 t_end
// 就返回 nullptr，避免同一障碍物前半段用 EUDM、后半段回落原始预测造成跳变。
const EudmTrajectory* FindEudmTrajectory(const EudmScenario* scenario,
                                         const std::string& id, double t_end);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EUDM_ADAPTER_H_
