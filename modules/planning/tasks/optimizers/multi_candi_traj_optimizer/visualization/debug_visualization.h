/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_DEBUG_VISUALIZATION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_DEBUG_VISUALIZATION_H_

#include <memory>
#include <string>
#include <vector>

#include "common/planning_internal/planning_internal.h"
#include "common/reference_line_info/reference_line_info.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.h"

namespace deepway {
namespace planning {

// Draw EUDM-MCTO comparison chart: EUDM #1 trajectory vs MCTO best trajectory
// Reads EUDM top-1 directly from Frame so it is always shown even when ADMM
// rejects it.
void DrawEudmMctoDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const std::vector<State>& optimized_states,
    const Frame* frame,
    const std::string& mcto_label);

// Draw EUDM top N candidates chart using raw EUDM data from Frame.
// Shows all top-N EUDM futures regardless of ADMM feasibility.
void DrawEudmTopCandidatesDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const Frame* frame,
    int top_n = 3);

// Draw MCTO optimization result with constraints
void DrawMctoDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const std::vector<State>& optimized_states,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<ConstraintProjection::StepBoundInfo>& step_bounds,
    const std::vector<ConstraintProjection::ObstacleBoundInfo>& obstacle_bounds,
    double time_step);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_DEBUG_VISUALIZATION_H_
