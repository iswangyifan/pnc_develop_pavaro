/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_DECISION_STAGE_H_
#define SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_DECISION_STAGE_H_

namespace deepway {
namespace safety_guardian {
namespace collision_decision_stage {

// Stages written onto obstacle/OCC collision_info.decision_stage for debug
// tooltips. Keep labels stable for JSONL / visualizer.
inline constexpr const char* kSkipFarAhead = "skip_far_ahead";
inline constexpr const char* kSkipBehind = "skip_behind";
inline constexpr const char* kSkipNotInCorridor = "skip_not_in_corridor";
// Horizon / swept AABB reject (includes AABB broad-phase).
inline constexpr const char* kCoarseAabb = "coarse_aabb";
// Time-window coarse envelope reject (after AABB passed).
inline constexpr const char* kCoarseWindow = "coarse_window";
// Per-sample polygon distance / contact refine.
inline constexpr const char* kPrecise = "precise";

}  // namespace collision_decision_stage
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_GEOMETRY_COLLISION_DECISION_STAGE_H_
