/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_H_

#include <cstdint>
#include <vector>

namespace deepway {
namespace safety_guardian {

// Lane topology types
enum class LaneTopologyType : uint8_t {
  kUnknown = 0,
  kNoOverlap = 1,
  kOverlap = 2,
};

// Single lane topology information
struct WorldModelLaneTopology {
  int32_t lane_id = 0;
  int32_t overlap_lane_id = 0;
  double start_s = 0.0;
  double end_s = 0.0;
  double lane_length = 0.0;
  bool lane_split = false;
  bool lane_merge = false;
  bool lane_cross = false;
  bool lane_overlap = false;
  bool valid = false;
  LaneTopologyType type = LaneTopologyType::kUnknown;
};

// Set of lane topology information
struct WorldModelLaneTopologySet {
  bool valid = false;
  std::vector<WorldModelLaneTopology> infos;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_H_
