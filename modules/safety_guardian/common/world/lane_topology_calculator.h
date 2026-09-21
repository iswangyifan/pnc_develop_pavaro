/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_CALCULATOR_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_CALCULATOR_H_

#include <vector>

#include "common/world/lane_topology.h"
#include "em_lane.pb.h"

namespace deepway {
namespace safety_guardian {

// Calculates pairwise topology information from the center lines supplied by
// perception.  The result is deliberately frame-local; temporal filtering or
// tracking belongs to WorldModelTask and must not be hidden in this geometry
// helper.
class LaneTopologyCalculator {
 public:
  bool Calculate(const pnc::EmLanes& em_lanes,
                std::vector<WorldModelLaneTopology>* infos) const;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_LANE_TOPOLOGY_CALCULATOR_H_
