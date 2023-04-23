/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/reference_line_info/reference_line_info.h"

namespace deepway {
namespace planning {

namespace {
  using ReferenceLine = pnc_map::ReferenceLine;
}  // namespace

ReferenceLineInfo::ReferenceLineInfo(
    const pnc::TruckState& truck_state,
    const pnc::TrajectoryPoint& planning_start_point,
    const pnc_map::ReferenceLine& reference_line) {}

pnc::SLPoint ReferenceLineInfo::TruckDistance() {}

bool ReferenceLineInfo::Init(const std::vector<Obstacle>& obstacles) {
  return true;
}

} // namespace planning
} // namespace deepway