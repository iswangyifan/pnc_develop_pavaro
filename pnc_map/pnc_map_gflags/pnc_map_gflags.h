/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "gflags/gflags.h"

namespace deepway {
namespace pnc_map {

// parameters for lane process
DECLARE_double(max_navigation_length);
DECLARE_bool(use_side_lane);
DECLARE_bool(use_side_lane_in_lane_change);
DECLARE_double(side_lane_offset_width);
DECLARE_double(lane_width_in_process_lane_change);
} // namespace planning
} // namesapce deepway
