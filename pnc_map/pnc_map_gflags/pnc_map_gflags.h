/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_PNC_MAP_GFLAGS_PNC_MAP_GFLAGS_H_
#define PNC_MAP_PNC_MAP_GFLAGS_PNC_MAP_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace pnc_map {

// parameters for lane process
DECLARE_double(max_navigation_length);
DECLARE_double(car_front_length);
DECLARE_double(car_back_length);
DECLARE_double(reference_line_resolution);
DECLARE_double(polynomial_fitting_close_dist);
DECLARE_double(polynomial_fitting_close_ratio);
DECLARE_double(spline_fitting_segment_dist);
DECLARE_double(spline_fitting_smooth);
DECLARE_double(road_change_spline_fitting_smooth);
DECLARE_bool(use_side_lane);
DECLARE_bool(use_side_lane_in_lane_change);
DECLARE_bool(prioritize_line_pts);
DECLARE_bool(use_center_line);
DECLARE_bool(enable_smooth_reference_line);
DECLARE_bool(enable_reference_line_pose_correction);
DECLARE_bool(enable_lane_mark_tracking);
DECLARE_double(side_lane_offset_width);
DECLARE_double(lane_width_in_process_lane_change);
} // namespace planning
} // namesapce deepway

#endif // PNC_MAP_PNC_MAP_GFLAGS_PNC_MAP_GFLAGS_H_
