/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/pnc_map_gflags/pnc_map_gflags.h"

namespace deepway {
namespace pnc_map {

// parameters for lane process
DEFINE_double(max_navigation_length, 260, "limit the navigation length");
DEFINE_double(car_front_length, 200, "center line distance select in front of car");
DEFINE_double(car_back_length, 50, "center line distance select behind of car");
DEFINE_double(reference_line_resolution, 0.5, "resolution distance of reference line");
DEFINE_double(polynomial_fitting_close_dist, 0.1, 
             "distance between fitting and origin points in polynomial fitting checking");
DEFINE_double(polynomial_fitting_close_ratio, 0.95, 
              "success ratio in polynomial fitting checking");
DEFINE_double(spline_fitting_segment_dist, 10.0, 
              "segment distance in spline fitting");
DEFINE_double(spline_fitting_smooth, 0.001, 
              "smooth parameter in spline fitting (lower -> smoother)");
DEFINE_double(road_change_spline_fitting_smooth, 0.01, 
              "smooth parameter in spline fitting (ROAD CHANGE)");
DEFINE_bool(use_side_lane, true, "is use side lane");
DEFINE_bool(use_side_lane_in_lane_change, true, 
            "is use side lane in dealing with lane change ref line");
DEFINE_bool(prioritize_line_pts, true, 
            "prioritize use lane mark vec points generate ref line");
DEFINE_bool(use_center_line, true, 
            "is use center line generate ref line");
DEFINE_bool(enable_smooth_reference_line, false, 
            "is enable smooth reference line use osqp");
DEFINE_bool(enable_reference_line_pose_correction, true, 
            "is enable correct reference line between em & pnc locations");
DEFINE_bool(enable_lane_mark_tracking, true, 
            "is enable track same lane mark");
DEFINE_double(side_lane_offset_width, 2.7, "limit side lane offset");
DEFINE_double(lane_width_in_process_lane_change, 2.0, 
              "lane_width_in_process_lane_change");
} // namespace pnc_map
} // namesapce deepway
