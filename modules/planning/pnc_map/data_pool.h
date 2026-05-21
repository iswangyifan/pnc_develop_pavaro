/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_DATA_POOL_H_
#define PNC_MAP_DATA_POOL_H_

#include <list>
#include <vector>
#include <queue>

#include "common/design_pattern/singleton.h"
#include "pnc_map/reference_line.h"
#include "em_lane.pb.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/occ/type.h"

namespace deepway {
namespace planning {
class DataPool {
 public:
  void set_reference_lines(
      const std::list<ReferenceLine>& ref_lines) {
    reference_lines_ = ref_lines;
  }

  void add_reference_line(const ReferenceLine& ref_line) {
    reference_lines_.push_back(ref_line);
  }

  void set_occ_boxes(const std::vector<pnc::occ::OBB>& boxes) {
    occ_boxes_ = boxes;
  }

  std::list<ReferenceLine>& reference_lines() {
    return reference_lines_;
  }

  std::vector<pnc::occ::OBB>& occ_boxes() {
    return occ_boxes_;
  }

  void clear() { reference_lines_.clear(); }

  void push_em_lanes(const std::shared_ptr<pnc::EmLanes>& em_lanes) {
    int max_size = std::max(1, static_cast<int>(planning::FLAGS_max_em_lanes_frames));
    while (multi_frame_lanes_.size() >= max_size) {
      multi_frame_lanes_.pop();
    }
    pnc::PathPoint em_loc = em_lanes->em_pose();
    
    std::vector<std::vector<pnc::Point2D>> lanes;
    for (const auto& lane_info : em_lanes->lane_info()) {
      std::vector<pnc::Point2D> center_line;
      for (const auto& pt : lane_info.pts_center()) {
        pnc::Point2D point;
        point.set_x(pt.x() * std::cos(em_loc.theta()) - pt.y() * std::sin(em_loc.theta()) + em_loc.x());
        point.set_y(pt.x() * std::sin(em_loc.theta()) + pt.y() * std::cos(em_loc.theta()) + em_loc.y());
        center_line.push_back(point);
      }
      lanes.push_back(center_line);
    }
    multi_frame_lanes_.push(lanes);
  }

  std::queue<std::vector<std::vector<pnc::Point2D>>> multi_frame_lanes() {
    return multi_frame_lanes_;
  }

 private:
  std::list<ReferenceLine> reference_lines_;
  std::queue<std::vector<std::vector<pnc::Point2D>>> multi_frame_lanes_;
  std::vector<pnc::occ::OBB> occ_boxes_;

 private:
  DataPool() {}
  DECLARE_SINGLETON(DataPool)
};

} // namespace planning
} // namespace deepway

#endif // PNC_MAP_DATA_POOL_H_