/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_FRAME_FRAME_H_
#define PLANNING_COMMON_FRAME_FRAME_H_

#include <list>
#include <vector>
#include <string>
#include <unordered_map>

#include "planning/common/local_view.h"
#include "planning/common/obstacle/obstacle.h"
#include "pnc_map/reference_line.h"
#include "planning/common/reference_line_info/reference_line_info.h"
#include "pnc_point.pb.h"
#include "truck_state.pb.h"
#include "pnc_map.pb.h"

namespace deepway {
namespace planning {

class Frame {
 public:
  Frame() = default;
  ~Frame() = default;

  bool Init(const double current_timestamp,
            const pnc::TrajectoryPoint& planning_start_point,
            const pnc::TruckState& truck_state,
            const std::list<pnc_map::ReferenceLine>& reference_lines,
            const LocalView& local_view);

  std::list<ReferenceLineInfo*>* GetPrioritizedReferenceLineInfos() {
    return &prioritized_reference_line_info_ptrs_;
  }

  void SetPrioritizedReferenceLineInfos(
      const std::list<ReferenceLineInfo*>& reference_line_infos);
  
  std::list<ReferenceLineInfo>* GetReferenceLineInfos() {
    return &reference_line_infos_;
  }

  ReferenceLineInfo *FindTargetReferenceLineInfo() {}
  const double planning_start_time() const {}
  const std::string& ego_lane_id() const;
  const std::string& target_lane_id() const;
  const std::string& recommended_lane_id() const;
  void set_recommended_lane_id();

  const pnc::TruckState& truck_state() const;
  const pnc::TrajectoryPoint& planning_start_point() const { return planning_start_point_; };

  Obstacle* FindObstacle(const std::string& id);
  std::vector<Obstacle>& obstacles() const;

 private:
  bool BuildReferenceLineInfo(
      const std::list<pnc_map::ReferenceLine>& reference_lines);
  void BuilObstacleMap();
  void AddObstacle(const Obstacle& obstacle);
 
 private:
  double planning_start_time_;
  LocalView local_view_;
  pnc::TrajectoryPoint planning_start_point_;
  pnc::TruckState truck_state_;
  std::unordered_map<std::string, Obstacle*> obstacle_map_;
  std::vector<Obstacle> obstacles_;
  std::list<ReferenceLineInfo> reference_line_infos_;
  std::list<ReferenceLineInfo*> prioritized_reference_line_info_ptrs_;
  std::string ego_lane_id_;
  std::string target_lane_id_;
  std::string recommended_lane_id_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_FRAME_FRAME_H_
