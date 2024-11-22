/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_

#include "common/truck_config/truck_config_provider.h"
#include "common/obstacle/obstacle.h"
#include "tasks/task.h"

namespace deepway {
namespace planning {
class PathDecider : public Task {
 public:
  PathDecider(const pnc::TaskConfig& config,
              const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;

 private:
  bool MakeObjectDecision(const PathData& path_data,
                          const std::string& blocking_obstacle_id,
                          PathDecision* const path_decision);

  bool MakeStaticObstacleDecision(const PathData& path_data,
                                  const std::string& blocking_obstacle_id,
                                  PathDecision* const path_decision);

  bool MakeLeaderStopDecision(const PathData& path_data,
                              const double& ego_front_s);

  ObjectStop GenerateObjectStopDecision(const Obstacle& obstacle) const;

  ObjectStop GenerateObjectStopDecision(const SLBoundary& sl_boundary) const;

  pnc::FrenetFramePoint GetNearestPoint(
      const std::vector<pnc::FrenetFramePoint>& frenet_path,
      const SLBoundary& sl) const;

  int AddPathEndStop(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  int AddDestinationStop(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  int AddReferencelineEndStop(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  int BuildStopDecision(
      const std::string& stop_wall_id, const double stop_line_s,
      const double stop_distance, 
      const ObstacleStopType& obstacle_stop_type,
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

 private:
 std::shared_ptr<PlanningInternal> internal_;
  pnc::TruckConfig truck_config_;
  static constexpr char const* PATH_END_VO_ID_PREFIX = "8000000";
  static constexpr char const* DESTINATION_VO_ID_PREFIX = "8100000";
  static constexpr char const* REFERENCELINE_END_VO_ID_PREFIX =
      "8200000";
  pnc::HNPStatus::Status last_hnp_work_status_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_
