/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLANNING_H_
#define PLANNING_PLANNING_H_

#include <string>
#include <memory>
#include <vector>

#include "planning/common/local_view.h"
#include "planning/scenarios/scenario_manager.h"
#include "planning/common/frame/frame.h"
#include "pnc_map/reference_line_provider.h"
#include "planning/common/planning_internal/planning_internal.h"
#include "planning_config.pb.h"

namespace deepway {
namespace planning {

class Planning {
 public:
  Planning() = default;
  ~Planning();

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, 
               ADCTrajectory* const ptr_trajectory_pb);

 private:
  void Init();
  bool CheckInput();
  bool Plan(const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
            ADCTrajectory* const ptr_trajectory_pb);
  
  std::pair<bool, double> CalculateTrailerInfo();

  void StitchTrajectory(const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
                        std::vector<pnc::TrajectoryPoint>& planned_trajectory);
  
  void TransformToADCTjectory(const std::vector<pnc::TrajectoryPoint>& trajectory,
                              ADCTrajectory* const ptr_trajectory_pb);
  void FillPlanningPb(const double timestamp,
                      ADCTrajectory* const ptr_trajectory_pb);

 private:
  PlanningConfig config_;
  LocalView local_view_;
  ScenarioManager scenario_manager_;
  std::unique_ptr<Frame> frame_;
  std::shared_ptr<PlanningInternal> internal_;
  std::unique_ptr<pnc_map::ReferenceLineProvider> reference_line_provider_ptr_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLANNING_H_