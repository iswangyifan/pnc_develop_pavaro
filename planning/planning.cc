/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/planning.h"

#include <iostream>

#include "common/file/file.h"
#include "common/time/time.h"
#include "planning/tasks/task_factory.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning/common//trajectory_stitcher/trajectory_stitcher.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

namespace {
  using ReferenceLine = pnc_map::ReferenceLine;
  using ReferenceLineProvider = pnc_map::ReferenceLineProvider;
} // namespace 

bool Planning::Init(const std::string& proto_config_file_path) {
  Init();
  pnc::File::GetProtoConfig<PlanningConfig>(proto_config_file_path, &config_);
  TaskFactory::Init(config_, internal_);
  if (config_.has_truck_state_config()) {
    pnc::TruckStateProvider::Init(config_.truck_state_config());
  } else {
    AERROR << "Loss Truck State Config.";
    return false;
  }
  scenario_manager_.Init(internal_);
  reference_line_provider_ptr_->Start();
}

void Planning::Init() {
  internal_ = std::make_shared<PlanningInternal>();
  frame_ = std::make_unique<Frame>();
  reference_line_provider_ptr_ = std::make_unique<ReferenceLineProvider>();
  internal_->Init();
}

Planning::~Planning() {
  if (reference_line_provider_ptr_) {
    reference_line_provider_ptr_->Stop();
  }
}

bool Planning::Process(const LocalView& local_view, 
                       ADCTrajectory* const ptr_trajectory_pb) {
  local_view_ = local_view;
  const double start_timestamp = pnc::Time::NowInSecondes();
  if (!CheckInput()) {
    return false;
  }
  
  std::pair<bool, double> trailer_info = CalculateTrailerInfo();
  bool status = pnc::TruckStateProvider::Update(
    *(local_view_.localization), *(local_view_.chassis), trailer_info.second, trailer_info.first);
  // for debug
  // if (!status) {
  //   AERROR << "Truck State Provider Update Failed.";
  //   return false;
  // }
  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  
  const double planning_cycle_time =
      1.0 / static_cast<double>(FLAGS_planning_loop_rate);

  std::vector<pnc::TrajectoryPoint> stitching_trajectory =
      TrajectoryStitcher::ComputeStitchingTrajectory(
          truck_state, start_timestamp, planning_cycle_time,
          internal_->adc_trajectory());

  pnc::TrajectoryPoint planning_start_point = stitching_trajectory.back();

  std::list<ReferenceLine> reference_lines;
  status = reference_line_provider_ptr_->CreateReferenceLines(truck_state, &reference_lines);
  if (!status) {
    AERROR << "Create Reference lines failed.";
    return false;
  }

  frame_->Init(start_timestamp, planning_start_point, truck_state, reference_lines, local_view_);

  status = Plan(stitching_trajectory, ptr_trajectory_pb);

  if (status) {
    FillPlanningPb(start_timestamp, ptr_trajectory_pb);
  }
}

bool Planning::CheckInput() {
  return true;
}

bool Planning::Plan(
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
    ADCTrajectory* const ptr_trajectory_pb) {
  
  scenario_manager_.Update(*frame_);
  auto scenario = scenario_manager_.current_scenario();
  Scenario::Status status = scenario->Process(frame_.get());
  if (status == Scenario::Status::UNKNOWN) {
    return false;
  }
  auto best_reference_line_info = frame_->FindTargetReferenceLineInfo();
  std::vector<pnc::TrajectoryPoint> trajectory = 
      best_reference_line_info->trajectory();
  StitchTrajectory(stitching_trajectory, trajectory);
  TransformToADCTjectory(trajectory, ptr_trajectory_pb);
  return true;
}

std::pair<bool, double> Planning::CalculateTrailerInfo() {
  
}

void Planning::StitchTrajectory(
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
    std::vector<pnc::TrajectoryPoint>& planned_trajectory) {
  planned_trajectory.insert(planned_trajectory.begin(), 
      stitching_trajectory.begin(), stitching_trajectory.end() - 1);
}

void Planning::TransformToADCTjectory(
    const std::vector<pnc::TrajectoryPoint>& trajectory,
    ADCTrajectory* const ptr_trajectory_pb) {

}

void Planning::FillPlanningPb(
    const double timestamp,
    ADCTrajectory* const ptr_trajectory_pb) {

}

} // namespace planning
} // namespace deepway