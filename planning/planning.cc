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
#include "planning/common/trajectory/publishable_trajectory.h"

namespace deepway {
namespace planning {

namespace {
  using TrajectoryPoint = pnc::TrajectoryPoint;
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
  return true;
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
  const double start_timestamp = pnc::Time::NowInSeconds();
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
          internal_->mutable_publishable_trajectory());

  pnc::TrajectoryPoint planning_start_point = stitching_trajectory.back();

  std::list<ReferenceLine> reference_lines;
  status = reference_line_provider_ptr_->CreateReferenceLines(truck_state, &reference_lines);
  if (!status) {
    AERROR << "Create Reference lines failed.";
    GenerateStopTrajectory(ptr_trajectory_pb, truck_state);
    return false;
  }

  frame_->Init(start_timestamp, planning_start_point, truck_state, reference_lines, local_view_);

  status = Plan(start_timestamp, stitching_trajectory, ptr_trajectory_pb);

  if (status) {
    FillPlanningPb(stitching_trajectory.size() == 1, ptr_trajectory_pb);
  }
  else {
    GenerateStopTrajectory(ptr_trajectory_pb, truck_state);
  }
  return true;
}

bool Planning::CheckInput() {
  return true;
}

bool Planning::Plan(
    const double timestamp,
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
    ADCTrajectory* const ptr_trajectory_pb) {
  
  scenario_manager_.Update(*frame_);
  auto scenario = scenario_manager_.current_scenario();
  Scenario::Status status = scenario->Process(frame_.get());
  if (status == Scenario::Status::UNKNOWN) {
    internal_->clear_publishable_trajectory();
    return false;
  }
  auto best_reference_line_info = frame_->FindDriveReferenceLineInfo();
  DiscretizedTrajectory trajectory = best_reference_line_info->trajectory();    
  trajectory.PrependTrajectoryPoints(
    std::vector<TrajectoryPoint>(stitching_trajectory.begin(),
                                 stitching_trajectory.end() - 1));
  
  auto publishable_trajectory = PublishableTrajectory(timestamp, trajectory);
  
  internal_->set_publishable_trajectory(publishable_trajectory);

  publishable_trajectory.PopulateTrajectoryProtobuf(ptr_trajectory_pb);
  return true;
}

std::pair<bool, double> Planning::CalculateTrailerInfo() {
  return {true, 0.0};
}

void Planning::FillPlanningPb(
    const bool replan,
    ADCTrajectory* const ptr_trajectory_pb) {
  ptr_trajectory_pb->set_is_replan(replan);
  ptr_trajectory_pb->mutable_scenario_status()->CopyFrom(
      internal_->planning_status().scenario_status());
  pnc::TurnSignal turn_signal = internal_->
      planning_status().lane_change_status().turn_signal();
  ptr_trajectory_pb->set_turn_signal(turn_signal);
  ptr_trajectory_pb->set_direction(pnc::Direction::FORWARD);
}

void Planning::GenerateStopTrajectory(ADCTrajectory* ptr_trajectory_pb, 
                                      pnc::TruckState truck_state) {
  ptr_trajectory_pb->clear_trajectory_point();

  const double max_t = FLAGS_fallback_total_time;  // default: 3.0
  const double unit_t = FLAGS_fallback_time_unit;  // default: 0.1

  TrajectoryPoint tp;
  auto* path_point = tp.mutable_path_point();
  path_point->set_x(truck_state.tractor_state().x());
  path_point->set_y(truck_state.tractor_state().y());
  path_point->set_theta(truck_state.tractor_state().heading());
  path_point->set_s(0.0);
  tp.set_v(0.0);
  tp.set_a(0.0);
  for (double t = 0.0; t < max_t; t += unit_t) {
    tp.set_relative_time(t);
    auto next_point = ptr_trajectory_pb->add_trajectory_point();
    next_point->CopyFrom(tp);
  }
}

} // namespace planning
} // namespace deepway