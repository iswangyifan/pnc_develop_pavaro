/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/path_optimizer/path_optimizer.h"

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

namespace {
using deepway::pnc::PathPoint;
using deepway::pnc::TrajectoryPoint;
using deepway::pnc_map::ReferenceLine;
} // namespace

PathOptimizer::PathOptimizer(
    const pnc::TaskConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  truck_model_optimizer_.Init();
}

void PathOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config;
  truck_model_optimizer_.Init();
}

void PathOptimizer::Reset() {
  
}

bool PathOptimizer::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);

  if (!config_.path_optimizer_config().enabled()) {
    AERROR << "Skip PathOptimizer according config.";
    return true;
  }

  const PathBoundary& path_boundary = reference_line_info_->path_boundary();
  if (!path_boundary.Vailed()) {
    AERROR << "Path Optimizer Failed, because path boundary error.";
    return false;
  }

  const PathPoint& planning_start_point = 
      reference_line_info_->planning_start_point().path_point();
  const ReferenceLine& reference_line = reference_line_info_->reference_line();
  
  if (!internal_->planning_status().has_lane_change_status()) {
    AERROR << "Do not get lane change status.";
    return false;
  }

  const auto& lane_change_status = internal_->planning_status().lane_change_status();
  if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE) {
    truck_model_optimizer_.set_weights(
        config_.path_optimizer_config().lane_change_weights());
  } else {
    truck_model_optimizer_.set_weights(
        config_.path_optimizer_config().defalut_weights());
  }

  const double cruise_speed = reference_line_info->cruise_speed();
  truck_model_optimizer_.set_cruise_speed(cruise_speed);

  bool status = truck_model_optimizer_.OptimizePath(
      reference_line, planning_start_point, &path_boundary);
  if (!status) {
    AERROR << "Truck Model Optimizer Failed.";
    return false;
  }

  auto* path_data = reference_line_info_->mutable_path_data();
  status = truck_model_optimizer_.GetOptimizePath(path_data);

  if (!status) {
    AERROR << "Can Not get optimize path.";
    return false;
  }
  
  reference_line_info->AddCost(std::fabs(truck_model_optimizer_.cost()));
  return true;
}

} // namespace planning
} // namespace deepway
