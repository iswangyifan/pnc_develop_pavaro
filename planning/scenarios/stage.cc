
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/stage.h"

#include <unordered_map>
#include <limits>

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/math/vec2d.h"
#include "common/util/point_factory.h"
#include "planning/common/constraint_checker/constraint_checker.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/tasks/task_factory.h"
#include "stage.h"

namespace deepway {
namespace planning {

Stage::Stage(const pnc::StageConfig& config,
             const std::shared_ptr<PlanningInternal>& internal) 
             : config_(config), internal_(internal) {
  name_ = pnc::StageType_Name(config.stage_type());
  next_stage_type_ = config_.stage_type();
  std::unordered_map<pnc::TaskType, const pnc::TaskConfig*, std::hash<int>> task_config_map;
  for (const auto& task_config : config_.task_config()) {
    task_config_map[task_config.task_type()] = &task_config;
  }

  for (int i = 0; i < config_.task_type_size(); ++i) {
    auto task_type = config_.task_type(i);
    auto iter = task_map_.find(task_type);
    if (iter == task_map_.end()) {
      std::shared_ptr<Task> task_ptr;
      if (task_config_map.find(task_type) != task_config_map.end()) {
        task_ptr = TaskFactory::CreateTask(*task_config_map[task_type]);
      } else {
        task_ptr = TaskFactory::CreateTask(task_type);
      }
      task_list_.push_back(task_ptr);
      task_map_[task_type] = std::move(task_ptr);
    } else {
      task_list_.push_back(iter->second);
    }
  }
}

void Stage::PlanFallbackTrajectory(std::shared_ptr<ReferenceLineInfo> reference_line_info) {
  const double unit_s = 1.0;
  const auto& reference_line = reference_line_info->reference_line();
  const auto& start_point = reference_line_info->planning_start_point().path_point();

  const double truck_point_x = start_point.x();
  const double truck_point_y = start_point.y();

  pnc::SLPoint truck_point_s_l;
  std::vector<pnc::PathPoint> path_points;
  if (!reference_line.XYToSL(start_point, &truck_point_s_l)) {
    AERROR << "Fail to project ADC to reference line when calculating path "
              "fallback. Straight forward path is generated";
    const double truck_heading = start_point.theta();
    double truck_traversed_x = truck_point_x;
    double truck_traversed_y = truck_point_y;
    const double max_s = 100.0;
    for (double s = 0; s < max_s; s += unit_s) {
      path_points.push_back(pnc::PointFactory::ToPathPoint(
        truck_traversed_x, truck_traversed_y, 0.0, s, truck_heading));
      truck_traversed_x += unit_s * std::cos(truck_heading);
      truck_traversed_y += unit_s * std::sin(truck_heading);
    }
  } else {
    const double truck_s = truck_point_s_l.s();
    const auto& truck_ref_point = 
        reference_line.GetReferencePoint(truck_point_x, truck_point_y);
    const double dx = truck_point_x - truck_ref_point.x();
    const double dy = truck_point_y - truck_ref_point.y();
    const double max_s = reference_line.length();
    for (double s = truck_s; s < max_s; s += unit_s) {
      const auto& ref_point = reference_line.GetReferencePoint(s);
      path_points.push_back(pnc::PointFactory::ToPathPoint(
        ref_point.x() + dx, ref_point.y() + dy, 0.0, s - truck_s,
        ref_point.theta(), ref_point.kappa(), ref_point.dkappa(), ref_point.ddkappa()));
    }
  }
  const auto& path_data = reference_line_info->mutable_path_data();
  path_data->set_planned_path(std::move(path_points));
  const double init_v = reference_line_info->planning_start_point().v();
  const double init_a = reference_line_info->planning_start_point().a();
  *reference_line_info->mutable_speed_data() = GenerateStopProfile(init_v, init_a);
  reference_line_info->set_drivable(true);
  reference_line_info->set_cost(FLAGS_fallback_reference_line_cost);
}

SpeedData Stage::GenerateStopProfile(const double init_speed,
                                     const double init_acc) {
  AERROR << "Slowing down the car within a constant deceleration with fallback "
            "stopping profile.";
  SpeedData speed_data;

  const double max_t = FLAGS_fallback_total_time;
  const double unit_t = FLAGS_fallback_time_unit;

  double pre_s = 0.0;
  double pre_v = init_speed;
  double acc = FLAGS_longitudinal_acceleration_lower_bound;  // default: -6.0

  speed_data.AppendSpeedPoint(0.0, 0.0, init_speed, init_acc, 0.0);
  for (double t = unit_t; t < max_t; t += unit_t) {
    double s = 0.0;
    double v = 0.0;
    s = std::fmax(pre_s,
                  pre_s + 0.5 * (pre_v + (pre_v + unit_t * acc)) * unit_t);
    v = std::fmax(0.0, pre_v + unit_t * acc);
    speed_data.AppendSpeedPoint(t, s, v, acc, 0.0);
    pre_s = s;
    pre_v = v;
  }
  return speed_data;
}

bool Stage::ProcessTaskOnReferenceLine(std::shared_ptr<ReferenceLineInfo> const reference_line_info, Frame* frame) {
  // if (!reference_line_info->drivable()) {
  //   return false;
  // }
  for (const auto& task_ptr : task_list_) {
    double start = pnc::Time::NowInSeconds();
    bool status = task_ptr->Process(reference_line_info, frame);
    double cost_time = (pnc::Time::NowInSeconds() - start) * 1000.0;
    AERROR << "Cost Time of Task " << task_ptr->name() << " is: " << cost_time << "ms.";
    RecordDebugInfo(reference_line_info, task_ptr->name(), cost_time);
    if (status == false) {
      AERROR << "Task " << task_ptr->name() << " Process Failed!";
      reference_line_info->set_drivable(false);
      reference_line_info->set_cost(std::numeric_limits<double>::infinity());
      return false;
    }
  }

  DiscretizedTrajectory trajectory;
  if (!reference_line_info->CombinePathAndSpeedProfile(&trajectory)) {
    AERROR << "Fail to aggregate planning trajectory.";
    reference_line_info->set_drivable(false);
    reference_line_info->set_cost(std::numeric_limits<double>::infinity());
    return false;
  }
  // if (!ConstraintChecker::ValidTrajectroy(trajectory)) {
  //   AERROR << "Current planning trajectory is not valid.";
  //   reference_line_info->set_drivable(false);
  //   reference_line_info->set_cost(std::numeric_limits<double>::infinity());
  //   return false;
  // }
  reference_line_info->set_trajectory(trajectory);
  reference_line_info->set_drivable(true);
  reference_line_info->set_trajectory_type(ADCTrajectory::NORMAL);
  return true;
}

bool Stage::ProcessTaskOnOpenSpace(Frame* frame) {

  for (const auto& task_ptr : task_list_) {
    bool status = task_ptr->Process(frame);
    if (status == false) {
      return false;
    }
  }
  return true;
}

void Stage::RecordDebugInfo(std::shared_ptr<ReferenceLineInfo> reference_line_info,
                            const std::string& name,
                            const double time_diff_ms) {

  auto ptr_latency_stats = reference_line_info->mutable_latency_stats();

  auto ptr_stats = ptr_latency_stats->add_task_stats();
  ptr_stats->set_name(name);
  ptr_stats->set_time_ms(time_diff_ms);
}

} // namespace planning
} // namespace deepway
