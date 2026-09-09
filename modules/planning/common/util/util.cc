/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/util/util.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {
namespace util {

int BuildStopDecision(
    const std::string& stop_wall_id, const double stop_line_s,
    const double stop_distance, Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (frame == nullptr) {
    AERROR << "frame ptr is nullptr";
    return -1;
  }
  if (reference_line_info == nullptr) {
    AERROR << "reference lint info ptr is nullptr";
    return -1;
  }

  // check
  // ADEBUG << "stop_line_s = " << stop_line_s;
  // ADEBUG << "stop_distance = " << stop_distance;
  const auto& reference_line = reference_line_info->reference_line();
  if (stop_line_s < 0 || stop_line_s > reference_line.length()) {
    AERROR << "stop_line_s[" << stop_line_s
           << "] is not on reference line, ref line length: "
           << reference_line.length();
    return -1;
  }

  // create virtual stop wall
  const auto* obstacle =
      frame->CreateStopObstacle(reference_line_info, stop_wall_id, stop_line_s);
  // ADEBUG << "obstacle->id() = " << obstacle->id();
  // ADEBUG << "obstacle->isVirtual() = " << obstacle->is_virtual();
  // ADEBUG << "obstacle->is_static() = " << obstacle->is_static();
  // ADEBUG << "perception_obstacle().position().x"
  //        << obstacle->perception_obstacle().position().x();
  // ADEBUG << "perception_obstacle().position().y"
  //        << obstacle->perception_obstacle().position().y();
  // ADEBUG << "perception_obstacle().heading = "
  //        << obstacle->perception_obstacle().heading();
  // ADEBUG << "perception_obstacle().velocity = "
  //        << obstacle->perception_obstacle().velocity().x();
  // ADEBUG << "perception_obstacle().length = "
  //        << obstacle->perception_obstacle().length();
  // ADEBUG << "perception_obstacle().width = "
  //        << obstacle->perception_obstacle().width();

  if (!obstacle) {
    AERROR << "Failed to create obstacle [" << stop_wall_id << "]";
    return -1;
  }
  const Obstacle* stop_wall = reference_line_info->AddObstacle(obstacle);
  if (!stop_wall) {
    AERROR << "Failed to add obstacle[" << stop_wall_id << "]";
    return -1;
  }
  // ADEBUG << "start_s = " << stop_wall->sl_boundary().start_s();
  // ADEBUG << "end_s = " << stop_wall->sl_boundary().end_s();
  // ADEBUG << "start_l = " << stop_wall->sl_boundary().start_l();
  // ADEBUG << "end_l = " << stop_wall->sl_boundary().end_l();
  // build stop decision
  const double stop_s = stop_line_s - stop_distance;
  // AINFO << "stop_s = " << stop_s;
  const auto& stop_point = reference_line.GetReferencePoint(stop_s);
  const double stop_heading = reference_line.GetReferencePoint(stop_s).theta();

  ObjectDecisionType stop;
  auto* stop_decision = stop.mutable_stop();
  stop_decision->set_distance_m(-stop_distance);
  stop_decision->set_stop_heading(stop_heading);
  stop_decision->mutable_stop_point()->set_x(stop_point.x());
  stop_decision->mutable_stop_point()->set_y(stop_point.y());
  stop_decision->mutable_stop_point()->set_z(0.0);
  auto* path_decision = reference_line_info->path_decision();
  path_decision->SetLongitudinalDecision(stop_wall->id(), stop);
  return 0;
}

int BuildStopDecision(
    const Obstacle* obstacle, const double stop_line_s,
    const double stop_distance,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  const Obstacle* stop_wall = reference_line_info->AddObstacle(obstacle);
  if (!stop_wall) {
    AERROR << "Failed to add obstacle";
    return -1;
  }
  const double stop_s = stop_line_s - stop_distance;
  // AINFO << "stop_s = " << stop_s;
  const auto& stop_point =
      reference_line_info->reference_line().GetReferencePoint(stop_s);

  ObjectDecisionType stop;
  auto* stop_decision = stop.mutable_stop();
  stop_decision->set_distance_m(-stop_distance);
  stop_decision->set_stop_heading(stop_point.theta());
  stop_decision->mutable_stop_point()->set_x(stop_point.x());
  stop_decision->mutable_stop_point()->set_y(stop_point.y());
  stop_decision->mutable_stop_point()->set_z(0.0);
  auto* path_decision = reference_line_info->path_decision();
  path_decision->SetLongitudinalDecision(stop_wall->id(), stop);
  return 0;
}

double GetEgoStopDeceleration(const double front_edge_s,
                              const double stop_line_s) {
  double speed = pnc::TruckStateProvider::speed();
  const double max_stop_speed = pnc::TruckConfigProvider::GetConfig()
                                    .tractor_config()
                                    .max_abs_speed_when_stopped();
  if (speed < max_stop_speed) {
    return 0.0;
  }

  double stop_distance = 0.0;
  if (stop_line_s > front_edge_s) {
    stop_distance = stop_line_s - front_edge_s;
  }
  if (stop_distance < pnc::kMathEpsilon) {
    return std::numeric_limits<double>::infinity();
  }
  return (speed * speed) / (2 * stop_distance);
}

bool CanStopBeforeStopLine(const double front_edge_s, const double stop_line_s,
                           const double init_v, const double init_a,
                           const double min_jerk, const double min_acc) {
  double stop_distance = stop_line_s - front_edge_s;
  if (stop_distance < pnc::kMathEpsilon) {
    return false;
  }

  const double max_stop_speed = pnc::TruckConfigProvider::GetConfig()
                                    .tractor_config()
                                    .max_abs_speed_when_stopped();
  if (init_v < max_stop_speed) {
    return true;
  }

  if (std::abs(min_acc) < pnc::kMathEpsilon ||
      std::abs(min_jerk) < pnc::kMathEpsilon) {
    return false;
  }
  if (init_a <= min_acc) {
    // slow down with min_acc
    double s = -(init_v * init_v) / (2 * min_acc);
    ADEBUG << "init_a: " << init_a << ", s: " << s;
    return s < stop_distance;
  } else {
    double t_1 = (min_acc - init_a) / min_jerk;
    double v_1 = init_v + init_a * t_1 + min_jerk * t_1 * t_1 / 2;
    ADEBUG << "t_1: " << t_1 << ", v_1: " << v_1;
    if (v_1 < 0.0) {
      double t_2 =
          (-init_a - std::sqrt(init_a * init_a - 2 * min_jerk * init_v)) /
          min_jerk;  // time from init_v to zero
      double s_2 = init_v * t_2 + init_a * t_2 * t_2 / 2 +
                   min_jerk * t_2 * t_2 * t_2 / 6;
      ADEBUG << "t_2: " << t_2 << ", s_2: " << s_2;
      return s_2 < stop_distance;
    } else {
      double s_1 = init_v * t_1 + init_a * t_1 * t_1 / 2 +
                   min_jerk * t_1 * t_1 * t_1 / 6;
      double s_3 = -(v_1 * v_1) / (2 * min_acc);
      ADEBUG << "s_1: " << s_1 << ", s_3: " << s_3 << ", s: " << s_1 + s_3;
      return (s_1 + s_3) < stop_distance;
    }
  }
  return true;
}

}  // namespace util
}  // namespace planning
}  // namespace deepway