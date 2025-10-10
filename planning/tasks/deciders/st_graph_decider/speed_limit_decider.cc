/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "tasks/deciders/st_graph_decider/speed_limit_decider.h"

#include <cmath>
#include <limits>

#include "common/math/math_utils.h"
#include "common/math/vec2d.h"
#include "common/filter/mean_filter.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

SpeedLimitDecider::SpeedLimitDecider(
    const StGraphDeciderConfig& st_graph_config,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info, Frame* const frame,
    const std::shared_ptr<PlanningInternal>& internal)
    : st_graph_config_(st_graph_config),
      reference_line_info_(reference_line_info),
      frame_(frame),
      internal_(internal) {}

bool SpeedLimitDecider::GetSpeedLimit(SpeedLimit* const speed_limit) {
  const auto& reference_line = reference_line_info_->reference_line();
  const auto& planned_path = 
      reference_line_info_->path_data().planned_path();
  const auto& frenet_points = 
      reference_line_info_->path_data().frenet_points();
  const pnc::TruckConfig& truck_config = pnc::TruckConfigProvider::GetConfig();

  const auto& steer_info = frame_->GetSteerInfo();
  double steer_ratio = truck_config.tractor_config().steer_ratio();
  double wheel_base = truck_config.tractor_config().wheel_base();
  double steer_angle = steer_info.steer_angle_actual() / steer_ratio;
  double steer_radius = wheel_base / (std::fabs(steer_angle) + 1e-6);
  steer_radius = pnc::Clamp(steer_radius, 10.0, 1e4);

  if (planned_path.empty() || frenet_points.empty()) {
    AERROR << "planned_path or frenet_points empty";
    return false;
  }

  if (st_graph_config_.enable_preview_speed_limit()) {
    int num = static_cast<int>(planned_path.back().s() /
              st_graph_config_.preveiw_speed_limit_delta_s());
    num = std::max(num, 1);
    sliding_window_size_ = static_cast<int>(static_cast<int>(planned_path.size()) / num);
    // ADEBUG << "sliding window size: " << sliding_window_size_;
    index_q_.clear();
    mean_filter_sum_ = 0.0;
  }

  double max_kappa = 0.0;
  for (size_t i = 0; i < frenet_points.size(); ++i) {
    max_kappa = std::max(std::fabs(planned_path.at(i).kappa()), max_kappa);
  }
  max_kappa = std::max(max_kappa, st_graph_config_.minimal_kappa());
  double min_radius = 1 / max_kappa;
  min_radius = std::max(min_radius, 10.0);
  double max_centric_acceleration_limit = CalMaxCentricAccelerationLimit(min_radius);
  double max_centric_acceleration_limit_by_steer_angle = CalMaxCentricAccelerationLimit(steer_radius);
  ADEBUG << "max_centric_acceleration_limit, max_centric_acceleration_limit_by_steer_angle: " 
         << max_centric_acceleration_limit << ", "
         << max_centric_acceleration_limit_by_steer_angle;
  
  max_centric_acceleration_limit = std::fmin(max_centric_acceleration_limit, 
                                             max_centric_acceleration_limit_by_steer_angle);

  for (size_t i = 0; i < frenet_points.size(); ++i) {
    double frenet_point_s = frenet_points.at(i).s();
    // speed limit from map
    double speed_limit_from_reference_line = 120.0 / 3.6;
    if (FLAGS_enable_map_speed_limit &&
      (internal_->planning_status().platooning_status().pattern_type() != PatternType::PLATOON ||
       internal_->planning_status().platooning_status().platoon_mode() != PlatoonMode::FOLLOW_MODE)) {
      if (!reference_line.GetSpeedLimitFromS(frenet_point_s,
                                           &speed_limit_from_reference_line)) {
        AERROR << "Error in get frenet points speed limit";
        return false;
      }
    }
    // ADEBUG << "final speed limit in " << planned_path.at(i).s() <<" m";
    // ADEBUG << "speed_limit_from_reference_line: " << speed_limit_from_reference_line;

    // speed limit from centripetal acc
    double speed_limit_from_centripetal_acc = speed_limit_from_reference_line;
    double cal_kappa = planned_path.at(i).kappa();
    if (st_graph_config_.enable_preview_speed_limit()) {
     cal_kappa = MaxKappaInSlidingWindow(planned_path, static_cast<int>(i));
    //  cal_kappa = MeanKappaInSlidingWindow(planned_path, i);
    }
    if (std::fabs(cal_kappa) > st_graph_config_.minimal_kappa()) {
        speed_limit_from_centripetal_acc =
            std::sqrt(max_centric_acceleration_limit /
                      std::fabs(cal_kappa));
        speed_limit_from_centripetal_acc =
            std::max(7.2 / 3.6, speed_limit_from_centripetal_acc);
    }
    // ADEBUG <<"std::fabs(planned_path.at(" << i << ").kappa() is: " <<std::fabs(planned_path.at(i).kappa());
    // ADEBUG << "cal_kappa: " << cal_kappa;
    // ADEBUG << "speed_limit_from_centripetal_acc: " << speed_limit_from_centripetal_acc;
    
    //speed limit from nudge

    double speed_limit_from_nudge = std::numeric_limits<double>::max();
    auto path_decision = reference_line_info_->path_decision();
    for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
      if(obstacle_ptr->is_virtual()) {
        // ADEBUG << "obstacle: " << obstacle_ptr->id() << " is virtual";
        continue;
      }
      if(!obstacle_ptr->lateral_decision().has_nudge()) {
        continue;
      }
      double veh_rear_axle_to_front = 
          truck_config.tractor_config().wheel_base() + 
          truck_config.tractor_config().front_overhang_length();

      double veh_front_s = frenet_point_s + veh_rear_axle_to_front;
      double veh_rear_axle_to_back = 
          truck_config.tractor_config().back_overhang_length();
      
      if (frame_->truck_state().trailer_jointed()) {
        veh_rear_axle_to_back = truck_config.tractor_rear_axle_to_hitch() - 
                                truck_config.trailer_config().wheel_base() - 
                                truck_config.trailer_config().back_overhang_length();
      }
      double veh_back_s = frenet_point_s - veh_rear_axle_to_back;
      double obs_front_s = obstacle_ptr->sl_boundary().end_s();
      double obs_back_s = obstacle_ptr->sl_boundary().start_s();
      if (veh_front_s < obs_back_s || veh_back_s > obs_front_s) {
        continue;
      }
      double nudge_speed_ratio = 1.0;
      if (obstacle_ptr->is_static()) {
        nudge_speed_ratio =
            st_graph_config_.static_obs_nudge_speed_ratio();
      } else {
        nudge_speed_ratio = 
            st_graph_config_.dynamic_obs_nudge_speed_ratio();
      }
      speed_limit_from_nudge =
          nudge_speed_ratio * speed_limit_from_reference_line;
      break;
    }      
    double current_speed_limit = 0.0;
    if (st_graph_config_.enable_nudge_slow_down()) {
      current_speed_limit = 
          std::fmax(st_graph_config_.lowest_speed(), 
                    std::min({speed_limit_from_nudge,
                             speed_limit_from_centripetal_acc,
                             speed_limit_from_reference_line}));
    } else {
        current_speed_limit = 
          std::fmax(st_graph_config_.lowest_speed(), 
                    std::min({speed_limit_from_centripetal_acc,
                             speed_limit_from_reference_line}));
    }
    speed_limit->AppendSpeedLimit(planned_path.at(i).s(), current_speed_limit);
    // ADEBUG << "speed_limit_from_nudge: " << speed_limit_from_nudge;

    // ADEBUG << "final speed limit in " << planned_path.at(i).s() <<" m, is " << current_speed_limit;
  }
  return true;
}

double SpeedLimitDecider::MaxKappaInSlidingWindow(
    const std::vector<pnc::PathPoint>& planned_path, const int i) {
  int k = sliding_window_size_;
  if (i > planned_path.size() - k) {
    if (index_q_.empty()) {
      return planned_path.at(i).kappa();
    }

    return planned_path[index_q_.front()].kappa();
  }

  while (!index_q_.empty() && index_q_.front() < i) {
    index_q_.pop_front();
  }
  if (index_q_.empty()) {
    for (int j = i; j < i + k; ++j) {
      if (j >= planned_path.size()) {
        break;
      }
      while (!index_q_.empty() &&
               std::fabs(planned_path[j].kappa()) >=
                   std::fabs(planned_path[index_q_.back()].kappa())) {
        index_q_.pop_back();
      }
      index_q_.push_back(j);
    }

  } else if ((i + k - 1) < static_cast<int>(planned_path.size()) &&
             std::fabs(planned_path[i + k - 1].kappa()) >=
             std::fabs(planned_path[index_q_.front()].kappa())) {
    index_q_.push_front(i + k - 1);
  }

  if (index_q_.empty()) {
    return planned_path.at(i).kappa();
  }

  return planned_path[index_q_.front()].kappa();
}

double SpeedLimitDecider::MeanKappaInSlidingWindow(
    const std::vector<pnc::PathPoint>& planned_path, const int i) {
  int k = sliding_window_size_;
  if (i == 0) {
    for (int j = 0; j < k; ++j) {
      mean_filter_sum_ += std::fabs(planned_path[j].kappa());
    }
    return mean_filter_sum_ / k;
  }
  if (i > planned_path.size() - k) {
    mean_filter_sum_ -= std::fabs(planned_path[i - 1].kappa());

    return mean_filter_sum_ / static_cast<double>((static_cast<int>(planned_path.size()) - i));
  }
  mean_filter_sum_ += std::fabs(planned_path[i + k - 1].kappa());
  mean_filter_sum_ -= std::fabs(planned_path[i- 1].kappa());
  return mean_filter_sum_ / k;
  

}

double SpeedLimitDecider::CalMaxCentricAccelerationLimit(const double min_radius) {
  double max_lat_acc = st_graph_config_.max_centric_acceleration_limit();  // 1.0
  if (min_radius >= 250.0) {
    max_lat_acc = max_lat_acc * 1.0;
  } else if (min_radius >= 50.0 && min_radius < 250.0) {
    max_lat_acc = max_lat_acc * (1.0 - ((250 - min_radius) / 100) * 0.1); // 1~0.8
  } else if (min_radius >= 10.0 && min_radius < 50.0) {
    max_lat_acc = max_lat_acc * (0.1 + 0.7 * (min_radius - 10) / (50 - 10)); // 0.8~0.1
  } else {
    max_lat_acc = max_lat_acc * 0.1;
  }
  max_lat_acc = pnc::Clamp(max_lat_acc, 
                           0.2 * st_graph_config_.max_centric_acceleration_limit(), 
                           st_graph_config_.max_centric_acceleration_limit());
  return max_lat_acc;
}

} // namespace planning
} // namespace deepway
