/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <limits>

#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "tasks/deciders/speed_decider/dp_st_cost.h"


namespace deepway {
namespace planning {
namespace {
  constexpr double kInf = std::numeric_limits<double>::infinity();
}

using BoundaryType = STBoundary::BoundaryType;

DpStCost::DpStCost(const double unit_t,
                   const double total_t, 
                   const double total_s, 
                   const IndexedObstacles& obstacles, 
                   const pnc::TrajectoryPoint& init_point)
    : obstacles_(obstacles),
      init_point_(init_point), 
      unit_t_(unit_t),
      total_t_(total_t),
      total_s_(total_s) {
  int index = 0;
  for (const auto& obstacle : obstacles.Items()) {
    boundary_map_[obstacle->st_boundary().id()] = index++;
  }

  AddToKeepClearRange(obstacles);

  const uint32_t dimension_t = 
      static_cast<uint32_t>(std::ceil(total_t_ / static_cast<double>(unit_t_)))
      + 1;

  boundary_cost_.resize(obstacles.Items().size());
  for (auto& vec : boundary_cost_) {
    vec.resize(dimension_t, std::make_pair(-1.0, -1.0));
  }
  accel_cost_.fill(-1.0);
  jerk_cost_.fill(-1.0);
}

void DpStCost::AddToKeepClearRange(const IndexedObstacles& obstacles) {
  for (const auto& obstacle : obstacles.Items()) {
    if (obstacle->st_boundary().IsEmpty()) {
      continue;
    }
    if (obstacle->st_boundary().boundary_type() != BoundaryType::KEEP_CLEAR) {
      continue;
    }
    double start_s = obstacle->st_boundary().min_s();
    double end_s = obstacle->st_boundary().max_s();
    keep_clear_range_.emplace_back(start_s, end_s);
  }
  SortAndMergeRange(&keep_clear_range_);
}

void DpStCost::SortAndMergeRange(
    std::vector<std::pair<double, double>>* keep_clear_range) {
  if (!keep_clear_range || keep_clear_range->empty()) {
    return;
  }
  std::sort(keep_clear_range->begin(), keep_clear_range->end());
  size_t i = 0;
  size_t j = i + 1;
  while (j < keep_clear_range->size()) {
    if (keep_clear_range->at(i).second < keep_clear_range->at(i).first) {
      ++i;
      ++j;
    } else {
      keep_clear_range->at(i).second = std::max(keep_clear_range->at(i).second,
                                                keep_clear_range->at(j).second);
      ++j;
    }
  }
  keep_clear_range->resize(i + 1);
}

bool DpStCost::InKeepClearRange(double s) const {
  for (const auto& p : keep_clear_range_) {
    if (p.first <= s && p.second >= s) {
      return true;
    }
  }
  return false;
}

// 障碍物cost
double DpStCost::GetObstacleCost(const StGraphPoint& st_graph_point) {

  double thw = FLAGS_longitudinal_follow_time_gap;
  double safe_distance = FLAGS_longitudinal_safe_distance;

  // TODO：参数需要从proto读取
  static constexpr double obstalce_weight = 1.0;
  static constexpr double default_obstacle_cost = 1e4;

  static constexpr double kOvertakeTimeBuffer = 3.0;    // in seconds
  static constexpr double kMinOvertakeDistance = 10.0;  // in meters
  // static constexpr double kDpSafetyDistance = 20.0;     // in meters
  // static constexpr double kDpSafetyTimeBuffer = 3.0;    // in meters

  const double s = st_graph_point.point().s();
  const double t = st_graph_point.point().t();

  double cost = 0.0;

  double thw_ratio = pnc::lerp(0.0, 0.0, 1.0, 3.0, t);
  thw_ratio = pnc::Clamp(thw_ratio, 0.0, 1.0);

  for (const auto* obstacle : obstacles_.Items()) {
    // 交通灯
    if (obstacle->is_virtual()) {
      thw = 0.0;
      safe_distance = 1.0;
    }
    // TODO: 这个stop的是否放开
    // if (obstacle->longitudinal_decision().has_stop()) {
    //   ADEBUG << "id " << obstacle->id() << " has stop";
    //   continue;
    // }

    auto boundary = obstacle->st_boundary();
    double obs_speed = 
        obstacle->speed() * std::cos(obstacle->perception_obstacle().heading());

    if (boundary.min_s() > FLAGS_speed_lon_decision_horizon) {
      continue;
    }
    if (t < boundary.min_t() || t > boundary.max_t()) {
      continue;
    }
    if (boundary.IsPointInBoundary(st_graph_point.point())) {
      return kInf;
    }

    double s_upper = 0.0;
    double s_lower = 0.0;

    int boundary_index = boundary_map_[boundary.id()];
    if (boundary_cost_[boundary_index][st_graph_point.index_t()].first < 0.0) {
      boundary.GetBoundarySRange(t, s_lower, s_upper);
      boundary_cost_[boundary_index][st_graph_point.index_t()] = 
          std::make_pair(s_upper, s_lower);
    } else {
      s_upper = boundary_cost_[boundary_index][st_graph_point.index_t()].first;
      s_lower = boundary_cost_[boundary_index][st_graph_point.index_t()].second;
    }

    double curr_speed = init_point_.v();
    if (st_graph_point.pre_point() != nullptr) {
      curr_speed = 
          (st_graph_point.point().s() - st_graph_point.pre_point()->point().s()) / unit_t_;
    }
    if (obstacle->is_virtual() && 
        t == FLAGS_trajectory_time_length && 
        curr_speed > obs_speed + 1.0) {
      // ADEBUG << "终端速度超过静止障碍物速度，发生碰撞";
      return kInf;
    }
    if (s < s_lower) {
      const double follow_distance_s = curr_speed * thw * thw_ratio + safe_distance;
      // ADEBUG << "s, follow_distance_s, s_lower: " 
      //        << s << ", "
      //        << follow_distance_s << ", "
      //        << s_lower;
      // ADEBUG << "curr_speed, obs_speed: " 
      //        << curr_speed << ", "
      //        << obs_speed;
      if (s + follow_distance_s < s_lower) {
        continue;
      } else if (curr_speed < obs_speed) {
        continue;
      } else {
        auto s_diff = s + follow_distance_s - s_lower;
        cost += obstalce_weight * default_obstacle_cost * s_diff * s_diff;
      }
    } else if (s > s_upper) {
      const double overtake_distance_s = 
          std::fmax(std::fmax(init_point_.v(), obs_speed) * kOvertakeTimeBuffer, 
                    kMinOvertakeDistance);
      if (s > s_upper + overtake_distance_s) {
        continue;
      } else {
        auto s_diff = overtake_distance_s + s_upper - s;
        cost += obstalce_weight * default_obstacle_cost * s_diff * s_diff;
      }
    }
  }
  return cost * unit_t_;
}

// 空间潜在cost
double DpStCost::GetSpatialPotentialCost(const StGraphPoint& st_graph_point) {
  // TODO：参数需要从proto读取
  static constexpr double spatial_potential_penalty = 0.0; // 1.0e2
  return (total_s_ - st_graph_point.point().s()) * spatial_potential_penalty;
}

// 参考cost
double DpStCost::GetReferenceCost(const STPoint& point,
                                  const STPoint& reference_point) const {
  // TODO：参数需要从proto读取
  static constexpr double reference_weight = 0.0;
  return reference_weight * (point.s() - reference_point.s()) * 
         (point.s() - reference_point.s()) * unit_t_;
}

// 速度cost
double DpStCost::GetSpeedCost(const STPoint& first, 
                              const STPoint& second,
                              const double speed_limit,
                              const double cruise_speed) const {
  // TODO：参数需要从proto读取
  static constexpr double keep_clear_low_speed_penalty = 10.0;
  static constexpr double default_speed_cost = 1.0e3;
  static constexpr double exceed_speed_penalty = 1.0e3;
  static constexpr double low_speed_penalty = 10.0;
  static constexpr double reference_speed_penalty = 10.0;

  double cost = 0.0;
  const double speed = (second.s() - first.s()) / unit_t_;
  if (speed < 0) {
    return kInf;
  }

  // 大于速度限制的要进行剪枝，否则会导致优化与粗解的差别过大
  if (init_point_.v() < (speed_limit + 1 / 3.6) && 
      speed > (speed_limit + 1 / 3.6)) {
    return kInf;
  }

  const double max_adc_stop_speed = pnc::TruckConfigProvider::GetConfig()
                                    .tractor_config()
                                    .max_abs_speed_when_stopped();
  if (speed < max_adc_stop_speed && InKeepClearRange(second.s())) {
    cost += keep_clear_low_speed_penalty * unit_t_ * default_speed_cost;
    // ADEBUG << "cost-keep_clear_low_speed: " << cost;
  }

  double det_speed = (speed - speed_limit)  / speed_limit;
  if (det_speed > 0) {
    cost += exceed_speed_penalty * default_speed_cost * (det_speed * det_speed) * unit_t_;
    // ADEBUG << "cost-exceed_speed: " << cost;
  } else if (det_speed < 0) {
    cost += low_speed_penalty * default_speed_cost * (-det_speed) * unit_t_;
    // ADEBUG << "cost-low_speed: " << cost;
  }

  // TODO: google flags
  static constexpr double kEnableDpReferenceSpeed = true;
  if (kEnableDpReferenceSpeed) {
    double diff_speed = speed - cruise_speed;
    cost += reference_speed_penalty * default_speed_cost * fabs(diff_speed) * unit_t_;
    // ADEBUG << "cost-reference_speed: " << cost;
  }

  return cost;

}

// 加速度cost
double DpStCost::GetAccelCost(const double accel) {
  double cost = 0.0;
  static constexpr double kEpsilon = 0.1;
  static constexpr size_t kShift = 100;
  const size_t accel_key = static_cast<size_t>(accel / kEpsilon + 0.5 + kShift);
  if (accel_key >= accel_cost_.size()) {
    return kInf;
  }

  if (accel_cost_.at(accel_key) < 0.0) {
    const double accel_sq = accel * accel;
    // TODO: google flags
    double max_acc = FLAGS_longitudinal_acceleration_upper_bound;
    double max_dec = -3.0;
    double accel_penalty = 1.0;
    double decel_penalty = 1.0;

    if (accel > 0.0) {
      cost = accel_penalty * accel_sq;
    } else {
      cost = decel_penalty * accel_sq;
    }
    cost += accel_sq * decel_penalty * decel_penalty / 
              (1 + std::exp(1.0 * (accel - max_dec))) +
            accel_sq * accel_penalty * accel_penalty /
              (1 + std::exp(-1.0 * (accel - max_acc)));
    accel_cost_.at(accel_key) = cost;
  } else {
    cost = accel_cost_.at(accel_key);
  }
  return cost * unit_t_;
}

double DpStCost::GetAccelCostByTwoPoints(const double pre_speed, 
                                         const STPoint& pre_point,
                                         const STPoint& curr_point) {
  double curr_speed = (curr_point.s() - pre_point.s()) / unit_t_;
  double accel = (curr_speed - pre_speed) / unit_t_;
  return GetAccelCost(accel);
}

double DpStCost::GetAccelCostByThreePoints(const STPoint& first, 
                                           const STPoint& second,
                                           const STPoint& third) {
  double accel = (first.s() + third.s() - 2 * second.s()) / (unit_t_ * unit_t_);
  return GetAccelCost(accel);
}

// jerk cost
double DpStCost::GetJerkCost(const double jerk) {
  // TODO：参数需要从proto读取
  static constexpr double positive_jerk_coeff = 1.0;
  static constexpr double negative_jerk_coeff = 1.0;

  double cost = 0.0;
  static constexpr double kEpsilon = 0.1;
  static constexpr size_t kShift = 200;
  const size_t jerk_key = static_cast<size_t>(jerk / kEpsilon + 0.5 + kShift);
  if (jerk_key >= jerk_cost_.size()) {
    return kInf;
  }

  if (jerk_cost_.at(jerk_key) < 0.0) {
    double jerk_sq = jerk * jerk;
    if (jerk > 0) {
      cost = positive_jerk_coeff * jerk_sq * unit_t_;
    } else {
      cost = negative_jerk_coeff * jerk_sq * unit_t_;
    }
    jerk_cost_.at(jerk_key) = cost;
  } else {
    cost = jerk_cost_.at(jerk_key);
  }
  // TODO: normalize to unit_t_
  return cost;
}

double DpStCost::GetJerkCostByTwoPoints(const double pre_speed, 
                                        const double pre_acc,
                                        const STPoint& pre_point,
                                        const STPoint& curr_point) {
  const double curr_speed = (curr_point.s() - pre_point.s()) / unit_t_;
  const double curr_accel = (curr_speed - pre_speed) / unit_t_;
  const double jerk = (curr_accel - pre_acc) / unit_t_;
  return GetJerkCost(jerk);
}

double DpStCost::GetJerkCostByThreePoints(const double first_speed,
                                          const STPoint& first,
                                          const STPoint& second,
                                          const STPoint& third) {
  const double pre_speed = (second.s() - first.s()) / unit_t_;
  const double pre_acc = (pre_speed - first_speed) / unit_t_;
  const double curr_speed = (third.s() - second.s()) / unit_t_;
  const double curr_acc = (curr_speed - pre_speed) / unit_t_;
  const double jerk = (curr_acc - pre_acc) / unit_t_;
  return GetJerkCost(jerk);
}

double DpStCost::GetJerkCostByFourPoints(const STPoint& first, 
                                         const STPoint& second,
                                         const STPoint& third, 
                                         const STPoint& fourth) {
  double jerk = (fourth.s() - 3 * third.s() + 3 * second.s() - first.s()) /
                (unit_t_ * unit_t_ * unit_t_);
  return GetJerkCost(jerk);
}


} // namespace planning
} // namespace deepway