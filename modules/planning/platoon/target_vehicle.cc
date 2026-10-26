/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/target_vehicle.h"
#include "common/util/coordinate.h"
#include "common/third_party/dubins/dubins.h"
#include "common/truck_config/truck_config_provider.h"
#include "pnc_map/pure_pursuite_controller.h"
#include "pnc_map/data_pool.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/gflags/global_gflags.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {

namespace {
  constexpr double kRetainLength = 50.0;
  using SXYPoint = TargetVehicle::SXYPoint;

// 选领航车优先挑大车（卡车/挂车/工程车/大巴）。
bool IsHeavyVehicleSubType(pnc::PerceptionObstacle::SubType sub_type) {
  switch (sub_type) {
    case pnc::PerceptionObstacle::ST_LIGHT_TRUCK:
    case pnc::PerceptionObstacle::ST_TOW_TRUCK:
    case pnc::PerceptionObstacle::ST_TRAILER:
    case pnc::PerceptionObstacle::ST_FREIGHT_HAULER:
    case pnc::PerceptionObstacle::ST_ENGINEERING_TRUCK:
    case pnc::PerceptionObstacle::ST_FIRE_ENGINE:
    case pnc::PerceptionObstacle::ST_BUS:
      return true;
    default:
      return false;
  }
}
}

void TargetVehicle::UpdateInfo(std::list<ReferenceLine>& reference_lines,
                   const std::vector<const Obstacle*>& obstacles) {
  if (obstacles.empty()) {
    Reset();
    return;
  }

  reference_line_ = ReferenceLine();
  ego_ref_line_ = nullptr;

  obstacles_.assign(obstacles.begin(), obstacles.end());
  ego_pos_ = pnc::Vec2d(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
  ego_heading_ = pnc::TruckStateProvider::tractor_heading();

  ego_localize_pose_ = pnc::TruckStateProvider::localize_pose();

  CheckIsOnHighway();
  
  if (!ChooseTargetVehicle(reference_lines)) {
    ADEBUG << "Cannot find target vehicle";
    Reset();
    return;
  }
  
  set_target_vehicle();
  set_history_trajectory();
  set_prediction_trajectory();
  GenerateReferenceLine(&reference_lines);

  return;
}

bool TargetVehicle::ChooseTargetVehicle(
    const std::list<ReferenceLine>& reference_lines) {
  if (!FLAGS_use_lane_center_line_follow_social_vehicle ||
      !FindEgoReferenceLine(reference_lines)) {
    FindTargetVehicleByPosition();
  } else {
    FindTargetVehicleByLane();
  }

  if (target_vehicle_ == nullptr) {
    return false;
  }

  return true;
}

bool TargetVehicle::FindEgoReferenceLine(
    const std::list<ReferenceLine>& reference_lines) {
  if (reference_lines.empty()) {
    return false;
  }

  std::string ego_lane_id = "";
  double min_dis = std::numeric_limits<double>::max();

  pnc::SLPoint truck_sl;
  for (const auto& reference_line : reference_lines) {
    if (reference_line.platoon_property().type ==
            planning::PlatooningRefLineProperty::Type::
                LEADING_VEHICLE_CRUISE_PATH ||
        reference_line.platoon_property().type ==
            planning::PlatooningRefLineProperty::Type::
                LEADING_VEHICLE_LANE_CHANGE_PATH) {
      continue;
    }
    if (!reference_line.XYToSL(ego_pos_, &truck_sl)) {
      continue;
    }
    if (truck_sl.s() < reference_line.reference_points().front().s() ||
        truck_sl.s() > reference_line.reference_points().back().s()) {
      continue;
    }
    if (std::fabs(truck_sl.l()) < min_dis &&
        std::fabs(std::fabs(truck_sl.l()) - min_dis) > 0.1) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id = reference_line.id();
    }
  }

  if (ego_lane_id == "" || min_dis > 1.8) {
    return false;
  }

  for (const auto& reference_line : reference_lines) {
    if (ego_lane_id == reference_line.id()) {
      ego_ref_line_ = &reference_line;
      return true;
    }
  }

  return false;
}

void TargetVehicle::FindTargetVehicleByPosition() {
  double min_cost = std::numeric_limits<double>::max();
  target_vehicle_ = nullptr;

  constexpr double kWeightLonDistance = 1.0;
  constexpr double kWeightLatDistance = 40.0;
  constexpr double kWeightHeading = 1.0;
  constexpr double kLonDistanceThres = 10.0;
  constexpr double kLatDistanceThres = 20.0;
  constexpr double kHeadingThres = 100.0;

  for (const auto& obstacle : obstacles_) {
    ADEBUG << "obs[" << obstacle->id()
           << "], type: " << obstacle->perception_obstacle().type()
           << ", sub_type: " << obstacle->perception_obstacle().sub_type();
    // 仅多边形目标没有 box，不当跟随目标
    if (obstacle->is_occ() ||
        obstacle->perception_obstacle().type() !=
            pnc::PerceptionObstacle::Type::PerceptionObstacle_Type_VEHICLE) {
      continue;
    }
    double obs_x = obstacle->perception_obstacle().position().x();
    double obs_y = obstacle->perception_obstacle().position().y();
    double obs_heading = obstacle->perception_obstacle().heading();

    if (FLAGS_use_utm_coordinate) {
      pnc::TransformLocalToVehicleCoord(ego_pos_.x(), ego_pos_.y(),
                                        ego_heading_, &obs_x, &obs_y,
                                        &obs_heading);
    }
    obs_heading = obs_heading * 180 / M_PI;
    ADEBUG << "obs[" << obstacle->id() << "], obs_x: " << obs_x
           << ", obs_y: " << obs_y << ", obs_heading: " << obs_heading;
    if (obs_x < kLonDistanceThres || std::fabs(obs_y) > kLatDistanceThres ||
        std::fabs(obs_heading) > kHeadingThres) {
      continue;
    }
    double type_cost = 0.0;
    if (!IsHeavyVehicleSubType(obstacle->perception_obstacle().sub_type())) {
      type_cost = 1e6;
    }
    double target_change_cost = 0.0;
    if (target_id_ != "" && obstacle->id() != target_id_) {
      target_change_cost = 1e3;
    }
    double cost = kWeightLonDistance * obs_x +
                  kWeightLatDistance * std::fabs(obs_y) +
                  kWeightHeading * std::fabs(obs_heading) + type_cost +
                  target_change_cost;
    ADEBUG << "cost: " << cost;
    if (cost < min_cost) {
      min_cost = cost;
      target_vehicle_ = obstacle;
    }
  }
  if (target_vehicle_) {
    ADEBUG << "found target vehicle, obs id: " << target_vehicle_->id()
           << ", min_cost: " << min_cost;
  }
}

void TargetVehicle::FindTargetVehicleByLane() {
  if (ego_ref_line_ == nullptr) {
    return;
  }
  double min_dist = std::numeric_limits<double>::max();
  target_vehicle_ = nullptr;

  constexpr double kLonDistanceThres = 10.0;
  constexpr double kLatDistanceThres = 1.2;
  constexpr double kHeadingThres = 45.0;
  constexpr double kLatEnterThres = 0.6;

  pnc::SLPoint ego_sl, obs_sl;
  ego_ref_line_->XYToSL(ego_pos_, &ego_sl);
  for (const auto& obstacle : obstacles_) {
    if (obstacle->is_occ() ||
        obstacle->perception_obstacle().type() !=
            pnc::PerceptionObstacle::Type::PerceptionObstacle_Type_VEHICLE) {
      continue;
    }
    double obs_x = obstacle->perception_obstacle().position().x();
    double obs_y = obstacle->perception_obstacle().position().y();
    double obs_heading = obstacle->perception_obstacle().heading();
    ego_ref_line_->XYToSL({obs_x, obs_y}, &obs_sl);
    auto ref_point = ego_ref_line_->GetReferencePoint(obs_sl.s());
    double heading_diff_to_ref_line =
        (obs_heading - ref_point.theta()) * 180 / M_PI;
    double lon_dist_to_ego = obs_sl.s() - ego_sl.s();
    double lat_dist_to_ref_line = obs_sl.l();
    ADEBUG << "obs[" << obstacle->id()
           << "], lon_dist_to_ego: " << lon_dist_to_ego
           << ", lat_dist_to_ref_line: " << lat_dist_to_ref_line
           << ", heading_diff_to_ref_line: " << heading_diff_to_ref_line;
    if (std::fabs(lat_dist_to_ref_line) > kLatDistanceThres ||
        lon_dist_to_ego < kLonDistanceThres ||
        std::fabs(heading_diff_to_ref_line) > kHeadingThres) {
      continue;
    }
    if (obstacle->id() != target_id_ &&
        std::fabs(lat_dist_to_ref_line) > kLatEnterThres) {
      continue;
    }
    if (lon_dist_to_ego < min_dist) {
      min_dist = lon_dist_to_ego;
      target_vehicle_ = obstacle;
    }
  } 
}

void TargetVehicle::set_target_vehicle() {
  if (target_vehicle_ == nullptr) {
    return;
  }

  double target_x = target_vehicle_->perception_obstacle().position().x();
  double target_y = target_vehicle_->perception_obstacle().position().y();
  double target_heading = target_vehicle_->perception_obstacle().heading();
  target_localize_.set_x(target_x);
  target_localize_.set_y(target_y);
  target_localize_.set_theta(target_heading);

  has_target_vehicle_ = true;
  last_target_id_ = target_id_;
  target_id_ = target_vehicle_->id();
  ADEBUG << "target vehicle id: " << target_id_
         << ", last_target_id_: " << last_target_id_;
}

void TargetVehicle::set_history_trajectory() {
  if (target_id_ != last_target_id_) {
    history_points_.clear();
  }
  if (pnc::TruckStateProvider::speed() < 0.5 / 3.6) {
    history_points_.clear();
  }
  double x = target_localize_.x();
  double y = target_localize_.y();
  if (history_points_.empty()) {
    pnc::TransformVehicleToLocalCoord(ego_localize_pose_.x,
                                      ego_localize_pose_.y,
                                      ego_localize_pose_.heading, &x, &y);
    history_points_.push_back({x, y, 0.0});
    return;
  } else {
    double last_x = history_points_.back().x;
    double last_y = history_points_.back().y;
    pnc::TransformLocalToVehicleCoord(
        ego_localize_pose_.x, ego_localize_pose_.y, ego_localize_pose_.heading,
        &last_x, &last_y);

    double delta_x = x - last_x;
    if (delta_x < pnc::kMathEpsilon) {
      return;
    }
    pnc::TransformVehicleToLocalCoord(ego_localize_pose_.x,
                                      ego_localize_pose_.y,
                                      ego_localize_pose_.heading, &x, &y);
    double s =
        history_points_.back().s +
        std::hypot(x - history_points_.back().x, y - history_points_.back().y);
    history_points_.push_back({x, y, s});
  }

  // Remove points that are too far from the ego vehicle
  int num = static_cast<int>(history_points_.size());
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = std::hypot(ego_localize_pose_.x - history_points_[i].x,
                            ego_localize_pose_.y - history_points_[i].y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  double nearest_s = history_points_[nearest_index].s;
  if (nearest_s > kRetainLength) {
    double deleted_length = nearest_s - kRetainLength;
    auto iter = history_points_.begin();
    while (iter != history_points_.end()) {
      if (iter->s < deleted_length) {
        iter = history_points_.erase(iter);
      } else {
        break;
      }
    }
  }

  if (!history_points_.empty()) {
    double start_s = history_points_.front().s;
    for (auto& pt : history_points_) {
      pt.s -= start_s;
    }
  }
}

void TargetVehicle::set_prediction_trajectory() {
  if (!IsTargetVehicleLegal()) {
    prediction_trajectroy_.clear();
    has_target_vehicle_ = false;
    return;
  }

  int num =
      static_cast<int>(target_vehicle_->trajectory().trajectory_point_size());
  num = std::max(0, num - 1);
  prediction_trajectroy_.resize(num);
  for (int i = 0; i < num; ++i) {
    prediction_trajectroy_[i] =
        target_vehicle_->trajectory().trajectory_point(i + 1);
  }
}

bool TargetVehicle::IsTargetVehicleLegal() {
  if (!has_target_vehicle_) {
    AERROR << "not has valid target vehicle";
    return false;
  }
  constexpr double kMaxDistance = 200.0;
  if (Distance(ego_pos_, target_localize_) > kMaxDistance) {
    AERROR << "target vehicle is too far away from ego";
    return false;
  }
  return true;
}

bool TargetVehicle::GenerateReferenceLine(
    std::list<ReferenceLine>* const reference_lines) {
  if (reference_lines == nullptr) {
    AERROR << "Reference lines ptr is null!";
    return false;
  }

  if (!IsTargetVehicleLegal()) {
    AERROR << "target vehicle is not legal!";
    return false;
  }

  use_history_data_ = IsNeedUseHistoryData();
  ADEBUG << "use target vehicle's history data: " << use_history_data_;
  if (!use_history_data_) {
    if (!ConditionSatisfiedForPolyPathOnFrenet()) {
      ADEBUG << "Generate poly path from Caresian";
      PolynomialPathFromCartesian();
    } else {
      PolynomialPathFromFrenet(ego_ref_line_);
    }
  }
  ADEBUG << "supplement path method: " << last_supplement_method_;

  std::vector<pnc::PathPoint> path_points;
  if (!GenerateReferencePoints(&path_points)) {
    AERROR << "Failed to generate path point of target vehicle!";
    return false;
  }

  reference_line_.set_path_points(path_points);
  bool has_map = reference_lines->empty() ? false : true;
  SetReferenceLineProperties(&reference_line_, has_map);

  reference_lines->push_back(reference_line_);
  DataPool::Instance()->add_reference_line(reference_line_);

  return true;
}

bool TargetVehicle::ConditionSatisfiedForPolyPathOnFrenet() {
  if (!FLAGS_use_lane_center_line_follow_social_vehicle) {
    return false;
  }
  
  if (ego_ref_line_ == nullptr) {
    ADEBUG << "ego_ref_line_ is nullptr";
    return false;
  }

  double heading_diff =
      std::abs(pnc::NormalizeAngle(target_localize_.theta() - ego_heading_)) *
      180 / M_PI;
  constexpr double kHeadingDiffLimit = 100.0;
  if (heading_diff > kHeadingDiffLimit) {
    ADEBUG << "Condition not satisfied, heading_diff: " << heading_diff
           << ", larger than " << kHeadingDiffLimit;
    return false;
  }

  if (ego_ref_line_->reference_points().size() < 2) {
    ADEBUG << "Condition not satisfied, ego_ref_line points num less than 2";
    return false;
  }

  ADEBUG << "ego ref line id: " << ego_ref_line_->id();
  pnc::SLPoint ego_sl, tv_sl;
  ego_ref_line_->XYToSL(ego_pos_, &ego_sl);
  ego_ref_line_->XYToSL(pnc::Vec2d(target_localize_.x(), target_localize_.y()),
                       &tv_sl);
  if (ego_sl.s() < ego_ref_line_->reference_points().front().s() ||
      ego_sl.s() > ego_ref_line_->reference_points().back().s()) {
    ADEBUG << "Condition not satisfied, ego s out of range of ref line s";
    return false;
  }
  if (tv_sl.s() < ego_ref_line_->reference_points().front().s() ||
      tv_sl.s() > ego_ref_line_->reference_points().back().s()) {
    ADEBUG << "Condition not satisfied, tv s out of range of ref line s";
    return false;
  }
  constexpr double kLateralThres = 3.0;
  ADEBUG << "ego_l: " << ego_sl.l() << ", tv_l: " << tv_sl.l();
  if (std::abs(ego_sl.l() - tv_sl.l()) > kLateralThres ||
      std::abs(ego_sl.l()) > kLateralThres ||
      std::abs(tv_sl.l()) > kLateralThres) {
    ADEBUG << "Condition not satisfied, lateral offset too large";
    return false;
  }

  auto tv_ref_point = ego_ref_line_->GetReferencePoint(tv_sl.s());
  auto ego_ref_point = ego_ref_line_->GetReferencePoint(ego_sl.s());
  double tv_theta_diff_to_ref =
      std::abs(pnc::NormalizeAngle(tv_ref_point.theta() -
                                   target_localize_.theta())) *
      180 / M_PI;
  double ego_theta_diff_to_ref =
      std::abs(pnc::NormalizeAngle(ego_ref_point.theta() - ego_heading_)) *
      180 / M_PI;
  constexpr double kHeadingDiffToRefLineLimit = 12.0;
  if (tv_theta_diff_to_ref > kHeadingDiffToRefLineLimit ||
      ego_theta_diff_to_ref > kHeadingDiffToRefLineLimit) {
    ADEBUG << "Condition not satisfied, tv_theta_diff_to_ref: "
           << tv_theta_diff_to_ref
           << ", ego_theta_diff_to_ref: " << ego_theta_diff_to_ref
           << ", larger than " << kHeadingDiffToRefLineLimit;
    return false;
  }

  return true;
}

void TargetVehicle::PolynomialPathFromCartesian() {
  supplement_points_.clear();
  double target_x = target_localize_.x();
  double target_y = target_localize_.y();
  double target_heading = pnc::NormalizeAngle(target_localize_.theta());
  if (FLAGS_use_utm_coordinate) {
    pnc::TransformLocalToVehicleCoord(ego_pos_.x(), ego_pos_.y(), ego_heading_,
                                      &target_x, &target_y, &target_heading);
  }
  ADEBUG << "target_x: " << target_x << ", target_y: " << target_y
         << ", target_heading: " << target_heading;

  if (target_x > 10.0 && std::fabs(target_heading) < M_PI / 3.0 &&
      std::fabs(target_y / target_x) < 1.0) {
    PolynomialPathByCubicCurve(target_x, target_y, target_heading);
  } else {
    PolynomialPathByDubins();
  }
}

void TargetVehicle::PolynomialPathByDubins() {
  double turn_radius =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() /
      std::tan(
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .max_steer_angle() /
          pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio() /
          180.0 * M_PI);
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_theta = pnc::NormalizeAngle(ego_heading_);
  double target_theta = pnc::NormalizeAngle(target_localize_.theta());
  double q0[] = {ego_x, ego_y, ego_theta};
  double q1[] = {target_localize_.x() - ego_pos_.x(),
                 target_localize_.y() - ego_pos_.y(), target_theta};

  double raw_distance = std::hypot(q1[0] - q0[0], q1[1] - q0[1]);
  double distance = std::max(raw_distance, 5.0);

  double dubins_radius = turn_radius * 1.5;
  constexpr double k_thres = 2.2;
  constexpr double gamma = 0.9;
  constexpr int max_iter = 8;

  pnc::dubins::DubinsPath path;
  pnc::dubins::dubins_shortest_path(&path, q0, q1, dubins_radius);

  // limit the maximum allowed Dubins path length to avoid Dubins path producing
  // a large loop, k = 1.5 ~ 2.5 is commonly used
  int iter = 0;
  while (pnc::dubins::dubins_path_length(&path) > k_thres * distance &&
         dubins_radius > turn_radius && iter < max_iter) {
    // shrink radius and recompute
    dubins_radius = dubins_radius * gamma;
    pnc::dubins::dubins_shortest_path(&path, q0, q1, dubins_radius);
    iter++;
  }

  std::vector<pnc::dubins::DubinsPathPoint> dubins_path;
  pnc::dubins::dubins_path_sample_many(&path, 0.2, &dubins_path);

  double streight_line_k = std::tan(ego_theta);
  if (-M_PI_2 < ego_theta && ego_theta < M_PI_2) {
    SXYPoint pt;
    for (double x = -kRetainLength; x < 0.0; x += 0.2) {
      pt.x = x + ego_pos_.x();
      pt.y = streight_line_k * x + ego_pos_.y();
      if (supplement_points_.empty()) {
        pt.s = 0.0;
      } else {
        pt.s = supplement_points_.back().s +
               std::hypot(pt.x - supplement_points_.back().x,
                          pt.y - supplement_points_.back().y);
      }
      supplement_points_.emplace_back(pt);
    }
  } else {
    SXYPoint pt;
    for (double x = kRetainLength; x > 0.0; x -= 0.2) {
      pt.x = x + ego_pos_.x();
      pt.y = streight_line_k * x + ego_pos_.y();
      if (supplement_points_.empty()) {
        pt.s = 0.0;
      } else {
        pt.s = supplement_points_.back().s +
               std::hypot(pt.x - supplement_points_.back().x,
                          pt.y - supplement_points_.back().y);
      }
      supplement_points_.emplace_back(pt);
    }
  }

  if (!supplement_points_.empty() &&
      (supplement_points_.back().s > kRetainLength)) {
    double delete_s = supplement_points_.back().s - kRetainLength;
    auto it = supplement_points_.begin();
    while (it != supplement_points_.end() && it->s < delete_s) {
      ++it;
    }
    supplement_points_.erase(supplement_points_.begin(), it);
  }

  if (!supplement_points_.empty()) {
    double start_s = supplement_points_.front().s;
    for (auto& pt : supplement_points_) {
      pt.s -= start_s;
    }
  }

  SXYPoint pt;
  for (const auto& point : dubins_path) {
    pt.x = point.x + ego_pos_.x();
    pt.y = point.y + ego_pos_.y();
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  last_supplement_method_ = Method::DUBINS;
}

void TargetVehicle::PolynomialPathByCubicCurve(const double& target_x,
                                               const double& target_y,
                                               const double& target_heading) {
  pnc::SLPoint start, end;
  end.set_s(target_x);
  end.set_l(target_y);
  end.set_dl(std::tan(target_heading));
  auto coeffs = CubicPolynomialCurve(start.l(), start.dl(), end.l(), end.dl(),
                                     end.s() - start.s());

  last_supplement_coeffs_ = coeffs;
  ADEBUG << "coeffs: " << coeffs(3) << ", " << coeffs(2) << ", " << coeffs(1)
         << ", " << coeffs(0);

  auto func = [](const Eigen::VectorXd& coeffs, const double s) {
    return s * (s * (s * coeffs(3) + coeffs(2)) + coeffs(1)) + coeffs(0);
  };

  pnc::SLPoint sample_sl_pt;
  pnc::Vec2d sample_xy_pt;
  SXYPoint pt;
  double start_s = start.s() - kRetainLength;
  last_retain_s_ = kRetainLength;
  for (double s = start_s; s < end.s(); s += 0.5) {
    sample_sl_pt.set_s(s);
    double delat_s = s - start.s();
    sample_sl_pt.set_l(func(coeffs, delat_s));
    if (delat_s < 0.0) {
      sample_sl_pt.set_l(start.l());
    }

    double pt_x = sample_sl_pt.s();
    double pt_y = sample_sl_pt.l();
    if (FLAGS_use_utm_coordinate) {
      pnc::TransformVehicleToLocalCoord(ego_pos_.x(), ego_pos_.y(),
                                        ego_heading_, &pt_x, &pt_y);
    }
    pt.x = pt_x;
    pt.y = pt_y;
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  last_retain_s_ = MatchPointInSupplementPath().s;
  last_supplement_method_ = Method::CUBIC_POLYNOMIAL;
}

void TargetVehicle::PolynomialPathFromFrenet(
    const ReferenceLine* const reference_line) {
  pnc::SLPoint start_sl;
  if (last_ego_ref_line_id_ != reference_line->id() ||
      last_supplement_coeffs_.size() != 6) {
    pnc::PathPoint ego_path_point;
    ego_path_point.set_x(ego_pos_.x());
    ego_path_point.set_y(ego_pos_.y());
    ego_path_point.set_theta(ego_heading_);
    pnc::FrenetFramePoint ego_sl =
        reference_line->GetFrenetPoint(ego_path_point);
    start_sl.set_s(ego_sl.s());
    start_sl.set_l(std::abs(ego_sl.l()) > 0.5 ? ego_sl.l() : 0.0);
    start_sl.set_dl(std::abs(ego_sl.l()) > 1.5 ? ego_sl.dl() : 0.0);
    // start_sl.set_l(ego_sl.l());
    // start_sl.set_dl(ego_sl.dl());
    start_sl.set_ddl(0.0);
    last_ego_ref_line_id_ = reference_line->id();
    ADEBUG << "PolynomialPathFromFrenet, start_s: " << start_sl.s()
           << ", start_l: " << start_sl.l() << ", start_dl: " << start_sl.dl()
           << ", start_ddl: " << start_sl.ddl();
  } else {
    SXYPoint nearest_point = MatchPointInSupplementPath();
    reference_line->XYToSL({nearest_point.x, nearest_point.y}, &start_sl);
    ADEBUG << "nearest_point.s: " << nearest_point.s
           << ", start_sl.s: " << start_sl.s()
           << ", start_sl.l: " << start_sl.l();
    double s = std::max(0.0, nearest_point.s - last_retain_s_);
    double l = QuinticPolynomialEvaluate(0, s, last_supplement_coeffs_);
    double dl = QuinticPolynomialEvaluate(1, s, last_supplement_coeffs_);
    double ddl = QuinticPolynomialEvaluate(2, s, last_supplement_coeffs_);
    start_sl.set_l(l);
    start_sl.set_dl(dl);
    start_sl.set_ddl(ddl);
    ADEBUG << "PolynomialPathFromFrenet, start_s: " << start_sl.s()
           << ", start_l: " << start_sl.l() << ", start_dl: " << start_sl.dl()
           << ", start_ddl: " << start_sl.ddl();
  }

  supplement_points_.clear();
  last_supplement_coeffs_.resize(0);

  pnc::PathPoint tv_path_point;
  tv_path_point.set_x(target_localize_.x());
  tv_path_point.set_y(target_localize_.y());
  tv_path_point.set_theta(target_localize_.theta());
  pnc::FrenetFramePoint tv_sl = reference_line->GetFrenetPoint(tv_path_point);
  ADEBUG << "tv_s: " << tv_sl.s() << ", tv_l: " << tv_sl.l()
         << ", tv_dl: " << tv_sl.dl();

  auto coeffs = QuinticPolynomialCurve(start_sl.l(), start_sl.dl(),
                                       start_sl.ddl(), tv_sl.l(), tv_sl.dl(),
                                       0.0, tv_sl.s() - start_sl.s());
  last_supplement_coeffs_ = coeffs;
  ADEBUG << "coeffs: " << coeffs(5) << ", " << coeffs(4) << ", " << coeffs(3)
         << ", " << coeffs(2) << ", " << coeffs(1) << ", " << coeffs(0);

  auto func = [](const Eigen::VectorXd& coeffs, const double s) {
    return s * (s * (s * (s * (s * coeffs(5) + coeffs(4)) + coeffs(3)) +
                     coeffs(2)) + coeffs(1)) + coeffs(0);
  };

  pnc::SLPoint sample_sl_pt;
  pnc::Vec2d sample_xy_pt;
  SXYPoint pt;
  double start_s = std::max(0.0, start_sl.s() - kRetainLength);
  last_retain_s_ = kRetainLength;
  for (double s = start_s; s < tv_sl.s(); s += 0.5) {
    sample_sl_pt.set_s(s);
    double delat_s = s - start_sl.s();
    sample_sl_pt.set_l(func(coeffs, delat_s));
    if (delat_s < 0.0) {
      sample_sl_pt.set_l(start_sl.l());
    }
    reference_line->SLToXY(sample_sl_pt, &sample_xy_pt);

    pt.x = sample_xy_pt.x();
    pt.y = sample_xy_pt.y();
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  last_retain_s_ = MatchPointInSupplementPath().s;
  last_supplement_method_ = Method::QUINTIC_POLYNOMIAL;
}

bool TargetVehicle::GenerateReferencePoints(
    std::vector<pnc::PathPoint>* const smoothed_path_points) {
  if (smoothed_path_points == nullptr) {
    AERROR << "Input ptr is nullptr!";
    return false;
  }

  smoothed_path_points->clear();
  std::vector<double> s_vec, x_vec, y_vec;
  double sampled_end_s;

  double seg_length = 5.0;
  double weight_position = 0.01;
  ChangeFitParams(&weight_position, &seg_length);
  ADEBUG << "seg_length, weight_position: " << seg_length << ", " << weight_position;
  SmoothPointsSample(seg_length, supplement_points_, &s_vec, &x_vec, &y_vec,
                     &sampled_end_s);

  if (s_vec.size() < 4) {
    ADEBUG << "Sample points is not enought.";
    return false;
  } else {
    int num = static_cast<int>(s_vec.size());
    for (int i = 1; i < num; ++i) {
      if (s_vec[i] - s_vec[i - 1] <= pnc::kMathEpsilon) {
        ADEBUG << "s vector is not monotonically increasing!";
        for (const auto& s : s_vec) {
          ADEBUG << s;
        }
        return false;
      }
    }
  }

  Eigen::Map<Eigen::VectorXd> s_data(s_vec.data(), s_vec.size());
  Eigen::Map<Eigen::VectorXd> x_data(x_vec.data(), x_vec.size());
  Eigen::Map<Eigen::VectorXd> y_data(y_vec.data(), y_vec.size());

  pnc::CubicSplineSmoother spline_xs, spline_ys;
  spline_xs.Init(s_data, x_data, weight_position);
  spline_ys.Init(s_data, y_data, weight_position);

  pnc::PathPoint path_point;
  for (double s = s_vec.front(); s <= sampled_end_s; s += 0.5) {
    ConstructPointFromSpline(s, &spline_xs, &spline_ys, &path_point);
    smoothed_path_points->push_back(path_point);
  }

  bool status = PurePursuitController::Instance()->Track(smoothed_path_points);
  if (!status) {
    AERROR << "PP controller smoother failed!";
    return false;
  }

  return true;
}

void TargetVehicle::SmoothPointsSample(const double seg_length,
                                       const std::vector<SXYPoint>& points,
                                       std::vector<double>* const s_vec,
                                       std::vector<double>* const x_vec,
                                       std::vector<double>* const y_vec,
                                       double* const sampled_end_s) {
  s_vec->clear();
  x_vec->clear();
  y_vec->clear();

  constexpr double kSplineOrder = 3;

  double supplement_length = 0.0;
  if (use_history_data_) {
    supplement_length = history_points_.empty() ? 0.0
                        : history_points_.back().s - history_points_.front().s;
  } else {
    supplement_length =
        points.empty() ? 0.0 : points.back().s - points.front().s;
  }
  double preditction_length =
      (prediction_trajectroy_.empty()
           ? 0.0
           : prediction_trajectroy_.back().path_point().s() -
                 prediction_trajectroy_.front().path_point().s());
  double total_length = supplement_length + preditction_length;
  *sampled_end_s = total_length + 20.0;
  ADEBUG << "supplement_length: " << supplement_length;
  ADEBUG << "preditction_length: " << preditction_length;
  ADEBUG << "total_length: " << total_length;

  const double spline_length =
      std::fmin(total_length / kSplineOrder, seg_length);

  int sampled_sum = 0;
  double s = 0.0;
  if (use_history_data_) {
    int num = static_cast<int>(history_points_.size());
    for (int i = 0; i < num; ++i) {
      double x = history_points_[i].x;
      double y = history_points_[i].y;
      pnc::TransformLocalToVehicleCoord(ego_localize_pose_.x,
                                        ego_localize_pose_.y,
                                        ego_localize_pose_.heading, &x, &y);
      if (s_vec->empty()) {
        s = 0.0;
        s_vec->push_back(s);
        x_vec->push_back(x);
        y_vec->push_back(y);
        sampled_sum = 1;
      } else if (history_points_[i].s - s_vec->back() >= spline_length) {
        s += (history_points_[i].s - s_vec->back());
        s_vec->push_back(s);
        x_vec->push_back(x);
        y_vec->push_back(y);
        sampled_sum = 1;
      } else if (i == num - 1 && history_points_[i].s - s_vec->back() >=
                                    spline_length / 10.0) {
        s += (history_points_[i].s - s_vec->back());
        s_vec->push_back(s);
        x_vec->push_back(x);
        y_vec->push_back(y);
        sampled_sum = 1;
      }
    }
  } else {
    int num = static_cast<int>(points.size());
    for (int i = 0; i < num; ++i) {
      if (s_vec->empty()) {
        s = 0.0;
        s_vec->push_back(s);
        x_vec->push_back(points[i].x);
        y_vec->push_back(points[i].y);
        sampled_sum = 1;
      } else if (points[i].s - s_vec->back() >= spline_length) {
        s += (points[i].s - s_vec->back());
        s_vec->push_back(s);
        x_vec->push_back(points[i].x);
        y_vec->push_back(points[i].y);
        sampled_sum = 1;
      } else if (i == num - 1 &&
                     points[i].s - s_vec->back() >= spline_length / 10.0) {
        s += (points[i].s - s_vec->back());
        s_vec->push_back(s);
        x_vec->push_back(points[i].x);
        y_vec->push_back(points[i].y);
        sampled_sum = 1;
      }
    }
  }

  ADEBUG << (sampled_sum == 1 ? "sample supplement points"
                              : "NOT sample supplement points");

  double sampled_points_length = 0.0;
  if (!prediction_trajectroy_.empty() && !s_vec->empty() && !x_vec->empty() &&
      !y_vec->empty()) {
    sampled_points_length =
        s_vec->back() +
        std::hypot(prediction_trajectroy_[0].path_point().x() - x_vec->back(),
                   prediction_trajectroy_[0].path_point().y() - y_vec->back());
  }
  int sampled_pre = 0;
  int index = 0;
  // int index_final = 0;
  int pre_num = static_cast<int>(prediction_trajectroy_.size());
  for (const auto& pt : prediction_trajectroy_) {
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(pt.path_point().x() - ego_pos_.x());
      y_vec->push_back(pt.path_point().y() - ego_pos_.y());
      sampled_pre = 1;
      // index_final = index;
    } else if (pt.path_point().s() + sampled_points_length -
                   s_vec->back() >= spline_length) {
      s = pt.path_point().s() + sampled_points_length;
      s_vec->push_back(s);
      x_vec->push_back(pt.path_point().x() - ego_pos_.x());
      y_vec->push_back(pt.path_point().y() - ego_pos_.y());
      sampled_pre = 1;
      // index_final = index;
    } else if (index == pre_num - 1 &&
               pt.path_point().s() + sampled_points_length - s_vec->back() >=
                   spline_length / 5.0) {
      s = pt.path_point().s() + sampled_points_length;
      s_vec->push_back(s);
      x_vec->push_back(pt.path_point().x() - ego_pos_.x());
      y_vec->push_back(pt.path_point().y() - ego_pos_.y());
      sampled_pre = 1;
      // index_final = index;
    }

    ++index;
    // if (s_vec->back() > kReferenceLineMaxLength) {
    //   // *sampled_end_s = s_vec->back();
    //   return;
    // }
  }
  // if (pre_num >= 1 && index_final < pre_num) {
  //   *sampled_end_s = s_vec->back() + prediction_trajectroy_[pre_num -
  //   1].path_point().s() -
  //                                    prediction_trajectroy_[index_final].path_point().s();
  // }
  ADEBUG << (sampled_pre == 1 ? "sample prediction points"
                              : "NOT sample prediction points");
}

void TargetVehicle::ConstructPointFromSpline(
    const double s, pnc::CubicSplineSmoother* const spline_xs,
    pnc::CubicSplineSmoother* const spline_ys, pnc::PathPoint* const point) {
  auto get_kappa = [](Eigen::Vector3d const& x_dx_d2x,
                      Eigen::Vector3d const& y_dy_d2y) {
    return (x_dx_d2x(1) * y_dy_d2y(2) - y_dy_d2y(1) * x_dx_d2x(2)) /
           std::pow(x_dx_d2x(1) * x_dx_d2x(1) + y_dy_d2y(1) * y_dy_d2y(1), 1.5);
  };

  size_t piece_idx = spline_xs->CalPieceIndex(s);
  Eigen::Vector3d x_dx_d2x = spline_xs->Evaluate(s, piece_idx);
  Eigen::Vector3d y_dy_d2y = spline_ys->Evaluate(s, piece_idx);
  point->set_x(x_dx_d2x(0) + ego_pos_.x());
  point->set_y(y_dy_d2y(0) + ego_pos_.y());
  point->set_s(s);
  point->set_theta(std::atan2(y_dy_d2y(1), x_dx_d2x(1)));
  point->set_kappa(get_kappa(x_dx_d2x, y_dy_d2y));
  double front = s - 0.0001;
  piece_idx = spline_xs->CalPieceIndex(front);
  Eigen::Vector3d front_x_dx_d2x = spline_xs->Evaluate(front, piece_idx);
  Eigen::Vector3d front_y_dy_d2y = spline_ys->Evaluate(front, piece_idx);
  double back = s + 0.0001;
  piece_idx = spline_xs->CalPieceIndex(back);
  Eigen::Vector3d back_x_dx_d2x = spline_xs->Evaluate(back, piece_idx);
  Eigen::Vector3d back_y_dy_d2y = spline_ys->Evaluate(back, piece_idx);
  double front_kappa = get_kappa(front_x_dx_d2x, front_y_dy_d2y);
  double back_kappa = get_kappa(back_x_dx_d2x, back_y_dy_d2y);
  point->set_dkappa((back_kappa - front_kappa) / 0.0002);
}

void TargetVehicle::SetReferenceLineProperties(
    ReferenceLine* const reference_line, const bool has_map) {
  // ID
  reference_line->set_id(std::to_string(virtual_lane_id_));
  reference_line->set_left_lane_id("");
  reference_line->set_right_lane_id("");

  // Width infos
  (void)has_map;
  reference_line->set_lane_width(3.8);
  reference_line->set_left_road_width(reference_line->lane_width() / 2);
  reference_line->set_right_road_width(reference_line->lane_width() / 2);

  // speed infos
  reference_line->set_min_speed_limit(0.0 / 3.6);
  reference_line->set_max_speed_limit(120.0 / 3.6);

  // lane marking infos
  reference_line->set_left_lane_marking_type(
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  reference_line->set_right_lane_marking_type(
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);

  reference_line->set_left_lane_marking_quality(
      pnc::LaneMarkingQuality::MARKING_VALID);
  reference_line->set_right_lane_marking_quality(
      pnc::LaneMarkingQuality::MARKING_VALID);

  // lane property infos
  reference_line->set_lane_order(pnc::LaneOrder::FIRST_LANE);
  reference_line->set_lane_type(pnc::LaneType::LAT_NORMA);
  reference_line->set_restricted_lane_type(
      pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE);
  reference_line->set_is_emergency_lane(false);
  reference_line->set_is_death_lane(false, 500.0);
  reference_line->set_is_recommended_lane(false);

  pnc::SLPoint supplement_start_sl, supplement_end_sl;
  reference_line->XYToSL(
      pnc::Vec2d(supplement_points_.front().x, supplement_points_.front().y),
      &supplement_start_sl);

  reference_line->XYToSL(
      pnc::Vec2d(supplement_points_.back().x, supplement_points_.back().y),
      &supplement_end_sl);

  std::string lane_id = ego_ref_line_ ? ego_ref_line_->id() : "";
  reference_line->set_platooning_property(
      PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH,
      std::to_string(virtual_lane_id_), lane_id, supplement_start_sl.s(),
      supplement_end_sl.s());
}

Eigen::VectorXd TargetVehicle::CubicPolynomialCurve(const double x0,
                                                    const double dx0,
                                                    const double x1,
                                                    const double dx1,
                                                    const double p) {
  Eigen::VectorXd coeffs(4);
  coeffs(0) = x0;
  coeffs(1) = dx0;
  const double p2 = p * p;
  const double p3 = p * p2;
  coeffs(2) = (3 * x1 - p * dx1 - 3 * x0 - 2 * p * dx0) / p2;
  coeffs(3) = (p * dx1 - 2 * x1 + p * dx0 + 2 * x0) / p3;
  return coeffs;
}

Eigen::VectorXd TargetVehicle::QuinticPolynomialCurve(
    const double x0, const double dx0, const double ddx0, const double x1,
    const double dx1, const double ddx1, const double p) {
  Eigen::VectorXd coeffs(6);

  coeffs(0) = x0;
  coeffs(1) = dx0;
  coeffs(2) = ddx0 / 2.0;

  const double p2 = p * p;
  const double p3 = p * p2;

  // the direct analytical method is at least 6 times faster than using matrix
  // inversion.
  const double c0 = (x1 - 0.5 * p2 * ddx0 - dx0 * p - x0) / p3;
  const double c1 = (dx1 - ddx0 * p - dx0) / p2;
  const double c2 = (ddx1 - ddx0) / p;

  coeffs(3) = 0.5 * (20.0 * c0 - 8.0 * c1 + c2);
  coeffs(4) = (-15.0 * c0 + 7.0 * c1 - c2) / p;
  coeffs(5) = (6.0 * c0 - 3.0 * c1 + 0.5 * c2) / p2;

  return coeffs;
}

double TargetVehicle::QuinticPolynomialEvaluate(const int& order,
                                                const double& p,
                                                const Eigen::VectorXd& coef) {
  switch (order) {
    case 0: {
      return ((((coef(5) * p + coef(4)) * p + coef(3)) * p + coef(2)) * p +
              coef(1)) * p + coef(0);
    }
    case 1: {
      return (((5.0 * coef(5) * p + 4.0 * coef(4)) * p + 3.0 * coef(3)) * p +
              2.0 * coef(2)) * p + coef(1);
    }
    case 2: {
      return (((20.0 * coef(5) * p + 12.0 * coef(4)) * p) + 6.0 * coef(3)) * p +
             2.0 * coef(2);
    }
    case 3: {
      return (60.0 * coef(5) * p + 24.0 * coef(4)) * p + 6.0 * coef(3);
    }
    case 4: {
      return 120.0 * coef(5) * p + 24.0 * coef(4);
    }
    case 5: {
      return 120.0 * coef(5);
    }
    default:
      return 0.0;
  }
}

SXYPoint TargetVehicle::MatchPointInSupplementPath() {
  if (supplement_points_.empty()) {
    ADEBUG << "supplement path is empty.";
    SXYPoint point{ego_pos_.x(), ego_pos_.y(), 0.0};
    return point;
  }

  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = supplement_points_.size();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(ego_pos_, supplement_points_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return supplement_points_[index_start];
  }

  double v0x = ego_pos_.x() - supplement_points_[index_start].x;
  double v0y = ego_pos_.y() - supplement_points_[index_start].y;

  double v1x =
      supplement_points_[index_end].x - supplement_points_[index_start].x;
  double v1y =
      supplement_points_[index_end].y - supplement_points_[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (supplement_points_[index_end].s -
                        supplement_points_[index_start].s);

  SXYPoint point;
  point.x = (1 - r) * supplement_points_[index_start].x +
            r * supplement_points_[index_end].x;
  point.y = (1 - r) * supplement_points_[index_start].y +
            r * supplement_points_[index_end].y;
  point.s = (1 - r) * supplement_points_[index_start].s +
            r * supplement_points_[index_end].s;
  return point;
}

void TargetVehicle::CheckIsOnHighway() {
  constexpr double highway_speed_threshold_kph = 30.0;
  constexpr double highway_speed_hysteresis_buffer_kph = 5.0;
  double ego_speed = pnc::TruckStateProvider::speed();
  if (is_on_highway_ && ego_speed < (highway_speed_threshold_kph -
                                     highway_speed_hysteresis_buffer_kph) /
                                        3.6) {
    is_on_highway_ = false;
  }
  if (!is_on_highway_ && ego_speed > (highway_speed_threshold_kph +
                                      highway_speed_hysteresis_buffer_kph) /
                                         3.6) {
    is_on_highway_ = true;
  }
  ADEBUG << "TargetVehicle, is_on_highway_: " << is_on_highway_;
}

bool TargetVehicle::IsNeedUseHistoryData() {
  if (!FLAGS_use_target_vehicle_history_data) {
    return false;
  }

  if (!EgoInHistoryPath()) {
    ADEBUG << "ego not in target vehicle's history path";
    return false;
  }

  return true;
}

bool TargetVehicle::EgoInHistoryPath() {
  int num = static_cast<int>(history_points_.size());
  ADEBUG << "history_points_.size: " << num;
  if (num < 2) {
    return false;
  }
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::infinity();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(pnc::Vec2d(ego_localize_pose_.x, ego_localize_pose_.y),
                          history_points_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  if (nearest_index > 0 && nearest_index < num - 1 &&
      history_points_[nearest_index].s > 20.0) {
    return true;
  }
  // else {
  //   constexpr double kMaxDistance = 8.0;
  //   if (nearest_dis < kMaxDistance) {
  //     return true;
  //   }
  // }

  return false;
}

void TargetVehicle::ChangeFitParams(
    double* const weight, double* const seg_length) {
  constexpr double kSpeedMin = 40.0; // kph
  constexpr double kSpeedMax = 90.0; // kph
  constexpr double kWeightMin = 0.0001; 
  constexpr double kWeightMax = 0.01; 
  constexpr double kLengthMin = 5.0; 
  constexpr double kLengthMax = 40.0; 
  double v = pnc::TruckStateProvider::speed();
  double ratio = (v * 3.6 - kSpeedMin) / (kSpeedMax - kSpeedMin);
  double w = kWeightMax * (1 - ratio) + kWeightMin * ratio;
  double l = kLengthMin * (1 - ratio) + kLengthMax * ratio;
  *weight = std::fmin(kWeightMax, std::fmax(kWeightMin, w));
  *seg_length = std::fmin(kLengthMax, std::fmax(kLengthMin, l));
}

void TargetVehicle::Reset() {
  obstacles_.clear();
  target_vehicle_ = nullptr;
  ego_ref_line_ = nullptr;
  has_target_vehicle_ = false;
  target_id_ = "";
  last_target_id_ = "";

  supplement_points_.clear();
  last_supplement_coeffs_.resize(0);
  last_retain_s_ = 0.0;
  last_supplement_method_ = Method::NO_METHOD;
  last_ego_ref_line_id_ = "";
  history_points_.clear();
}

  
} // namespace planning   
} // namespace deepway 