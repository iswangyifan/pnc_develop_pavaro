/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/lead_vehicle.h"

#include "common/math/math_utils.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

namespace {
  constexpr double kRetainLength = 50.0;
  constexpr double kReferenceLineMaxLength = 200.0;
  using SXYPoint = LeadVehicle::SXYPoint;
  using SLPoint = pnc::SLPoint;
}

void LeadVehicle::UpdateInfo(
    const double planning_start_time,
    const pnc::LeadVehicle& lead_vehicle) {
  id_ = std::to_string(lead_vehicle.id());
  lane_id_ = "";
  info_ = lead_vehicle;
  planning_start_time_ = planning_start_time;
  width_ = info_.width();
  length_ = info_.length();
  speed_ = info_.speed();
  accelerate_ = info_.accelerate();
  steer_angle_ = info_.steer_info().steer_angle_actual();
  is_valided_ = true;

  origin_ = Vec2d(TruckStateProvider::tractor_x(), 
                  TruckStateProvider::tractor_y());
  ego_heading_ = TruckStateProvider::tractor_heading();

  set_current_localize();
  set_history_trajectory();  
  set_prediction_trajectory();

  CreateObstacle();
}

void LeadVehicle::reset() {
  id_ = "";
  lane_id_ = "";
  is_valided_ = true;

  histroy_trajectory_.clear();
  accumulate_s_.clear();
  prediction_trajectroy_.clear();

  is_lane_change_ = false;
  lane_change_direction_ = pnc::TurnSignal::TURN_NONE;
}

//TODO(mpt): need to align time
void LeadVehicle::set_current_localize() {
  current_localize_ = info_.global_localize_state(); 
  current_path_point_.set_x(current_localize_.x());
  current_path_point_.set_y(current_localize_.y());
  current_path_point_.set_theta(current_localize_.theta());
  IsValied();
}

void LeadVehicle::IsValied() {
  if (std::fabs(current_path_point_.x()) < pnc::kMathEpsilon &&
      std::fabs(current_path_point_.y()) < pnc::kMathEpsilon &&
      std::fabs(current_path_point_.theta()) < pnc::kMathEpsilon) {
    is_valided_ = false;
  }
}

void LeadVehicle::set_prediction_trajectory() {
  if (!info_.has_header() || !info_.header().has_timestamp_sec()) {
    prediction_trajectroy_.clear();
    is_valided_ = false;
    return;
  }

  // AlignPredictionTime
  double lead_vehicle_header_time = info_.header().timestamp_sec();
  int i = 0;
  double last_x, last_y, last_s;
  for (auto& point : *info_.mutable_prediction_trajectory()) {
    point.set_relative_time(lead_vehicle_header_time + point.relative_time() -
                            planning_start_time_);
    if (i == 0) {
      point.mutable_path_point()->set_s(0.0);
      last_x = point.path_point().x();
      last_y = point.path_point().y();
      last_s = 0.0;
    } else {
      double s = last_s + std::hypot(point.path_point().x() - last_x, point.path_point().y() - last_y);
      point.mutable_path_point()->set_s(s);
      last_x = point.path_point().x();
      last_y = point.path_point().y();
      last_s = s;
    }
    ++i;
  }

  if (!info_.prediction_trajectory().empty() &&
      info_.prediction_trajectory().begin()->relative_time() < 0.0) {
    auto it = info_.prediction_trajectory().begin();
    while (it != info_.prediction_trajectory().end() &&
           it->relative_time() < 0.0) {
      ++it;
    }
    info_.mutable_prediction_trajectory()->erase(
      info_.prediction_trajectory().begin(), it);
  }
  
  // setter
  int num = static_cast<int>(info_.prediction_trajectory().size());
  prediction_trajectroy_.resize(num);
  // double start_s = prediction_trajectroy_.empty() ? 0.0 : prediction_trajectroy_.front().path_point().s();
  for (int i = 0; i < num; ++i) {
    prediction_trajectroy_[i] = info_.prediction_trajectory()[i];
    // Do not do this!
    // prediction_trajectroy_[i].mutable_path_point()->set_s(
    //     prediction_trajectroy_[i].path_point().s() - start_s);
  }
}

void LeadVehicle::set_history_trajectory() {
  if (accumulate_s_.empty()) {
    accumulate_s_.push_back(0.0);
  } else {
    accumulate_s_.push_back(
        accumulate_s_.back() + Distance(current_localize_, histroy_trajectory_.back()));
  }
  histroy_trajectory_.push_back(current_localize_);
  maneuver_types_.push_back(TransManeuverType(info_.maneuver_type()));
  
  // Remove points that are too far from the ego vehicle
  int num = static_cast<int>(histroy_trajectory_.size());
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, histroy_trajectory_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  double nearest_s = accumulate_s_[nearest_index];
  if (nearest_s > kRetainLength) {
    double deleted_length = nearest_s - kRetainLength;
    auto it_1 = accumulate_s_.begin(); 
    auto it_2 = histroy_trajectory_.begin();
    auto it_3 = maneuver_types_.begin();
    for ( ; it_1 != accumulate_s_.end() && it_2 != histroy_trajectory_.end(); ) {
      if (*it_1 < deleted_length) {
        it_1 = accumulate_s_.erase(it_1);
        it_2 = histroy_trajectory_.erase(it_2);
        it_3 = maneuver_types_.erase(it_3);
      } else {
        break;
      }
    }
    
    if (!accumulate_s_.empty()) {
      double start_s = accumulate_s_.front();
      for (auto& s : accumulate_s_) {
        s -= start_s;
      }
    }
  }

  if (histroy_trajectory_.empty()) {
    AERROR << "Lead Vehicle has not history trajectory!";
    is_valided_ = false;
  }
}

ReferenceLine LeadVehicle::GenerateReferenceLine(
    const std::list<ReferenceLine>& reference_lines) {
  FindLaneOfLeadVehicle(reference_lines);

  std::vector<SXYPoint> supplement_points;
  double nearest_s = 0.0;
  if (!EgoInHistoryPath(&nearest_s)) {
    ADEBUG << "Ego NOT In History Path";
    if (reference_lines.empty()) {
      PolynomialPathFromCartesian(&supplement_points);
    } else {
      ReferenceLine ego_ref_line;
      if (FindEgoReferenceLine(reference_lines, &ego_ref_line)) {
        PolynomialPathFromFrenet(ego_ref_line, &supplement_points);
      } else {
        PolynomialPathFromCartesian(&supplement_points);
      }
    }
    last_supplement_points_ = supplement_points;
  } else if (nearest_s < kRetainLength - 5.0) {
    RemoveLastSupplementPoints(nearest_s, &supplement_points);
    ADEBUG << "Ego In History Path";
  }

  std::vector<PathPoint> path_points = GenerateReferencePoints(supplement_points);
  reference_line_.set_path_points(path_points);
  SetReferenceLineProperties(&reference_line_);

  return reference_line_;
}

void LeadVehicle::RemoveLastSupplementPoints(
    const double s, std::vector<SXYPoint>* const supplement_points) {
  supplement_points->clear();
  for (const auto& pt : last_supplement_points_) {
    if (pt.s > s) {
      supplement_points->push_back(pt);
    }
  }

  if (!supplement_points->empty()) {
    double start_s = supplement_points->front().s;
    for (auto& pt : *supplement_points) {
      pt.s -= start_s;
    }

    if (supplement_points->back().s < 5.0) {
      supplement_points->clear();
    }
  }
}

bool LeadVehicle::EgoInHistoryPath(double* const s) {
  int num = static_cast<int>(histroy_trajectory_.size());
  if (num == 1) {
    return false;
  }

  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::infinity();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, histroy_trajectory_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  *s = accumulate_s_[nearest_index];

  if (nearest_index > 0 || nearest_dis < 0.01) {
    return true;
  }

  Vec2d lv_direction(histroy_trajectory_[nearest_index + 1].x() - 
                        histroy_trajectory_[nearest_index].x(),
                     histroy_trajectory_[nearest_index + 1].y() - 
                         histroy_trajectory_[nearest_index].y());
  Vec2d ego_derection(origin_.x() - histroy_trajectory_[nearest_index].x(),
                      origin_.y() - histroy_trajectory_[nearest_index].y());
  
  double proj = pnc::InnerProd(lv_direction.x(), lv_direction.y(), 
                               ego_derection.x(), ego_derection.y());

  if (proj > pnc::kMathEpsilon) {
    return true;
  } else if (std::fabs(proj) < 0.2) {
    return true;
  } 
  return false;
}

bool LeadVehicle::FindEgoReferenceLine(
    const std::list<ReferenceLine>& reference_lines,
    ReferenceLine* const ego_ref_line) {
  if (ego_ref_line == nullptr) {
    return false;
  }

  std::string ego_lane_id = "";
  double min_dis = std::numeric_limits<double>::infinity();

  pnc::SLPoint truck_sl;
  for (const auto& reference_line : reference_lines) {
    if (!reference_line.XYToSL(origin_, &truck_sl)) {
      continue;
    }

    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id = reference_line.id();
    }
  }

  if (ego_lane_id == "") {
    return false;
  }

  for (const auto& reference_line : reference_lines) {
    if (ego_lane_id == reference_line.id()) {
      *ego_ref_line = reference_line;
      return true;
    }
  }

  return false;
}

void LeadVehicle::FindLaneOfLeadVehicle(
    const std::list<ReferenceLine>& reference_lines) {
  lane_id_ = "";
  double min_dis = std::numeric_limits<double>::infinity();
  
  Vec2d lv(current_localize_.x(), current_localize_.y());
  pnc::SLPoint lv_sl;
  for (const auto& reference_line : reference_lines) {
    if (!reference_line.XYToSL(lv, &lv_sl)) {
      continue;
    }

    if (std::fabs(lv_sl.l()) < min_dis) {
      min_dis = std::fabs(lv_sl.l());
      lane_id_ = reference_line.id();
    }
  }
}

void LeadVehicle::PolynomialPathFromCartesian(
    std::vector<SXYPoint>* const points) {
  points->clear();

  auto coeffs = CalculateCubicPolyCurve(
      0.0, 0.0, std::tan(ego_heading_),
      histroy_trajectory_.front().x() - origin_.x(),
      histroy_trajectory_.front().y() - origin_.y(),
      std::tan(histroy_trajectory_.front().theta()));

  SXYPoint pt;
  double streight_line_k = std::tan(ego_heading_);
  for (double x = -kRetainLength; x < 0.0; x += 0.2) {
    pt.x = x + origin_.x();
    pt.y = streight_line_k * x + origin_.y();
    if (points->empty()) {
      pt.s = 0.0;
    } else {
      pt.s = points->back().s + std::hypot(pt.x - points->back().x, pt.y - points->back().y);
    }
    points->emplace_back(pt);
  }

  if (!points->empty() && (points->back().s > kRetainLength)) {
    double delete_s = points->back().s - kRetainLength;
    auto it = points->begin();
    while (it != points->end() && it->s < delete_s) {
      ++it;
    }
    points->erase(points->begin(), it);
  }

  if (!points->empty()) {
    double start_s = points->front().s;
    for (auto& pt : *points) {
      pt.s -= start_s;
    }
  }

  double max_x = histroy_trajectory_.front().x() - origin_.x();
  for (double x = 0.0; x < max_x; x += 0.2) {
    pt.x = x + origin_.x();
    pt.y = x * (x * (x * coeffs(3) + coeffs(2)) + coeffs(1)) + coeffs(0) + origin_.y();
    if (points->empty()) {
      pt.s = 0.0;
    } else {
      pt.s = points->back().s + std::hypot(pt.x - points->back().x, pt.y - points->back().y);
    }
    points->emplace_back(pt);
  }
}

void LeadVehicle::PolynomialPathFromFrenet(
    const ReferenceLine& reference_line,
    std::vector<SXYPoint>* const points) {
  points->clear();

  SLPoint ego_sl, lv_sl;
  reference_line.XYToSL(origin_, &ego_sl);
  if (std::fabs(ego_sl.l()) < 2.0) {
    ego_sl.set_l(0.0);
  }
  reference_line.XYToSL(Vec2d(histroy_trajectory_.front().x(),
                              histroy_trajectory_.front().y()), 
                        &lv_sl);
  
  auto coeffs = QuinticPolynomialCurve(ego_sl.l(), 0.0, 0.0, 
                                       lv_sl.l(), 0.0, 0.0,
                                       lv_sl.s() - ego_sl.s());

  auto func = [](const Eigen::VectorXd& coeffs, const double s) {
    return s * (s * (s * (s * (s * coeffs(5) + coeffs(4)) + coeffs(3)) + coeffs(2)) + coeffs(1)) + coeffs(0);
  };

  SLPoint sample_sl_pt;
  Vec2d sample_xy_pt;
  SXYPoint pt;
  double start_s = std::max(0.0, ego_sl.s() - kRetainLength);
  for (double s = start_s; s < lv_sl.s(); s += 0.5) {
    sample_sl_pt.set_s(s);
    double delat_s = s - ego_sl.s();
    sample_sl_pt.set_l(func(coeffs, delat_s));
    if (delat_s < 0.0) {
      sample_sl_pt.set_l(ego_sl.l());
    }
    reference_line.SLToXY(sample_sl_pt, &sample_xy_pt);

    pt.x = sample_xy_pt.x();
    pt.y = sample_xy_pt.y();
    if (points->empty()) {
      pt.s = 0.0;
    } else {
      pt.s = points->back().s + std::hypot(pt.x - points->back().x, pt.y - points->back().y);
    }
    points->emplace_back(pt);
  }
}

std::vector<pnc::PathPoint> LeadVehicle::GenerateReferencePoints(
    const std::vector<SXYPoint>& points) {
  std::vector<double> s_vec, x_vec, y_vec;
  SmoothPointsSample(points, &s_vec, &x_vec, &y_vec);

  Eigen::Map<Eigen::VectorXd> s_data(s_vec.data(), s_vec.size());
  Eigen::Map<Eigen::VectorXd> x_data(x_vec.data(), x_vec.size());
  Eigen::Map<Eigen::VectorXd> y_data(y_vec.data(), y_vec.size());
  
  double weight_position = 0.01;
  pnc::CubicSplineSmoother spline_xs, spline_ys;
  spline_xs.Init(s_data, x_data, weight_position);
  spline_ys.Init(s_data, y_data, weight_position);

  std::vector<PathPoint> smoothed_path_points;
  pnc::PathPoint path_point;
  for (double s = s_vec.front(); s <= s_vec.back(); s += 0.5) {
    ConstructPointFromSpline(s, &spline_xs, &spline_ys, &path_point);
    smoothed_path_points.push_back(path_point);
  }

  return smoothed_path_points;
}

void LeadVehicle::ConstructPointFromSpline(
    const double s,
    pnc::CubicSplineSmoother* const spline_xs,
    pnc::CubicSplineSmoother* const spline_ys,
    PathPoint* const point) {

  auto get_kappa = [](Eigen::Vector3d const& x_dx_d2x,
                      Eigen::Vector3d const& y_dy_d2y) {
    return (x_dx_d2x(1) * y_dy_d2y(2) - y_dy_d2y(1) * x_dx_d2x(2)) /
           std::pow(x_dx_d2x(1) * x_dx_d2x(1) + y_dy_d2y(1) * y_dy_d2y(1), 1.5);
  };

  size_t piece_idx = spline_xs->CalPieceIndex(s);
  Eigen::Vector3d x_dx_d2x = spline_xs->Evaluate(s, piece_idx);
  Eigen::Vector3d y_dy_d2y = spline_ys->Evaluate(s, piece_idx);
  point->set_x(x_dx_d2x(0) + origin_.x());
  point->set_y(y_dy_d2y(0) + origin_.y());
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

void LeadVehicle::SmoothPointsSample(
    const std::vector<SXYPoint>& points,
    std::vector<double>* const s_vec,
    std::vector<double>* const x_vec,
    std::vector<double>* const y_vec) {
  s_vec->clear();
  x_vec->clear();
  y_vec->clear();

  constexpr double kSplineOrder = 3;
  constexpr double kSplineLength = 20.0;

  double supplement_length = points.empty() ? 0.0 : points.back().s - points.front().s;
  double history_length = accumulate_s_.empty() ? 0.0 : accumulate_s_.back() - accumulate_s_.front();
  double preditction_length = (prediction_trajectroy_.empty() ? 
                               0.0 : prediction_trajectroy_.back().path_point().s() - 
                                     prediction_trajectroy_.front().path_point().s());

  double total_length = supplement_length + history_length + preditction_length;

  ADEBUG << "supplement_length: " << supplement_length;
  ADEBUG << "history_length: " << history_length;
  ADEBUG << "preditction_length: " << preditction_length;
  ADEBUG << "total_length: " << total_length;

  const double spline_length = std::fmin(total_length / kSplineOrder, 
                                         kSplineLength);

  int sampled_sum = 0;
  double s = 0.0;
  for (const auto& pt : points) {
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(pt.x - origin_.x()); 
      y_vec->push_back(pt.y - origin_.y());
      sampled_sum = 1;
    } else if (pt.s -  s_vec->back() >= spline_length) {
      s += (pt.s - s_vec->back());
      s_vec->push_back(s);
      x_vec->push_back(pt.x - origin_.x()); 
      y_vec->push_back(pt.y - origin_.y());
      sampled_sum = 1;
    }

    if (s_vec->back() > kReferenceLineMaxLength) {
      return;
    }
  }
  ADEBUG << (sampled_sum == 1 ? "sample supplement points" : "NOT sample supplement points");
  
  int sampled_his = 0;
  int num = static_cast<int>(histroy_trajectory_.size());
  for (int i = 0; i < num; ++i) {
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(histroy_trajectory_.at(i).x() - origin_.x()); 
      y_vec->push_back(histroy_trajectory_.at(i).y() - origin_.y());
      sampled_his = 1;
    } else if (accumulate_s_.at(i) + supplement_length - s_vec->back() >= spline_length) {
      s = accumulate_s_.at(i) + supplement_length;
      s_vec->push_back(s);
      x_vec->push_back(histroy_trajectory_.at(i).x() - origin_.x()); 
      y_vec->push_back(histroy_trajectory_.at(i).y() - origin_.y());
      sampled_his = 1;
    }

    if (s_vec->back() > kReferenceLineMaxLength) {
      return;
    }
  }
  ADEBUG << (sampled_his == 1 ? "sample history points" : "NOT sample history points");

  int sampled_pre = 0;
  for (const auto& pt : prediction_trajectroy_) {
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(pt.path_point().x() - origin_.x()); 
      y_vec->push_back(pt.path_point().y() - origin_.y());
      sampled_pre = 1;
    } else if (pt.path_point().s() + supplement_length + history_length - s_vec->back() >= spline_length) {
      s = pt.path_point().s() + supplement_length + history_length;
      s_vec->push_back(s);
      x_vec->push_back(pt.path_point().x() - origin_.x()); 
      y_vec->push_back(pt.path_point().y() - origin_.y());
      sampled_pre = 1;
    }

    if (s_vec->back() > kReferenceLineMaxLength) {
      return;
    }
  } 
  ADEBUG << (sampled_pre == 1 ? "sample prediction points" : "NOT sample prediction points");
}

void LeadVehicle::SetReferenceLineProperties(
    ReferenceLine* const reference_line) {
  // ID
  reference_line->set_id(std::to_string(virtual_lane_id_));
  reference_line->set_left_lane_id("");
  reference_line->set_right_lane_id("");

  // Width infos
  reference_line->set_lane_width(3.75);

  // speed infos
  reference_line->set_min_speed_limit(0.0 / 3.6);
  reference_line->set_max_speed_limit(120.0 / 3.6);

  // lane marking infos
  reference_line->set_left_lane_marking_type(pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  reference_line->set_right_lane_marking_type(pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);

    // lane property infos
  reference_line->set_lane_order(pnc::LaneOrder::FIRST_LANE);
  reference_line->set_lane_type(pnc::LaneType::LAT_NORMA);
  reference_line->set_restricted_lane_type(pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE);
  reference_line->set_is_emergency_lane(false);
  reference_line->set_is_death_lane(false, 500.0); 
  reference_line->set_is_recommended_lane(true);
  
  SLPoint history_path_start_sl, history_path_end_sl;
  reference_line->XYToSL(
      Vec2d(histroy_trajectory_.front().x(), 
            histroy_trajectory_.front().x()),
      &history_path_start_sl);

  reference_line->XYToSL(
      Vec2d(histroy_trajectory_.back().x(), 
            histroy_trajectory_.back().x()),
      &history_path_end_sl);

  reference_line->set_platooning_property(
      PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH,
      std::to_string(virtual_lane_id_),
      lane_id_,
      history_path_start_sl.s(),
      history_path_end_sl.s());
}

Eigen::VectorXd LeadVehicle::CalculateCubicPolyCurve(
    const double x_0, const double y_0, const double dy_0,
    const double x_1, const double y_1, const double dy_1) {
  double x_0_2 = x_0 * x_0;
  double x_0_3 = x_0_2 * x_0;
  double x_1_2 = x_1 * x_1;
  double x_1_3 = x_1_2 * x_1;

  Eigen::MatrixXd A(4, 4);
  A << 1, x_0, x_0_2, x_0_3,
       0, 1, 2 * x_0, 3 * x_0_2,
       1, x_1, x_1_2, x_1_3,
       0, 1, 2 * x_1, 3 * x_1_2;

  Eigen::VectorXd y(4);
  y << y_0, dy_0, y_1, dy_1;
  Eigen::VectorXd coeffs = A.colPivHouseholderQr().solve(y);
  return coeffs;
}

Eigen::VectorXd LeadVehicle::QuinticPolynomialCurve(
    const double x0, const double dx0, const double ddx0, 
    const double x1, const double dx1, const double ddx1, const double p) {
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

void LeadVehicle::CreateObstacle() {
  box_ = pnc::Box2d(
      current_localize_.x(), current_localize_.y(), 
      current_localize_.theta(), length_, width_);
  
  obstacle_ptr_ = std::move(Obstacle::CreateObstacle(
      id_, speed_, accelerate_, box_, prediction_trajectroy_, true));
}

void LeadVehicle::CalculateLaneChangeProperty(
    const std::list<ReferenceLine>& reference_lines) {
  is_lane_change_ = false;
  lane_change_direction_ = pnc::TurnSignal::TURN_NONE;

  if (reference_lines.empty() || 
      reference_lines.size() == 1 ||
      lane_id_ == "") {
    return;
  }
  
  bool go_streight = true;
  for (const auto& pt : prediction_trajectroy_) {
    if (std::fabs(pt.path_point().theta() - current_path_point_.theta()) > pnc::kMathEpsilon) {
      go_streight = false;
      break;
    }
  }

  if (go_streight) {
    return;
  }

}

} // namespace planning
} // namespace deepway