/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/path_optimizer/truck_model_optimizer.h"

#include <cmath>

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/math_utils.h"
#include "common/logger/logger.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

using deepway::pnc::TaskConfig;
using deepway::pnc::TruckConfigProvider;
using deepway::pnc::TruckStateProvider;
using deepway::pnc::PathPoint;
using deepway::pnc::TrajectoryPoint;
using deepway::pnc_map::ReferenceLine;
using deepway::pnc::kMathEpsilon;


TruckModelOptimizer::TruckModelOptimizer() 
    : pnc::QPSolver(5000) {}

void TruckModelOptimizer::Init() {
  truck_config_ = TruckConfigProvider::GetConfig();
  const double max_steer_angle = pnc::ToRadian(
      truck_config_.tractor_config().max_steer_angle() /
      truck_config_.tractor_config().steer_ratio());
  const double max_steer_angle_rate = pnc::ToRadian(
      truck_config_.tractor_config().max_steer_angle_rate() /
      truck_config_.tractor_config().steer_ratio());
  kappa_limit_ = std::tan(max_steer_angle) / 
      truck_config_.tractor_config().wheel_base();
  dkappa_limit_ = std::tan(max_steer_angle_rate) / 
      truck_config_.tractor_config().wheel_base();
  CalculateTractorCornerTheta();
  CalculateTrailerCornerTheta();
}

void TruckModelOptimizer::set_weights(
    const PathOptimizerWeights& weights) {
  weights_ = weights;
}

void TruckModelOptimizer::set_cruise_speed(
    const double speed) {
  cruise_speed_ = speed;
}

bool TruckModelOptimizer::OptimizePath(
    const ReferenceLine& reference_line,
    const PathPoint& start_point,
    const PathBoundary& boundary) {
  // 1. calculate local virables
  CalculateLoacalVirables(start_point, boundary);

  // 2. calculate reference points
  CalculateReferencePoints(reference_line);

  // 3. calculate equilibrium points
  CalculateEquilibriumPoints(start_point);

  // 4. check
  if (!Check()) {
    AERROR << "Input of TruckModelOptimizer ERROR.";
    return false;
  }

  // 5. calculate start point constraint
  CalculateStartPointConstraint(start_point);

  // 6. construct optimizal problem and solve
  if (!Optimize()) {
    AERROR << "Optimize of TruckModelOptimizer ERROR.";
    return false;
  }

  return true;
}

bool TruckModelOptimizer::GetOptimizePath(
    PathData* const path_data) {

  std::vector<pnc::FrenetFramePoint> frenet_points;
  for (int i = 0; i < num_of_knots_; ++i) {
    pnc::FrenetFramePoint pt;
    pt.set_l(solution_[num_of_state_ * i]);
    pt.set_tractor_heading_error(solution_[num_of_state_ * i + 1]);
    if (TruckStateProvider::is_trailer_jointed()) {
      pt.set_trailer_heading_error(solution_[num_of_state_ * i + 2]);
    }
    if (i < num_of_knots_ - 1) {
      pt.set_kappa(solution_[num_of_state_ * num_of_knots_ + i]);
    } else {
      pt.set_kappa(solution_.back());
    }
    frenet_points.push_back(pt);
  }

  path_data->set_reference_points(reference_points_);
  if (!path_data->set_frenet_points(frenet_points)) {
    return false;
  }
  return true;
}

void TruckModelOptimizer::CalculateStartPointConstraint(
  const PathPoint& start_point) {
  const PathPoint& reference_point = reference_points_.front();
  const double l = pnc::Distance(start_point, reference_point);
  const double dx = start_point.x() - reference_point.x();
  const double dy = start_point.y() - reference_point.y();
  const double cross = dy * std::cos(reference_point.theta()) - 
                       dx * std::sin(reference_point.theta());

  start_point_constraint_.set_l((cross > 0.0 ? 1.0 : -1.0) * l);
  start_point_constraint_.set_tractor_heading_error(
    pnc::NormalizeAngle(start_point.theta() - reference_point.theta()));
  start_point_constraint_.set_trailer_heading_error(
    pnc::NormalizeAngle(start_point.theta_sub() - start_point.theta()));
  start_point_constraint_.set_kappa(start_point.kappa());
}

void TruckModelOptimizer::CalculateKernelAndOffset(
    std::vector<c_float>* const P_data, 
    std::vector<c_int>* const P_indices, 
    std::vector<c_int>* const P_indptr,
    std::vector<c_float>* const q) {

  P_data->clear(); P_indices->clear(); P_indptr->clear();
  q->resize(kernel_dim_, 0.0);
  std::vector<std::vector<std::pair<c_int, c_float>>> columns(kernel_dim_);
  int value_index = 0;

  CalculateStateCostTerm(&columns, &value_index, q);

  CalculateControlCostTerm(&columns, &value_index);
  
  int ind_p = 0;
  for (int i = 0; i < kernel_dim_; ++i) {
    P_indptr->push_back(ind_p);
    for (const auto& row_data_pair : columns[i]) {
      P_data->push_back(row_data_pair.second * 2.0);
      P_indices->push_back(row_data_pair.first);
      ++ind_p;
    }
  }
  P_indptr->push_back(ind_p);
}

void TruckModelOptimizer::CalculateAffineConstraint(
    std::vector<c_float>* const A_data, 
    std::vector<c_int>* const A_indices, 
    std::vector<c_int>* const A_indptr, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds) {

  int num_of_constraints = 19 * num_of_knots_ - 14;
  if (TruckStateProvider::is_trailer_jointed()) {
    num_of_constraints = 19 * num_of_knots_ - 14;
  } else {
    num_of_constraints = 13 * num_of_knots_ - 10;
  }
  lower_bounds->resize(num_of_constraints);
  upper_bounds->resize(num_of_constraints);
  std::vector<std::vector<std::pair<c_int, c_float>>> variables(kernel_dim_);
  int constraint_index = 0;
  
  // 1. start point constraint, 4 or 3
  AddStartPointConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 2. equality constraint, truck model, 3(N - 1) 0r 2(N - 1)
  AddKinematicsConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 3. TODO(mpt)::end state constraint, do not set now

  // 4. Virables upper and lower limits constraints: 4N - 3 or 3N - 3
  AddUpperAndLowerConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);
  
  // 5. Tractro trie position constraints, in lane and no obstalce collision: 4(N-1)
  AddTractorEdgeInLaneAndNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);
  
  // 6.Trailer trie position constraints, in lane and no obstalce collision: 2(N-1) or 0
  AddTrailerEdgeInLaneAndNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);
  
  // 7.Tractor corner position constraints, no obstalce collision: 4(N-1)
  AddTractorEdgeNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);
  
  // 8.Trailer corner position constraints, no obstalce collision: 2(N-1) or 0
  AddTrailerEdgeNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  int ind_p = 0;
  for (int i = 0; i < kernel_dim_; ++i) {
    A_indptr->push_back(ind_p);
    for (const auto& variable_nz : variables[i]) {
      A_data->push_back(variable_nz.second);
      A_indices->push_back(variable_nz.first);
      ++ind_p;
    }
  }
  A_indptr->push_back(ind_p);
}

void TruckModelOptimizer::CalculateTractorCornerTheta() {
  const auto& tractor_param = truck_config_.tractor_config();
  const double wheel_base = tractor_param.wheel_base();
  const double front_oh = tractor_param.front_overhang_length();
  const double rear_oh = -tractor_param.back_overhang_length();
  const double width = tractor_param.width() / 2;

  const double theta_1 = std::atan(width / (wheel_base + front_oh));
  const double theta_2 = std::atan(width / wheel_base);
  const double theta_7 = -std::atan(width / wheel_base);
  const double theta_8 = -std::atan(width / (wheel_base + front_oh));
  const double theta_3 = M_PI_2;
  const double theta_6 = -M_PI_2;
  const double theta_4 = std::atan(width / rear_oh);
  const double theta_5 = -std::atan(width / rear_oh);
  tractor_corner_theta_ = 
      {theta_1, theta_2, theta_3, theta_4, theta_5, theta_6, theta_7, theta_8};
}

void TruckModelOptimizer::CalculateTrailerCornerTheta() {
  const auto& trailer_param = truck_config_.trailer_config();
  const double wheel_base = -trailer_param.wheel_base();
  const double front_oh = trailer_param.front_overhang_length();
  const double rear_oh = -trailer_param.back_overhang_length();
  const double width = trailer_param.width() / 2;

  const double theta_1 = std::atan(width / front_oh);
  const double theta_8 = -std::atan(width / front_oh);
  const double theta_2 = M_PI_2;
  const double theta_7 = -M_PI_2;
  const double theta_3 = std::atan(width / wheel_base);
  const double theta_6 = -std::atan(width / wheel_base);
  const double theta_4 = std::atan(width / (wheel_base + rear_oh));
  const double theta_5 = -std::atan(width / (wheel_base + rear_oh));
  trailer_corner_theta_ = 
      {theta_1, theta_2, theta_3, theta_4, theta_5, theta_6, theta_7, theta_8};
}

void TruckModelOptimizer::CalculateReferencePoints(
    const ReferenceLine& reference_line) {
  reference_points_.clear();

  const PathPoint& start_reference_pt = 
    reference_line.GetReferencePoint(
        planning_start_point_.x(), planning_start_point_.y());
  const PathPoint& end_reference_pt = 
    reference_line.GetReferencePoint(planning_end_s_);

  reference_points_.push_back(start_reference_pt);
  int index = 1;
  const double splice = FLAGS_gradually_discretization_splice;
  
  const auto& origin_reference_points = reference_line.reference_points();
  for (int i = 0, splice_index = 1; i < origin_reference_points.size();) {
    const auto& pt = origin_reference_points[i];
    if (pt.s() < start_reference_pt.s() + kMathEpsilon) {
      i += splice_index;
      continue;
    }
    if (pt.s() > planning_end_s_ - kMathEpsilon) {
      break;
    }

    double delta_s = pt.s() - reference_points_.back().s();
    index_delta_s_map_.insert(std::pair<int, double>(index, delta_s));
    ++index;

    reference_points_.push_back(pt);
    // gradually discretization
    if (FLAGS_enable_gradually_discretization && 
        pt.s() > start_reference_pt.s() + splice_index * splice) {
      ++splice_index;
    }
    i += splice_index;
  }

  double delta_s = end_reference_pt.s() - reference_points_.back().s();
  index_delta_s_map_.insert(std::pair<int, double>(index, delta_s));

  reference_points_.push_back(end_reference_pt);
  num_of_knots_ = reference_points_.size();

  if (TruckStateProvider::is_trailer_jointed()) {
    num_of_state_ = 3;
    kernel_dim_ = 4 * num_of_knots_ - 1;
  } else {
    num_of_state_ = 2;
    kernel_dim_ = 3 * num_of_knots_ - 1;
  }
}

void TruckModelOptimizer::CalculateEquilibriumPoints(
    const PathPoint& planning_start_point) {
  equilibrium_points_.clear();
  double last_tailer_heading = planning_start_point.theta_sub();
  double last_s = reference_points_.front().s();
  const double wheel_base = truck_config_.trailer_config().wheel_base();

  for (const auto& point : reference_points_) {
    EquilibriumPoint equilibrium_point;
    equilibrium_point.l = 0.0;
    equilibrium_point.theta = 0.0;
    double delta_s = point.s() - last_s;
    double trailer_heading = last_tailer_heading + 
        delta_s * std::sin(point.theta() - last_tailer_heading) / wheel_base;
    equilibrium_point.beta = pnc::NormalizeAngle(trailer_heading - point.theta());
    equilibrium_point.kappa = point.kappa();
    equilibrium_points_.push_back(equilibrium_point);

    last_tailer_heading = trailer_heading;
    last_s = point.s();
  }
}

TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTrailerLaterOffsetCoeffByIndex(
    const size_t index) {
  const auto& trailer_param = truck_config_.trailer_config();
  const double wheel_base = -trailer_param.wheel_base();
  
  Partial coeff;
  const double road_kappa = reference_points_[index].kappa();
  if (std::fabs(road_kappa) < pnc::kMathEpsilon) {
    coeff.error_y = 1.0;
    coeff.error_theta = wheel_base;
    coeff.beta = wheel_base;
    coeff.kappa = 0.0;
    coeff.constant = 0.0;
  } else if (road_kappa > 0.0) {
    coeff.error_y = 1.0 / road_kappa / Denominator(road_kappa, wheel_base, 0.0);
    coeff.error_theta = wheel_base / road_kappa / Denominator(road_kappa, wheel_base, 0.0);
    coeff.beta = coeff.error_theta;
    coeff.kappa = 0.0;
    coeff.constant = -Denominator(road_kappa, wheel_base, 0.0) + 1.0 / road_kappa;
  } else {
    coeff.error_y = -1.0 / road_kappa / Denominator(road_kappa, wheel_base, 0.0);
    coeff.error_theta = -wheel_base / road_kappa / Denominator(road_kappa, wheel_base, 0.0);
    coeff.beta = coeff.error_theta;
    coeff.kappa = 0.0;
    coeff.constant = Denominator(road_kappa, wheel_base, 0.0) + 1.0 / road_kappa;
  }
  return coeff;
}

TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTractorEdgeLaterOffsetCoeff(
    const size_t index, const CornerType& type) {
  const double road_kappa = reference_points_[index].kappa();
  double l, w, d;
  GetTractorCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(road_kappa) < kMathEpsilon) {
    partial.error_y = 1.0;
    partial.error_theta = l;
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = -w;
    return partial;
  }
  
  size_t theta_index = static_cast<size_t>(type);
  const double theta = tractor_corner_theta_[theta_index - 1];

  if (road_kappa > 0.0) {
    partial.error_y = (1 - road_kappa * d * std::sin(theta)) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.error_theta = d * std::cos(theta) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = -Denominator(road_kappa, d, theta) +
        1.0 / road_kappa;
  } else {
    partial.error_y = -(1 - road_kappa * d * std::sin(theta)) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.error_theta = -d * std::cos(theta) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = Denominator(road_kappa, d, theta) +
        1.0 / road_kappa;
  }
  return partial;
}
  
TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTrailerEdgeLaterOffsetCoeff(
    const size_t index, const CornerType& type) {
  const double road_kappa = reference_points_[index].kappa();
  double l, w, d;
  GetTrailerCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(road_kappa) < kMathEpsilon) {
    partial.error_y = 1.0;
    partial.error_theta = l;
    partial.beta = l;
    partial.kappa = 0.0;
    partial.constant = -w;
    return partial;
  }
  
  size_t theta_index = static_cast<size_t>(type);
  const double theta = trailer_corner_theta_[theta_index - 1];

  if (road_kappa > 0.0) {
    partial.error_y = (1 - road_kappa * d * std::sin(theta)) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.error_theta = d * std::cos(theta) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.beta = partial.error_theta;
    partial.kappa = 0.0;
    partial.constant = -Denominator(road_kappa, d, theta) +
        1.0 / road_kappa;
  } else {
    partial.error_y = -(1 - road_kappa * d * std::sin(theta)) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.error_theta = -d * std::cos(theta) 
        / road_kappa / Denominator(road_kappa, d, theta);
    partial.beta = partial.error_theta;
    partial.kappa = 0.0;
    partial.constant = Denominator(road_kappa, d, theta) +
        1.0 / road_kappa;
  }
  return partial;
}

void TruckModelOptimizer::GetTractorCornerParams(
    const CornerType& type,
    double* const l, double* const w, double* const d) {
  const auto& tractor_param = truck_config_.tractor_config();
  const double wheel_base = tractor_param.wheel_base();
  const double front_oh = tractor_param.front_overhang_length();
  const double rear_oh = tractor_param.back_overhang_length();
  const double width = tractor_param.width() / 2;

  if (type == CornerType::LEFT_FRONT_CORNER) {
    *l = wheel_base + front_oh;
    *w = -width;
    *d = std::hypot(*l, *w);
  } else if (type == CornerType::LEFT_FRONT_AXLE) {
    *l = wheel_base;
    *w = -width;
    *d = std::hypot(*l, *w);
  } else if (type == CornerType::LEFT_REAR_AXLE) {
    *l = 0;
    *w = -width;
    *d = std::hypot(*l, *w); 
  } else if (type == CornerType::LEFT_REAR_CORNER) {
    *l = -rear_oh;
    *w = -width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_REAR_CORNER) {
    *l = -rear_oh;
    *w = width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_REAR_AXLE) {
    *l = 0;
    *w = width;
    *d = std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_FRONT_AXLE) {
    *l = wheel_base;
    *w = width;
    *d = std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_FRONT_CORNER) {
    *l = wheel_base + front_oh;
    *w = width;
    *d = std::hypot(*l, *w); 
  }
}

void TruckModelOptimizer::GetTrailerCornerParams(
    const CornerType& type,
    double* const l, double* const w, double* const d) {
  const auto& trailer_param = truck_config_.trailer_config();
  const double wheel_base = trailer_param.wheel_base();
  const double front_oh = trailer_param.front_overhang_length();
  const double rear_oh = trailer_param.back_overhang_length();
  const double width = trailer_param.width() / 2;

  if (type == CornerType::LEFT_FRONT_CORNER) {
    *l = front_oh;
    *w = -width;
    *d = std::hypot(*l, *w);
  } else if (type == CornerType::LEFT_FRONT_AXLE) {
    *l = 0;
    *w = -width;
    *d = std::hypot(*l, *w);
  } else if (type == CornerType::LEFT_REAR_AXLE) {
    *l = -wheel_base;
    *w = -width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::LEFT_REAR_CORNER) {
    *l = -wheel_base - rear_oh;
    *w = -width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_REAR_CORNER) {
    *l = -wheel_base - rear_oh;
    *w = width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_REAR_AXLE) {
    *l = -wheel_base;
    *w = width;
    *d = -std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_FRONT_AXLE) {
    *l = 0;
    *w = width;
    *d = std::hypot(*l, *w); 
  } else if (type == CornerType::RIGHT_FRONT_CORNER) {
    *l = front_oh;
    *w = width;
    *d = std::hypot(*l, *w); 
  }
}

double TruckModelOptimizer::CalculateBestLaterOffsetParam(
    const size_t index) {
  // use experience data
  return weights_.area();
}

void TruckModelOptimizer::UintQuadraticForm(
    const size_t index, 
    Eigen::MatrixXd* const H, Eigen::MatrixXd* const G) {

  const double k = CalculateBestLaterOffsetParam(index);
  const Partial& partial = 
      CalculateTrailerLaterOffsetCoeffByIndex(index);

  (*H)(0, 0) = std::pow(k + partial.error_y, 2);
  (*H)(0, 1) = (k + partial.error_y) * partial.error_theta;
  (*H)(0, 2) = (k + partial.error_y) * partial.beta;
            
  (*H)(1, 0) = (*H)(0, 1);
  (*H)(1, 1) = std::pow(partial.error_theta, 2) + weights_.theta();
  (*H)(1, 2) = partial.error_theta * partial.beta;
            
  (*H)(2, 0) = (*H)(0, 2);
  (*H)(2, 1) = (*H)(1, 2);
  (*H)(2, 2) = std::pow(partial.beta, 2) + weights_.beta();
            
  (*G)(0, 0) = (k + partial.error_y) * partial.constant;
  (*G)(1, 0) = partial.error_theta * partial.constant;
  (*G)(2, 0) = partial.beta * partial.constant;
}

void TruckModelOptimizer::CalculateTruckStateSpace(
    const double kappa, const double delta_s,
    Eigen::MatrixXd* const sys, Eigen::MatrixXd* const control, 
    Eigen::MatrixXd* const dis) {
  
  const double trailer_wb = truck_config_.trailer_config().wheel_base();
  const double tractor_rear_axle_to_hitch = 
      truck_config_.tractor_rear_axle_to_hitch();
  
  // in highway, let bate = 0, so donot need equilibrium point
  (*sys)(0, 0) = 1.0;
  (*sys)(0, 1) = delta_s;
  (*sys)(0, 2) = 0.0;
  (*sys)(1, 0) = -delta_s * kappa * kappa;
  (*sys)(1, 1) = 1.0;
  (*sys)(1, 2) = 0.0;
  (*sys)(2, 0) = delta_s * kappa * kappa * (trailer_wb + tractor_rear_axle_to_hitch) / trailer_wb;
  (*sys)(2, 1) = 0.0;
  (*sys)(2, 2) = 1.0 - delta_s / trailer_wb;

  (*control)(0, 0) = 0.0;
  (*control)(1, 0) = delta_s;
  (*control)(2, 0) = -delta_s * (tractor_rear_axle_to_hitch + trailer_wb) / trailer_wb;

  (*dis)(0, 0) = 0.0;
  (*dis)(1, 0) = -delta_s * kappa;
  (*dis)(2, 0) = 0.0;
}

double TruckModelOptimizer::CalculateTractorStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  const auto& equilibrium_point = equilibrium_points_[index];

  return reference_point.s() + length * std::cos(equilibrium_point.theta);
}

double TruckModelOptimizer::CalculateTrailerStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  const auto& equilibrium_point = equilibrium_points_[index];

  return reference_point.s() + 
         length * std::cos(equilibrium_point.theta + equilibrium_point.beta);
}

std::pair<double, double> 
TruckModelOptimizer::CalculateBoundByS(
    const std::vector<std::pair<double, double>>& bounds,
    const double s) {
  double delta_s = s - boundary_start_s_;
  size_t num_of_bound = bounds.size();
  size_t front_index = std::fmax(std::fmin(
      std::floor(delta_s / boundary_delta_s_), num_of_bound - 1), 0);
  size_t back_index = std::fmin(std::fmax(
      std::ceil(delta_s / boundary_delta_s_), 0), num_of_bound - 1);
  
  // conservative strategy
  std::pair<double, double> bound;
  bound.first = std::fmax(bounds[front_index].first, bounds[back_index].first);
  bound.second = std::fmin(bounds[front_index].second, bounds[back_index].second);
  return bound;
}

void TruckModelOptimizer::CalculateLoacalVirables(
    const pnc::PathPoint& start_point,
    const PathBoundary& boundary) {
  
  path_boundary_ = boundary;
  boundary_start_s_ = boundary.start_s();
  boundary_delta_s_ = boundary.delta_s();
  boundary_end_s_ = boundary_start_s_ + boundary.Length();

  planning_start_point_ = start_point;
  planning_end_s_ = boundary_end_s_ - 
      truck_config_.tractor_config().wheel_base() -
      truck_config_.tractor_config().front_overhang_length();
}

bool TruckModelOptimizer::Check() {
  if (boundary_start_s_ > boundary_end_s_ - kMathEpsilon) {
    AERROR << "Start_s >= End_s of boundary";
    return false;
  }
  if (reference_points_.size() < 2) {
    AERROR << "Reference Points size < 2";
    return false;
  }
  if (equilibrium_points_.size() != reference_points_.size()) {
    AERROR << "Reference Points size is not equal to Equilibrium Points.";
    return false;
  }
  return true;
}

void TruckModelOptimizer::SetWarmStartX() {
  start_x_.resize(kernel_dim_, 0.0);
  for (int i = 0; i < kernel_dim_ && i < solution_.size(); ++i) {
    start_x_.push_back(static_cast<c_float>(solution_[i]));
  }
}

void TruckModelOptimizer::CalculateStateCostTerm(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
    int* const value_index,
    std::vector<c_float>* const q) {
  if (TruckStateProvider::is_trailer_jointed()) {
    Eigen::MatrixXd H(3, 3), G(3, 1);
    for (int i = 0; i < num_of_knots_; ++i) {
      UintQuadraticForm(i, &H, &G);

      columns->at(3 * i).emplace_back(*value_index, H(0, 0));
      columns->at(3 * i + 1).emplace_back(*value_index, H(0, 1));
      columns->at(3 * i + 2).emplace_back(*value_index, H(0, 2));
      ++*value_index;
      columns->at(3 * i).emplace_back(*value_index, H(1, 0));
      columns->at(3 * i + 1).emplace_back(*value_index, H(1, 1));
      columns->at(3 * i + 2).emplace_back(*value_index, H(1, 2));
      ++*value_index;
      columns->at(3 * i).emplace_back(*value_index, H(2, 0));
      columns->at(3 * i + 1).emplace_back(*value_index, H(2, 1));
      columns->at(3 * i + 2).emplace_back(*value_index, H(2, 2));
      ++*value_index;

      q->at(3 * i) = G(0, 0);
      q->at(3 * i + 1) = G(1, 0);
      q->at(3 * i + 2) = G(2, 0);
    }
  } else {
    for (int i = 0; i < num_of_knots_; ++i) {
      columns->at(2 * i).emplace_back(*value_index, weights_.l());
      ++*value_index;
      columns->at(2 * i + 1).emplace_back(*value_index, weights_.theta());
      ++*value_index;
    }
  }
}

void TruckModelOptimizer::CalculateControlCostTerm(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
    int* const value_index) {
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    if (i == 0) {
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(*value_index, weights_.kappa() + weights_.dkappa());
      columns->at(num_of_state_ * num_of_knots_ + i + 1).emplace_back(*value_index, -weights_.dkappa());
      ++*value_index;
    } else if (i == num_of_knots_ - 2) {
      columns->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(*value_index, -weights_.dkappa());
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(*value_index, weights_.kappa() + weights_.dkappa());
      ++*value_index;
    } else {
      columns->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(*value_index, -weights_.dkappa());
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(*value_index, weights_.kappa() + 2 * weights_.dkappa());
      columns->at(num_of_state_ * num_of_knots_ + i + 1).emplace_back(*value_index, -weights_.dkappa());
      ++*value_index;
    }
  }
}

void TruckModelOptimizer::AddStartPointConstraints(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  // start point constraint, lateral offset
  variables->at(0).emplace_back(*constraint_index, 1.0);
  lower_bounds->at(*constraint_index) = start_point_constraint_.l();
  upper_bounds->at(*constraint_index) = start_point_constraint_.l();
  ++*constraint_index;
  // start point constraint, tractor heading
  variables->at(1).emplace_back(*constraint_index, 1.0);
  lower_bounds->at(*constraint_index) = start_point_constraint_.tractor_heading_error();
  upper_bounds->at(*constraint_index) = start_point_constraint_.tractor_heading_error();
  ++*constraint_index;

  if (TruckStateProvider::is_trailer_jointed()) {
    // start point constraint, trailer heading
    variables->at(2).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = start_point_constraint_.trailer_heading_error();
    upper_bounds->at(*constraint_index) = start_point_constraint_.trailer_heading_error();
    ++*constraint_index;
  }
  // start point constraint, kappa
  variables->at(num_of_state_ * num_of_knots_).emplace_back(*constraint_index, 1.0);
  lower_bounds->at(*constraint_index) = start_point_constraint_.kappa();
  upper_bounds->at(*constraint_index) = start_point_constraint_.kappa();
  ++*constraint_index;
}

void TruckModelOptimizer::AddKinematicsConstraints(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  Eigen::MatrixXd sys(3, 3), control(3, 1), dis(3, 1);
  if (TruckStateProvider::is_trailer_jointed()) {
    for (int i = 1; i < num_of_knots_; ++i) {
      double kappa = reference_points_[i].kappa();
      double delta_s = index_delta_s_map_.find(i)->second;
      CalculateTruckStateSpace(kappa, delta_s, &sys, &control, &dis);

      // error y
      variables->at(3 * i - 3).emplace_back(*constraint_index, sys(0, 0));
      variables->at(3 * i - 2).emplace_back(*constraint_index, sys(0, 1));
      variables->at(3 * i - 1).emplace_back(*constraint_index, sys(0, 2));
      variables->at(3 * i).emplace_back(*constraint_index, -1.0);
      variables->at(3 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(0, 0));
      lower_bounds->at(*constraint_index) = -dis(0, 0);
      upper_bounds->at(*constraint_index) = -dis(0, 0);
      ++*constraint_index;
      // error theta
      variables->at(3 * i - 3).emplace_back(*constraint_index, sys(1, 0));
      variables->at(3 * i - 2).emplace_back(*constraint_index, sys(1, 1));
      variables->at(3 * i - 1).emplace_back(*constraint_index, sys(1, 2));
      variables->at(3 * i + 1).emplace_back(*constraint_index, -1.0);
      variables->at(3 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(1, 0));
      lower_bounds->at(*constraint_index) = -dis(1, 0);
      upper_bounds->at(*constraint_index) = -dis(1, 0);
      ++*constraint_index;
      // error beta
      variables->at(3 * i - 3).emplace_back(*constraint_index, sys(2, 0));
      variables->at(3 * i - 2).emplace_back(*constraint_index, sys(2, 1));
      variables->at(3 * i - 1).emplace_back(*constraint_index, sys(2, 2));
      variables->at(3 * i + 2).emplace_back(*constraint_index, -1.0);
      variables->at(3 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(2, 0));
      lower_bounds->at(*constraint_index) = -dis(2, 0);
      upper_bounds->at(*constraint_index) = -dis(2, 0);
      ++*constraint_index;
    }
  } else {
    for (int i = 1; i < num_of_knots_; ++i) {
      double kappa = reference_points_[i].kappa();
      double delta_s = index_delta_s_map_.find(i)->second;
      CalculateTruckStateSpace(kappa, delta_s, &sys, &control, &dis);

      // error y
      variables->at(2 * i - 2).emplace_back(*constraint_index, sys(0, 0));
      variables->at(2 * i - 1).emplace_back(*constraint_index, sys(0, 1));
      variables->at(2 * i).emplace_back(*constraint_index, -1.0);
      variables->at(2 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(0, 0));
      lower_bounds->at(*constraint_index) = -dis(0, 0);
      upper_bounds->at(*constraint_index) = -dis(0, 0);
      ++*constraint_index;
      // error theta
      variables->at(2 * i - 2).emplace_back(*constraint_index, sys(1, 0));
      variables->at(2 * i - 1).emplace_back(*constraint_index, sys(1, 1));
      variables->at(2 * i + 1).emplace_back(*constraint_index, -1.0);
      variables->at(2 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(1, 0));
      lower_bounds->at(*constraint_index) = -dis(1, 0);
      upper_bounds->at(*constraint_index) = -dis(1, 0);
      ++*constraint_index;
    }
  }
}

void TruckModelOptimizer::AddUpperAndLowerConstraints(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  
  for (int i = 0; i < num_of_knots_; ++i) {
    // Tractor heading constraints
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = -FLAGS_tractor_heading_error_bound;
    upper_bounds->at(*constraint_index) = FLAGS_tractor_heading_error_bound;
    ++*constraint_index;
  }

  // kappa constraints: N - 1
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    variables->at(num_of_state_ * num_of_knots_ + i).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = -kappa_limit_;
    upper_bounds->at(*constraint_index) = kappa_limit_;
    ++*constraint_index;
  }

  // dkappa constraints, convert to time domain: N - 2
  const double v = (TruckStateProvider::speed() + cruise_speed_) / 2.0 + 
      pnc::kMathEpsilon;
  for (int i = 1; i < num_of_knots_ - 1; ++i) {
    variables->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(*constraint_index, -1.0);
    variables->at(num_of_state_ * num_of_knots_ + i).emplace_back(*constraint_index, 1.0);
    double delta_s = index_delta_s_map_.find(i)->second;
    lower_bounds->at(*constraint_index) = -dkappa_limit_ * delta_s / v;
    upper_bounds->at(*constraint_index) = dkappa_limit_ * delta_s / v;
    ++*constraint_index;
  }

  if (TruckStateProvider::is_trailer_jointed()) {
    // Trailer and Tractor heading error constraints
    for (int i = 0; i < num_of_knots_; ++i) {
      variables->at(num_of_state_ * i + 2).emplace_back(*constraint_index, 1.0);
      lower_bounds->at(*constraint_index) = -FLAGS_trailer_heading_error_bound;
      upper_bounds->at(*constraint_index) = FLAGS_trailer_heading_error_bound;
      ++*constraint_index;
    }
  }
}

void TruckModelOptimizer::AddTractorEdgeInLaneAndNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  double s_hat;
  Partial patial;
  std::pair<double, double> bound;
  // tractor tire position constraints, in lane and no collision
  const double wheel_base_tractor = truck_config_.tractor_config().wheel_base();
  for (int i = 1; i < num_of_knots_; ++i) {
    // left front axle of Tractor
    s_hat = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::LEFT_FRONT_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;
    
    // left rear axle of Tractor
    s_hat = CalculateTractorStationByInIndex(i, 0.0);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::LEFT_REAR_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right rear axle of Tractor
    s_hat = CalculateTractorStationByInIndex(i, 0.0);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::RIGHT_REAR_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right front axle of Tractor
    s_hat = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::RIGHT_FRONT_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;
  }
}

void TruckModelOptimizer::AddTrailerEdgeInLaneAndNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  if (!TruckStateProvider::is_trailer_jointed()) {
    return;
  }
  double s_hat;
  Partial patial;
  std::pair<double, double> bound;
  // trailer tire position constraints, in lane and no collision
  const double wheel_base_trailer = truck_config_.trailer_config().wheel_base();
  for (int i = 1; i < num_of_knots_; ++i) {
    // // left front axle of Trailer
    // s_hat = CalculateTrailerStationByInIndex(i, 0.0);
    // patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::LEFT_FRONT_AXLE);
    // bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    // variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    // variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    // variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    // lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    // upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    // ++*constraint_index;
    
    // left rear axle of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -wheel_base_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::LEFT_REAR_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right rear axle of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -wheel_base_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::RIGHT_REAR_AXLE);
    bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // // right front axle of Trailer
    // s_hat = CalculateTrailerStationByInIndex(i, 0.0);
    // patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::RIGHT_FRONT_AXLE);
    // bound = CalculateBoundByS(path_boundary_.path_boundary(), s_hat);
    
    // variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    // variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    // variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    // lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    // upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    // ++*constraint_index;
  }
}

void TruckModelOptimizer::AddTractorEdgeNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  const double foh_tractor = truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang_length();
  const double roh_tractor = truck_config_.tractor_config().back_overhang_length();

  double s_hat;
  Partial patial;
  std::pair<double, double> bound;

  for (int i = 1; i < num_of_knots_; ++i) {
    // left front corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, foh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::LEFT_FRONT_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);

    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;
    
    // left rear corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, -roh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::LEFT_REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right rear corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, -roh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::RIGHT_REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right front corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, foh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::RIGHT_FRONT_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, patial.error_theta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;
  }
}

void TruckModelOptimizer::AddTrailerEdgeNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  if (!TruckStateProvider::is_trailer_jointed()) {
    return;
  }

  const double foh_trailer = truck_config_.trailer_config().front_overhang_length();
  const double roh_trailer = truck_config_.trailer_config().wheel_base() +
      truck_config_.trailer_config().back_overhang_length();
  
  double s_hat;
  Partial patial;
  std::pair<double, double> bound;

  for (int i = 1; i < num_of_knots_; ++i) {
    // // left front corner of Trailer
    // s_hat = CalculateTrailerStationByInIndex(i, foh_trailer);
    // patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::LEFT_FRONT_CORNER);
    // bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    // variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    // variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    // variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    // lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    // upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    // ++*constraint_index;
    
    // left rear axle of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -roh_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::LEFT_REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // right rear axle of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -roh_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::RIGHT_REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    ++*constraint_index;

    // // right front corner of Trailer
    // s_hat = CalculateTrailerStationByInIndex(i, foh_trailer);
    // patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::RIGHT_FRONT_CORNER);
    // bound = CalculateBoundByS(path_boundary_.obstacle_boundary(), s_hat);
    
    // variables->at(3 * i).emplace_back(*constraint_index, patial.error_y);
    // variables->at(3 * i + 1).emplace_back(*constraint_index, patial.error_theta);
    // variables->at(3 * i + 2).emplace_back(*constraint_index, patial.beta);
    // lower_bounds->at(*constraint_index) = bound.first - patial.constant;
    // upper_bounds->at(*constraint_index) = bound.second - patial.constant;
    // ++*constraint_index;
  }
}

} // namespace planning
} // namespace deepway