/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/path_optimizer/truck_model_optimizer_osqp.h"

#include <algorithm>
#include <cmath>

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/math_utils.h"
#include "common/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/logger.h"
#include "common/math/linear_interpolation.h"

namespace deepway {
namespace planning {

using deepway::pnc::TaskConfig;
using deepway::pnc::TruckConfigProvider;
using deepway::pnc::TruckStateProvider;
using deepway::pnc::PathPoint;
using deepway::pnc::TrajectoryPoint;
using deepway::pnc::kMathEpsilon;


TruckModelOptimizerOSQP::TruckModelOptimizerOSQP() 
    : pnc::QPSolver(5000) {}

void TruckModelOptimizerOSQP::Init() {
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
  half_width_ = truck_config_.tractor_config().width() / 2.0;
}

void TruckModelOptimizerOSQP::set_weights(
    const PathOptimizerWeights& weights) {
  weights_ = weights;
}

void TruckModelOptimizerOSQP::SetSpeedInfo(
    const double init_speed, const double target_speed) {
  init_speed_ = init_speed;
  cruise_speed_ = target_speed;
}

void TruckModelOptimizerOSQP::SetPassThroughTarget(
    const double x, const double y, const double theta) {
  has_pass_through_target_ = true;
  pass_through_target_x_ = x;
  pass_through_target_y_ = y;
  pass_through_target_theta_ = theta;
}

void TruckModelOptimizerOSQP::CalculateTargetInfo(
    const ReferenceLine& reference_line) {
  pass_through_target_l_ = 0.0;
  pass_through_target_theta_error_ = 0.0;
  pass_through_target_index_ = std::numeric_limits<int>::max();

  if (has_pass_through_target_) {
    pnc::SLPoint pass_through_target_pt_sl;
    reference_line.XYToSL(pnc::Vec2d(pass_through_target_x_, pass_through_target_y_), 
                          &pass_through_target_pt_sl);
    double pass_through_target_s = pass_through_target_pt_sl.s();
    pass_through_target_l_ = pass_through_target_pt_sl.l();
    if (std::fabs(pass_through_target_l_) < 0.01) {
      pass_through_target_l_ = 0.0;
    }

    for(int i = 0; i < num_of_knots_; ++i) {
      if (pass_through_target_s <= reference_points_[i].s()) {
        pass_through_target_index_ = i;
        break;
      }
    }
    pass_through_target_index_ = std::max(1, pass_through_target_index_ - 1);

    ADEBUG << "Pass Throught Target x: " << pass_through_target_x_;
    ADEBUG << "Pass Throught Target y: " << pass_through_target_y_;
    ADEBUG << "Pass Throught Target s: " << pass_through_target_s;
    ADEBUG << "Pass Throught Target l: " << pass_through_target_l_;
    ADEBUG << "Pass Throught Target index: " << pass_through_target_index_;
  }

  target_lateral_shift_ = 0.0;
  if (internal_->planning_status().has_lateral_shift_status()) {
    if (internal_->planning_status().lateral_shift_status().type() == 
          LateralShiftStatus::LEFT) {
      target_lateral_shift_ = 
          internal_->planning_status().lateral_shift_status().distance_m();
    } else if (internal_->planning_status().lateral_shift_status().type() == 
                 LateralShiftStatus::RIGHT) {
      target_lateral_shift_ = 
          -internal_->planning_status().lateral_shift_status().distance_m();
    } else {
      target_lateral_shift_ = 0.0;
    }
  }


  if (std::fabs(target_lateral_shift_) < 0.01) {
    target_lateral_shift_ = 0.0;
  }

  ADEBUG << "Lateral Shift Target l: " << target_lateral_shift_;
  
  target_l_.resize(num_of_knots_);
  for (int i = 0; i < num_of_knots_; ++i) {
    if (i < pass_through_target_index_) {
      target_l_[i] = target_lateral_shift_;
    } else {
      target_l_[i] = pass_through_target_l_;
    }
  }
}

void TruckModelOptimizerOSQP::RsetTargetInfo() {
  has_pass_through_target_ = false;
  pass_through_target_x_ = 0.0;
  pass_through_target_y_ = 0.0;
  pass_through_target_theta_ = 0.0;
  pass_through_target_l_ = 0.0;
  pass_through_target_theta_error_ = 0.0;
  pass_through_target_index_ = std::numeric_limits<int>::max();
  target_lateral_shift_ = 0.0;
}


double TruckModelOptimizerOSQP::CalculateLateralConvergenceRate() {
  double init_l = start_point_constraint_.l();
  double init_theta_error = start_point_constraint_.tractor_heading_error();

  double l_convergence_rate = 1.0;
  if (has_pass_through_target_) {
    if (std::fabs(init_l - pass_through_target_l_) < 0.1 && 
        std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI) {
      l_convergence_rate = 1000.0;
    }
  } else {
    double target_l = target_lateral_shift_;
    if (std::fabs(init_l - target_l) < 0.1 &&
        std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI &&
        lane_change_status_.status() == LaneChangeStatus::LANE_FOLLOW) {
      l_convergence_rate = 1000.0;
    }
  }
  return l_convergence_rate;
}

bool TruckModelOptimizerOSQP::OptimizePath(
    const ReferenceLine& reference_line,
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  // 1. Init local virables
  if (!InitLocalVirables(start_point, boundary)) {
    return false;
  }

  // 2. calculate reference points
  CalculateReferencePoints(reference_line);

  // 3. calculate equilibrium points
  // CalculateEquilibriumPoints(start_point);

  // 4. check
  if (!Check()) {
    RsetTargetInfo();
    AERROR << "Input of TruckModelOptimizerOSQP ERROR.";
    return false;
  }

  // 5. calculate start point constraint
  CalculateStartPointConstraint(start_point);

  // 6. calculate target info
  CalculateTargetInfo(reference_line);

  // 7. construct optimizal problem and solve
  if (!Optimize()) {
    RsetTargetInfo();
    AERROR << "Optimize of TruckModelOptimizerOSQP ERROR.";
    return false;
  }

  RsetTargetInfo();
  cost_ = obj_val_;
  status_ = true;
  return true;
}

bool TruckModelOptimizerOSQP::GetOptimizePath(
    PathData* const path_data) {

  std::vector<pnc::FrenetFramePoint> frenet_points;
  for (int i = 0; i < num_of_knots_; ++i) {
    pnc::FrenetFramePoint pt;
    pt.set_s(reference_points_[i].s());
    pt.set_l(solution_[num_of_state_ * i] / scale_factor_[0]);
    pt.set_tractor_heading_error(solution_[num_of_state_ * i + 1] / scale_factor_[1]);
    if (TruckStateProvider::is_trailer_jointed()) {
      pt.set_trailer_heading_error(solution_[num_of_state_ * i + 2] / scale_factor_[2]);
    }
    if (i < num_of_knots_ - 1) {
      pt.set_kappa(solution_[num_of_state_ * num_of_knots_ + i] / scale_factor_[3]);
    } else {
      pt.set_kappa(solution_.back() / scale_factor_[3]);
    }
    frenet_points.push_back(pt);
    // ADEBUG << "l = " << pt.l();
    // ADEBUG << "tractor_heading_error = " << pt.tractor_heading_error();
    // ADEBUG << "trailer_heading_error = " << pt.trailer_heading_error();
    // ADEBUG << "kappa = " << pt.kappa();
    // ADEBUG << "----------------------------------------";
  }
  path_data->set_reference_points(reference_points_);
  if (!path_data->set_frenet_points(frenet_points)) {
    return false;
  }
  return true;
}

void TruckModelOptimizerOSQP::CalculateStartPointConstraint(
  const PathPoint& start_point) {
  const PathPoint& reference_point = reference_points_.front();
  double l = pnc::Distance(start_point, reference_point);
  const double dx = start_point.x() - reference_point.x();
  const double dy = start_point.y() - reference_point.y();
  const double cross = dy * std::cos(reference_point.theta()) - 
                       dx * std::sin(reference_point.theta());

  l = (cross > 0.0 ? 1.0 : -1.0) * l;
  double tractor_theta_error = 
      pnc::NormalizeAngle(start_point.theta() - reference_point.theta());

  double init_kappa = start_point.kappa();
  if (is_replan_ && init_speed_ < 1.0 / 3.6) {
    l = std::fabs(l) < 0.1 ? 0.0 : l;
    tractor_theta_error = std::fabs(tractor_theta_error) < 2.0 / 180.0 * M_PI ? 0.0 : tractor_theta_error;
    init_kappa = reference_point.kappa();
  }

  start_point_constraint_.set_l(l);
  start_point_constraint_.set_tractor_heading_error(tractor_theta_error);
  start_point_constraint_.set_trailer_heading_error(
    pnc::NormalizeAngle(start_point.theta_sub() - start_point.theta()));
  start_point_constraint_.set_kappa(init_kappa);
}

void TruckModelOptimizerOSQP::CalculateKernelAndOffset(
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
      P_data->push_back(row_data_pair.second);
      P_indices->push_back(row_data_pair.first);
      ++ind_p;
    }
  }
  P_indptr->push_back(ind_p);
}

void TruckModelOptimizerOSQP::CalculateAffineConstraint(
    std::vector<c_float>* const A_data, 
    std::vector<c_int>* const A_indices, 
    std::vector<c_int>* const A_indptr, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds) {

  int num_of_constraints = 12 * num_of_knots_ - 10;
  if (TruckStateProvider::is_trailer_jointed()) {
    num_of_constraints = 12 * num_of_knots_ - 10;
  } else {
    num_of_constraints = 10 * num_of_knots_ - 6;
  }
  // AINFO << "num_of_constraints = " << num_of_constraints;
  lower_bounds->resize(num_of_constraints);
  upper_bounds->resize(num_of_constraints);
  std::vector<std::vector<std::pair<c_int, c_float>>> variables(kernel_dim_);
  int constraint_index = 0;

  // 1. start point constraint, 4 or 3
  AddStartPointConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 2. equality constraint, truck model, 3(N - 1) or 2(N - 1)
  AddKinematicsConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 3. TODO(mpt)::end state constraint, do not set now

  // 4. Virables upper and lower limits constraints: 5N - 7 or 4N - 6
  AddUpperAndLowerConstraints(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 5. Tractro trie position constraints, in lane and no obstalce collision: N - 1
  AddTractorEdgeInLaneAndNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 6.Trailer trie position constraints, in lane and no obstalce collision: N - 1 or 0
  AddTrailerEdgeInLaneAndNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 7.Tractor corner position constraints, no obstalce collision: 3 (N - 1)
  AddTractorEdgeNoConllision(
      &variables, lower_bounds, upper_bounds, &constraint_index);

  // 8.Trailer corner position constraints, no obstalce collision: N - 1 or 0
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

void TruckModelOptimizerOSQP::CalculateReferencePoints(
    const ReferenceLine& reference_line) {
  reference_points_.clear();
  index_delta_s_map_.clear();

  std::vector<std::pair<double, double>> smooth_kappas;
  SmoothKappa(reference_line.reference_points(), &smooth_kappas);
  smooth_kappas_ = smooth_kappas;

  const PathPoint& start_reference_pt = 
    reference_line.GetReferencePoint(
        planning_start_point_.x(), planning_start_point_.y());
  const PathPoint& end_reference_pt = 
    reference_line.GetReferencePoint(planning_end_s_);

  reference_points_.push_back(start_reference_pt);
  double start_kappa = FindSmoothKappa(start_reference_pt.s(), smooth_kappas);
  reference_points_.back().set_kappa(start_kappa);

  int index = 1;
  const double splice = FLAGS_gradually_discretization_splice;
  const bool enable_gradually_discretization =
      FLAGS_enable_gradually_discretization ||
      planning_end_s_ - start_reference_pt.s() > 150.0;
  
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
    reference_points_.back().set_kappa(smooth_kappas[i].second);
    // gradually discretization
    if (enable_gradually_discretization &&
        pt.s() > start_reference_pt.s() + splice_index * splice) {
      ++splice_index;
    }
    i += splice_index;
  }

  double delta_s = end_reference_pt.s() - reference_points_.back().s();
  index_delta_s_map_.insert(std::pair<int, double>(index, delta_s));

  reference_points_.push_back(end_reference_pt);
  double end_kappa = FindSmoothKappa(end_reference_pt.s(), smooth_kappas);
  reference_points_.back().set_kappa(end_kappa);

  num_of_knots_ = static_cast<int>(reference_points_.size());

  if (TruckStateProvider::is_trailer_jointed()) {
    num_of_state_ = 3;
    kernel_dim_ = 4 * num_of_knots_ - 1;
  } else {
    num_of_state_ = 2;
    kernel_dim_ = 3 * num_of_knots_ - 1;
  }
  // ADEBUG << "FLAGS_enable_gradually_discretization: " << FLAGS_enable_gradually_discretization;
  // ADEBUG << "reference length is: " << reference_points_.back().s() - reference_points_.front().s();
  // ADEBUG << "num_of_knots_ = " << num_of_knots_;
  // ADEBUG << "kernel_dim_ = " << kernel_dim_;
}

void TruckModelOptimizerOSQP::CalculateEquilibriumPoints(
    const PathPoint& planning_start_point) {
  equilibrium_points_.clear();
  double last_trailer_heading = planning_start_point.theta_sub();
  double last_s = reference_points_.front().s();
  const double wheel_base = truck_config_.trailer_config().wheel_base();

  for (const auto& point : reference_points_) {
    EquilibriumPoint equilibrium_point;
    equilibrium_point.l = 0.0;
    equilibrium_point.theta = 0.0;
    double delta_s = point.s() - last_s;
    double trailer_heading = last_trailer_heading + 
        delta_s * std::sin(point.theta() - last_trailer_heading) / wheel_base;
    equilibrium_point.beta = pnc::NormalizeAngle(trailer_heading - point.theta());
    equilibrium_point.kappa = point.kappa();
    equilibrium_points_.push_back(equilibrium_point);

    last_trailer_heading = trailer_heading;
    last_s = point.s();
  }
}

TruckModelOptimizerOSQP::Partial 
TruckModelOptimizerOSQP::CalculateTrailerLaterOffsetCoeffByIndex(
    const size_t index) {
  const auto& trailer_param = truck_config_.trailer_config();
  const double d = -trailer_param.wheel_base();
  
  Partial coeff;
  const double kappa = reference_points_[index].kappa();
  if (std::fabs(kappa) < pnc::kMathEpsilon) {
    coeff.l = 1.0;
    coeff.theta = d;
    coeff.beta = d;
    coeff.kappa = 0.0;
    coeff.constant = 0.0;
  } else if (kappa > 0.0) {
    coeff.l = 1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    coeff.theta = d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    coeff.beta = coeff.theta;
    coeff.kappa = 0.0;
    coeff.constant = -std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  } else {
    coeff.l = -1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    coeff.theta = -d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    coeff.beta = coeff.theta;
    coeff.kappa = 0.0;
    coeff.constant = std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  }
  return coeff;
}

TruckModelOptimizerOSQP::Partial 
TruckModelOptimizerOSQP::CalculateTractorEdgeLaterOffsetCoeff(
    const size_t index, const CornerType& type) {
  const double kappa = reference_points_[index].kappa();
  double l, w, d;
  GetTractorCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(kappa) < kMathEpsilon) {
    partial.l = 1.0;
    partial.theta = l;
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = -w;
    return partial;
  }

  if (kappa > 0.0) {
    partial.l = 1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.theta = d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = -std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  } else {
    partial.l = -1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.theta = -d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.beta = 0.0;
    partial.kappa = 0.0;
    partial.constant = std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  }
  return partial;
}
  
TruckModelOptimizerOSQP::Partial 
TruckModelOptimizerOSQP::CalculateTrailerEdgeLaterOffsetCoeff(
    const size_t index, const CornerType& type) {
  const double kappa = reference_points_[index].kappa();
  double l, w, d;
  GetTrailerCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(kappa) < kMathEpsilon) {
    partial.l = 1.0;
    partial.theta = l;
    partial.beta = l;
    partial.kappa = 0.0;
    partial.constant = -w;
    return partial;
  }

  if (kappa > 0.0) {
    partial.l = 1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.theta = d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.beta = partial.theta;
    partial.kappa = 0.0;
    partial.constant = -std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  } else {
    partial.l = -1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.theta = -d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial.beta = partial.theta;
    partial.kappa = 0.0;
    partial.constant = std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  }
  return partial;
}

void TruckModelOptimizerOSQP::GetTractorCornerParams(
    const CornerType& type,
    double* const l, double* const w, double* const d) {
  const auto& tractor_param = truck_config_.tractor_config();
  const double wheel_base = tractor_param.wheel_base();
  const double front_oh = tractor_param.front_overhang_length();
  const double rear_oh = tractor_param.back_overhang_length();
  
  switch (type) {
    // simple model
    case CornerType::FRONT_CORNER:
      *l = wheel_base + front_oh;
      *w = 0.0;
      *d = std::hypot(*l, *w); 
      break;
    case CornerType::FRONT_AXLE:
      *l = wheel_base;
      *w = 0.0;
      *d = std::hypot(*l, *w); 
      break;
    case CornerType::REAR_AXLE:
      *l = 0.0;
      *w = 0.0;
      *d = std::hypot(*l, *w); 
      break;
    case CornerType::REAR_CORNER:
      *l = -rear_oh;
      *w = 0.0;
      *d = -std::hypot(*l, *w); 
      break;
    default:
      break;
  }
}

void TruckModelOptimizerOSQP::GetTrailerCornerParams(
    const CornerType& type,
    double* const l, double* const w, double* const d) {
  const auto& trailer_param = truck_config_.trailer_config();
  const double wheel_base = trailer_param.wheel_base();
  const double front_oh = trailer_param.front_overhang_length();
  const double rear_oh = trailer_param.back_overhang_length();

  switch (type) {
    // simple model
    case CornerType::FRONT_CORNER:
      *l = front_oh;
      *w = 0.0;
      *d = std::hypot(*l, *w); 
      break;
    case CornerType::FRONT_AXLE:
      *l = 0.0;
      *w = 0.0;
      *d = std::hypot(*l, *w);
      break;
    case CornerType::REAR_AXLE:
      *l = -wheel_base;
      *w = 0.0;
      *d = -std::hypot(*l, *w);
      break;
    case CornerType::REAR_CORNER:
      *l = -wheel_base - rear_oh;
      *w = 0.0;
      *d = -std::hypot(*l, *w);
      break;
    default:
      break;
  }
}

double TruckModelOptimizerOSQP::CalculateBestLaterOffsetParam(
    const size_t index) {
  // use experience data
  if (index) {}
  return weights_.area();
}

void TruckModelOptimizerOSQP::UintQuadraticForm(
    const size_t index, 
    Eigen::MatrixXd* const H, Eigen::MatrixXd* const G) {

  const double k = CalculateBestLaterOffsetParam(index);
  const Partial& partial = 
      CalculateTrailerLaterOffsetCoeffByIndex(index);

  (*H)(0, 0) = std::pow(k + partial.l, 2);
  (*H)(0, 1) = (k + partial.l) * partial.theta;
  (*H)(0, 2) = (k + partial.l) * partial.beta;
            
  (*H)(1, 0) = (*H)(0, 1);
  (*H)(1, 1) = std::pow(partial.theta, 2) + weights_.theta();
  (*H)(1, 2) = partial.theta * partial.beta;
            
  (*H)(2, 0) = (*H)(0, 2);
  (*H)(2, 1) = (*H)(1, 2);
  (*H)(2, 2) = std::pow(partial.beta, 2) + weights_.beta();
            
  (*G)(0, 0) = (k + partial.l) * partial.constant;
  (*G)(1, 0) = partial.theta * partial.constant;
  (*G)(2, 0) = partial.beta * partial.constant;
}

void TruckModelOptimizerOSQP::CalculateTruckStateSpace(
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

double TruckModelOptimizerOSQP::CalculateTractorStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  // const auto& equilibrium_point = equilibrium_points_[index];
  return reference_point.s() + length;
}

double TruckModelOptimizerOSQP::CalculateTrailerStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  // const auto& equilibrium_point = equilibrium_points_[index];
  return reference_point.s() + length;
}

std::pair<double, double> 
TruckModelOptimizerOSQP::CalculateBoundByS(
    const std::vector<std::pair<double, double>>& bounds,
    const double s) {
  double delta_s = s - boundary_start_s_;
  size_t num_of_bound = bounds.size();
  const int max_index = static_cast<int>(num_of_bound) - 1;
  const int front_index_signed = std::clamp(
      static_cast<int>(std::floor(delta_s / boundary_delta_s_)),
      0, max_index);
  const int back_index_signed = std::clamp(
      static_cast<int>(std::ceil(delta_s / boundary_delta_s_)),
      0, max_index);
  const size_t front_index = static_cast<size_t>(front_index_signed);
  const size_t back_index = static_cast<size_t>(back_index_signed);
  
  // conservative strategy
  std::pair<double, double> bound;
  bound.first = std::fmax(bounds[front_index].first, bounds[back_index].first) + half_width_;
  bound.second = std::fmin(bounds[front_index].second, bounds[back_index].second) - half_width_;
  return bound;
}

bool TruckModelOptimizerOSQP::InitLocalVirables(
    const pnc::PathPoint& start_point,
    const PathBoundary* const boundary) {
  if (!boundary) {
    return false;
  }
  path_boundary_ = boundary;
  boundary_start_s_ = boundary->start_s();
  boundary_delta_s_ = boundary->delta_s();
  boundary_end_s_ = boundary_start_s_ + boundary->Length();

  planning_start_point_ = start_point;
  planning_end_s_ = boundary_end_s_ - 
      truck_config_.tractor_config().wheel_base() -
      truck_config_.tractor_config().front_overhang_length();
  cost_ = std::numeric_limits<double>::infinity();
  status_ = false;
  boundary_label_ = boundary->label();
  return true;
}

bool TruckModelOptimizerOSQP::Check() {
  if (boundary_start_s_ > boundary_end_s_ - kMathEpsilon) {
    AERROR << "Start_s >= End_s of boundary";
    return false;
  }
  if (reference_points_.size() < 2) {
    AERROR << "Reference Points size < 2";
    return false;
  }
  // if (equilibrium_points_.size() != reference_points_.size()) {
  //   AERROR << "Reference Points size is not equal to Equilibrium Points.";
  //   return false;
  // }
  return true;
}

void TruckModelOptimizerOSQP::SetWarmStartX() {
  start_x_.resize(kernel_dim_, 0.0);
  for (int i = 0; i < kernel_dim_ && i < solution_.size(); ++i) {
    start_x_.push_back(static_cast<c_float>(solution_[i]));
  }
}

void TruckModelOptimizerOSQP::CalculateStateCostTerm(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
    int* const value_index,
    std::vector<c_float>* const q) {
  double l_convergence_rate = CalculateLateralConvergenceRate();
  if (TruckStateProvider::is_trailer_jointed()) {
    for (int i = 0; i < num_of_knots_; ++i) {
      columns->at(3 * i).emplace_back(
          *value_index, weights_.l() * l_convergence_rate / scale_factor_[0] / scale_factor_[0]);
      ++*value_index;
      columns->at(3 * i + 1).emplace_back(
          *value_index, weights_.theta() / scale_factor_[1] / scale_factor_[1]);
      ++*value_index;
      columns->at(3 * i + 2).emplace_back(
          *value_index, weights_.beta() / scale_factor_[2] / scale_factor_[2]);
      ++*value_index;
    }
  } else {
    for (int i = 0; i < num_of_knots_; ++i) {
      columns->at(2 * i).emplace_back(
          *value_index, weights_.l() * l_convergence_rate / scale_factor_[0] / scale_factor_[0]);
      ++*value_index;
      columns->at(2 * i + 1).emplace_back(
          *value_index, weights_.theta() / scale_factor_[1] / scale_factor_[1]);
      ++*value_index;

      q->at(2 * i) = -weights_.l() * l_convergence_rate / scale_factor_[0] / scale_factor_[0] * target_l_[i];
    }
  }
}

void TruckModelOptimizerOSQP::CalculateControlCostTerm(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
    int* const value_index) {
  const double scale_factor = scale_factor_[3] * scale_factor_[3];
  if (num_of_knots_ <= 2) {
    for (int i = 0; i < num_of_knots_ - 1; ++i) {
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(
          *value_index, (weights_.kappa()) / scale_factor);
      ++*value_index;
    }
    return;
  }
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    if (i == 0) {
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(
          *value_index, (weights_.kappa() + weights_.dkappa()) / scale_factor);
      columns->at(num_of_state_ * num_of_knots_ + i + 1).emplace_back(
          *value_index, -weights_.dkappa() / scale_factor);
      ++*value_index;
    } else if (i == num_of_knots_ - 2) {
      columns->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(
          *value_index, -weights_.dkappa() / scale_factor);
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(
          *value_index, (weights_.kappa() + weights_.dkappa()) / scale_factor);
      ++*value_index;
    } else {
      columns->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(
          *value_index, -weights_.dkappa() / scale_factor);
      columns->at(num_of_state_ * num_of_knots_ + i).emplace_back(
          *value_index, (weights_.kappa() + 2 * weights_.dkappa()) / scale_factor);
      columns->at(num_of_state_ * num_of_knots_ + i + 1).emplace_back(
          *value_index, -weights_.dkappa() / scale_factor);
      ++*value_index;
    }
  }
}

void TruckModelOptimizerOSQP::AddStartPointConstraints(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  // start point constraint, lateral offset
  variables->at(0).emplace_back(*constraint_index, 1.0);
  lower_bounds->at(*constraint_index) = start_point_constraint_.l() * scale_factor_[0];
  upper_bounds->at(*constraint_index) = start_point_constraint_.l() * scale_factor_[0];
  ++*constraint_index;
  // start point constraint, tractor heading
  variables->at(1).emplace_back(*constraint_index, 1.0);
  lower_bounds->at(*constraint_index) = 
      start_point_constraint_.tractor_heading_error() * scale_factor_[1];
  upper_bounds->at(*constraint_index) = 
      start_point_constraint_.tractor_heading_error() * scale_factor_[1];
  ++*constraint_index;

  if (TruckStateProvider::is_trailer_jointed()) {
    // start point constraint, trailer heading
    variables->at(2).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = 
        start_point_constraint_.trailer_heading_error() * scale_factor_[2];
    upper_bounds->at(*constraint_index) = 
        start_point_constraint_.trailer_heading_error() * scale_factor_[2];
    ++*constraint_index;
  }
  // start point constraint, kappa
  variables->at(num_of_state_ * num_of_knots_).emplace_back(*constraint_index, 1.0 );
  lower_bounds->at(*constraint_index) = 
      start_point_constraint_.kappa() * scale_factor_[3];
  upper_bounds->at(*constraint_index) = 
      start_point_constraint_.kappa() * scale_factor_[3];
  ++*constraint_index;
}

void TruckModelOptimizerOSQP::AddKinematicsConstraints(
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

      // error l
      variables->at(3 * i - 3).emplace_back(
          *constraint_index, sys(0, 0) * scale_factor_[1]);
      variables->at(3 * i - 2).emplace_back(
          *constraint_index, sys(0, 1) * scale_factor_[0]);
      // sys(0, 2) = 0
      // variables->at(3 * i - 1).emplace_back(*constraint_index, sys(0, 2));
      variables->at(3 * i).emplace_back(
          *constraint_index, -1.0 * scale_factor_[1]);
      // control(0, 0) = 0
      // variables->at(3 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(0, 0));
      lower_bounds->at(*constraint_index) = 
        -dis(0, 0) * scale_factor_[0] * scale_factor_[1];
      upper_bounds->at(*constraint_index) = 
        -dis(0, 0) * scale_factor_[0] * scale_factor_[1];
      ++*constraint_index;
      // error theta
      variables->at(3 * i - 3).emplace_back(
          *constraint_index, sys(1, 0) * scale_factor_[1] * scale_factor_[3]);
      variables->at(3 * i - 2).emplace_back(
          *constraint_index, sys(1, 1) * scale_factor_[0] * scale_factor_[3]);
      // sys(1, 2) = 0
      // variables->at(3 * i - 1).emplace_back(*constraint_index, sys(1, 2));
      variables->at(3 * i + 1).emplace_back(
          *constraint_index, -1.0 * scale_factor_[0] * scale_factor_[3]);
      variables->at(3 * num_of_knots_ + i - 1).emplace_back(
          *constraint_index, control(1, 0) * scale_factor_[0] * scale_factor_[1]);
      lower_bounds->at(*constraint_index) = 
        -dis(1, 0) * scale_factor_[0] * scale_factor_[1] * scale_factor_[3];
      upper_bounds->at(*constraint_index) = 
        -dis(1, 0) * scale_factor_[0] * scale_factor_[1] * scale_factor_[3];
      ++*constraint_index;
      // error beta
      variables->at(3 * i - 3).emplace_back(
          *constraint_index, sys(2, 0) * scale_factor_[2] * scale_factor_[3]);
      // sys(2, 1) = 0
      // variables->at(3 * i - 2).emplace_back(*constraint_index, sys(2, 1));
      variables->at(3 * i - 1).emplace_back(
          *constraint_index, sys(2, 2) * scale_factor_[0] * scale_factor_[3]);
      variables->at(3 * i + 2).emplace_back(
          *constraint_index, -1.0 * scale_factor_[0] * scale_factor_[3]);
      variables->at(3 * num_of_knots_ + i - 1).emplace_back(
          *constraint_index, control(2, 0) * scale_factor_[0] * scale_factor_[2]);
      lower_bounds->at(*constraint_index) = 
          -dis(2, 0) * scale_factor_[0] * scale_factor_[2] * scale_factor_[3];
      upper_bounds->at(*constraint_index) = 
          -dis(2, 0) * scale_factor_[0] * scale_factor_[2] * scale_factor_[3];
      ++*constraint_index;
    }
  } else {
    for (int i = 1; i < num_of_knots_; ++i) {
      double kappa = reference_points_[i].kappa();
      double delta_s = index_delta_s_map_.find(i)->second;
      CalculateTruckStateSpace(kappa, delta_s, &sys, &control, &dis);

      // error l
      variables->at(2 * i - 2).emplace_back(
          *constraint_index, sys(0, 0) * scale_factor_[1]);
      variables->at(2 * i - 1).emplace_back(
          *constraint_index, sys(0, 1) * scale_factor_[0]);
      variables->at(2 * i).emplace_back(
          *constraint_index, -1.0 * scale_factor_[1]);
      // control(0, 0) = 0
      // variables->at(2 * num_of_knots_ + i - 1).emplace_back(*constraint_index, control(0, 0));
      lower_bounds->at(*constraint_index) = 
          -dis(0, 0) * scale_factor_[0] * scale_factor_[1];
      upper_bounds->at(*constraint_index) = 
          -dis(0, 0) * scale_factor_[0] * scale_factor_[1];
      ++*constraint_index;
      // error theta
      variables->at(2 * i - 2).emplace_back(
          *constraint_index, sys(1, 0) * scale_factor_[1] * scale_factor_[3]);
      variables->at(2 * i - 1).emplace_back(
          *constraint_index, sys(1, 1) * scale_factor_[0] * scale_factor_[3]);
      variables->at(2 * i + 1).emplace_back(
          *constraint_index, -1.0 * scale_factor_[0] * scale_factor_[3]);
      variables->at(2 * num_of_knots_ + i - 1).emplace_back(
          *constraint_index, control(1, 0) * scale_factor_[0] * scale_factor_[1]);
      lower_bounds->at(*constraint_index) = 
          -dis(1, 0) * scale_factor_[0] * scale_factor_[1] * scale_factor_[3];
      upper_bounds->at(*constraint_index) = 
          -dis(1, 0) * scale_factor_[0] * scale_factor_[1] * scale_factor_[3];
      ++*constraint_index;
    }
  }
}

void TruckModelOptimizerOSQP::AddUpperAndLowerConstraints(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {

  for (int i = 1; i < num_of_knots_; ++i) {
     // simple model, l constraints: N - 1
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
    variables->at(num_of_state_ * i).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = bound.first * scale_factor_[0];
    upper_bounds->at(*constraint_index) = bound.second * scale_factor_[0];
    ++*constraint_index;
    
    // Tractor heading constraints: N - 1
    variables->at(num_of_state_ * i + 1).emplace_back(*constraint_index, 1.0);
    lower_bounds->at(*constraint_index) = 
        -FLAGS_tractor_heading_error_bound * scale_factor_[1];
    upper_bounds->at(*constraint_index) = 
        FLAGS_tractor_heading_error_bound * scale_factor_[1];
    ++*constraint_index;
  }

  const double v = (TruckStateProvider::speed() + cruise_speed_) / 2.0 + 
      pnc::kMathEpsilon;
  if (num_of_knots_ > 2) {
    for (int i = 1; i < num_of_knots_ - 1; ++i) {
      // kappa constraints: N - 2
      variables->at(num_of_state_ * num_of_knots_ + i).emplace_back(*constraint_index, 1.0);
      lower_bounds->at(*constraint_index) = -kappa_limit_  * scale_factor_[3];
      upper_bounds->at(*constraint_index) = kappa_limit_ * scale_factor_[3];
      ++*constraint_index;
 
      // dkappa constraints, convert to time domain: N - 2
      variables->at(num_of_state_ * num_of_knots_ + i - 1).emplace_back(*constraint_index, -1.0);
      variables->at(num_of_state_ * num_of_knots_ + i).emplace_back(*constraint_index, 1.);
      double delta_s = index_delta_s_map_.find(i)->second;
      lower_bounds->at(*constraint_index) = -dkappa_limit_ * delta_s * 10000/ v  * scale_factor_[3];
      upper_bounds->at(*constraint_index) = dkappa_limit_ * delta_s * 10000 / v * scale_factor_[3];
      ++*constraint_index;
    }
  }


  if (TruckStateProvider::is_trailer_jointed()) {
    // Trailer and Tractor heading error constraints: N - 1
    for (int i = 1; i < num_of_knots_; ++i) {
      variables->at(num_of_state_ * i + 2).emplace_back(*constraint_index, 1.0);
      lower_bounds->at(*constraint_index) = -FLAGS_trailer_heading_error_bound * scale_factor_[2];
      upper_bounds->at(*constraint_index) = FLAGS_trailer_heading_error_bound * scale_factor_[2];
      ++*constraint_index;
    }
  }
}

void TruckModelOptimizerOSQP::AddTractorEdgeInLaneAndNoConllision(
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
    s_hat = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
    bound = CalculateBoundByS(path_boundary_->path_boundary(), s_hat);
    
    variables->at(num_of_state_ * i).emplace_back(
        *constraint_index, patial.l  * scale_factor_[1]);
    variables->at(num_of_state_ * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1];
    ++*constraint_index;
  }
}

void TruckModelOptimizerOSQP::AddTrailerEdgeInLaneAndNoConllision(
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
  const double wheel_base_trailer = truck_config_.trailer_config().wheel_base();
  for (int i = 1; i < num_of_knots_; ++i) {
    // simple model, rear axle of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -wheel_base_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::REAR_AXLE);
    bound = CalculateBoundByS(path_boundary_->path_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(
        *constraint_index, patial.l * scale_factor_[1] * scale_factor_[2]);
    variables->at(3 * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0] * scale_factor_[2]);
    variables->at(3 * i + 2).emplace_back(
        *constraint_index, patial.beta * scale_factor_[0] * scale_factor_[1]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1] * scale_factor_[2];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1] * scale_factor_[2];
    ++*constraint_index;
  }
}

void TruckModelOptimizerOSQP::AddTractorEdgeNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {

  const double wheel_base_tractor = truck_config_.tractor_config().wheel_base();
  const double foh_tractor = truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang_length();
  const double roh_tractor = -truck_config_.tractor_config().back_overhang_length();

  double s_hat;
  Partial patial;
  std::pair<double, double> bound;

  for (int i = 1; i < num_of_knots_; ++i) {
    // simple model, front corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, foh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_CORNER);
    bound = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat);

    variables->at(num_of_state_ * i).emplace_back(
        *constraint_index, patial.l * scale_factor_[1]);
    variables->at(num_of_state_ * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1];
    ++*constraint_index;
    
    // simple model, front axle of Tractor
    s_hat = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
    bound = CalculateBoundByS(path_boundary_->path_boundary(), s_hat);

    variables->at(num_of_state_ * i).emplace_back(
        *constraint_index, patial.l * scale_factor_[1]);
    variables->at(num_of_state_ * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1];
    ++*constraint_index;

    // simple model, back corner of Tractor
    s_hat = CalculateTractorStationByInIndex(i, roh_tractor);
    patial = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat);

    variables->at(num_of_state_ * i).emplace_back(
        *constraint_index, patial.l * scale_factor_[1]);
    variables->at(num_of_state_ * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1];
    ++*constraint_index;

  }
}

void TruckModelOptimizerOSQP::AddTrailerEdgeNoConllision(
    std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
    std::vector<c_float>* const lower_bounds, 
    std::vector<c_float>* const upper_bounds,
    int* const constraint_index) {
  if (!TruckStateProvider::is_trailer_jointed()) {
    return;
  }

  // const double foh_trailer = truck_config_.trailer_config().front_overhang_length();
  const double roh_trailer = truck_config_.trailer_config().wheel_base() +
      truck_config_.trailer_config().back_overhang_length();
  
  double s_hat;
  Partial patial;
  std::pair<double, double> bound;

  for (int i = 1; i < num_of_knots_; ++i) {
    // simple model, rear corner of Trailer
    s_hat = CalculateTrailerStationByInIndex(i, -roh_trailer);
    patial = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::REAR_CORNER);
    bound = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat);
    
    variables->at(3 * i).emplace_back(
        *constraint_index, patial.l * scale_factor_[1] * scale_factor_[2]);
    variables->at(3 * i + 1).emplace_back(
        *constraint_index, patial.theta * scale_factor_[0] * scale_factor_[2]);
    variables->at(3 * i + 2).emplace_back(
        *constraint_index, patial.beta * scale_factor_[0] * scale_factor_[1]);
    lower_bounds->at(*constraint_index) = 
        (bound.first - patial.constant) * scale_factor_[0] * scale_factor_[1] * scale_factor_[2];
    upper_bounds->at(*constraint_index) = 
        (bound.second - patial.constant) * scale_factor_[0] * scale_factor_[1] * scale_factor_[2];
    ++*constraint_index;
  }
}

bool TruckModelOptimizerOSQP::SmoothKappa(
    const std::vector<pnc::PathPoint>& path_points,
    std::vector<std::pair<double, double>>* const smooth_kappas) {
  if (smooth_kappas == nullptr) {
    AERROR << "input smooth kappa ptr in null.";
    return false;
  }

  auto Signum = [](const double num) {
    if (num < kMathEpsilon) {
      return -1;
    } else if (num > kMathEpsilon) {
      return 1;
    } else {
      return 0;
    }
  };
  
  int num = static_cast<int>(path_points.size());
  smooth_kappas->resize(num);

  constexpr int kWindow = 10;
  constexpr double kMaxDKappa = 0.01 / 10.0;
  constexpr double kMaxKappa = 0.03;

  for (int i = 0; i < num; ++i) {
    double sum = 0;
    double size = 0;
    for (int j = std::max(0, i - kWindow); j < std::min(num, i + kWindow + 1); ++j) {
      sum += path_points[j].kappa();
      ++size;
    }
    smooth_kappas->at(i) = 
        std::make_pair<double, double>(path_points[i].s(), sum / size);
    if (i > 0) {
      double dkappa = (smooth_kappas->at(i).second - smooth_kappas->at(i - 1).second) / 
                        (smooth_kappas->at(i).first - smooth_kappas->at(i - 1).first);
      if (std::fabs(dkappa) > kMaxDKappa - kMathEpsilon) {
        smooth_kappas->at(i).second = 
            smooth_kappas->at(i - 1).second + Signum(dkappa) * kMaxDKappa * 
                (smooth_kappas->at(i).first - smooth_kappas->at(i - 1).first);
      }

      if (std::fabs(smooth_kappas->at(i).second) > kMaxKappa - kMathEpsilon) {
        smooth_kappas->at(i).second = Signum(smooth_kappas->at(i).second) * kMaxKappa;
      }
    }
  }
  return true;
}

double TruckModelOptimizerOSQP::FindSmoothKappa(
    const double s, 
    const std::vector<std::pair<double, double>>& smooth_kappas) {
  auto func = [](const std::pair<double, double>& sk, const double s) {
    return sk.first < s;
  };

  auto it_lower = std::lower_bound(smooth_kappas.begin(), smooth_kappas.end(), s, func);

  if (it_lower == smooth_kappas.begin()) {
    return smooth_kappas.front().second;
  }
  if (it_lower == smooth_kappas.end()) {
    return smooth_kappas.back().second;
  }

  double lower_s = (it_lower - 1)->first;
  double upper_s = it_lower->first;
  double lower_kappa = (it_lower - 1)->second;
  double upper_kappa = it_lower->second;

  return pnc::lerp(lower_kappa, lower_s, upper_kappa, upper_s, s);
}

} // namespace planning
} // namespace deepway