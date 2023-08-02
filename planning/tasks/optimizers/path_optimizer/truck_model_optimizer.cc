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
using deepway::pnc::FrenetFramePoint;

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
  half_width_ = truck_config_.tractor_config().width() / 2.0;
}

void TruckModelOptimizer::set_weights(
    const PathOptimizerWeights& weights) {
  weights_ = weights;
}

void TruckModelOptimizer::SetSpeedInfo(
    const double init_speed, const double target_speed) {
  init_speed_ = init_speed;
  cruise_speed_ = target_speed;
  dkappa_limit_ = 2.0 * dkappa_limit_ / (init_speed_ + cruise_speed_ + kMathEpsilon);
}

bool TruckModelOptimizer::OptimizePath(
    const ReferenceLine& reference_line,
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  // 1. Init local virables
  InitLocalVirables(start_point, boundary);

  // 2. calculate reference points
  CalculateReferencePoints(reference_line);

  // 3. check
  if (!Check()) {
    AERROR << "Input of TruckModelOptimizer ERROR.";
    return false;
  }

  // 4. calculate start point constraint
  CalculateStartPointConstraint(start_point);

  // 5. construct optimizal problem and solve
  if (!Optimize()) {
    AERROR << "Optimize of TruckModelOptimizer ERROR.";
    return false;
  }

  return true;
}

bool TruckModelOptimizer::GetOptimizePath(
    PathData* const path_data) {
  static std::vector<FrenetFramePoint> frenet_points;
  frenet_points.clear();
  frenet_points.resize(num_of_knots_);
  FrenetFramePoint pt{};
  for (int i = 0; i < num_of_knots_; ++i) {
    pt.set_s(reference_points_[i].s());
    pt.set_l(solution_[i].x[0]);
    pt.set_tractor_heading_error(solution_[i].x[1]);
    if (TruckStateProvider::is_trailer_jointed()) {
      pt.set_kappa(solution_[i].x[3]);
      pt.set_trailer_heading_error(solution_[i].x[2]);
    } else {
      pt.set_kappa(solution_[i].x[2]);
    }

    if (i == 0) {
      pt.set_dkappa(planning_start_point_.dkappa());
    } else {
      pt.set_dkappa(solution_[i - 1].u[0]);
    }
    frenet_points[i] = pt;
  }
  path_data->set_reference_points(reference_points_);
  return path_data->set_frenet_points(frenet_points);
}

void TruckModelOptimizer::CalculateReferencePoints(
    const ReferenceLine& reference_line) {
  reference_points_.clear();
  index_delta_s_map_.clear();

  const PathPoint& start_reference_pt = 
    reference_line.GetReferencePoint(
        planning_start_point_.x(), planning_start_point_.y());
  const PathPoint& end_reference_pt = 
    reference_line.GetReferencePoint(planning_end_s_);

  reference_points_.push_back(start_reference_pt);
  int index = 1;
  const double splice = FLAGS_gradually_discretization_splice;
  if (planning_end_s_ - start_reference_pt.s() > 150.0) {
    FLAGS_enable_gradually_discretization = true;
  }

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
}

void TruckModelOptimizer::CalculateStartPointConstraint(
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

  if (TruckStateProvider::is_trailer_jointed()) {
    double trailer_theta_error =
        pnc::NormalizeAngle(start_point.theta_sub() - start_point.theta());
    init_state_ = (Eigen::VectorXd(4) << l, 
                                         tractor_theta_error,
                                         trailer_theta_error,
                                         start_point.kappa()).finished();
  } else {
    init_state_ = (Eigen::VectorXd(3) << l, 
                                         tractor_theta_error,
                                         start_point.kappa()).finished();
  }
  ADEBUG << "Start Point: " << start_point.ShortDebugString();
  ADEBUG << "start_point.theta: " << start_point.theta();
  ADEBUG << "reference_point.theta: " << reference_point.theta();
  ADEBUG << "init_state_: (l, theta, kappa) = ("
         << l << ", " << tractor_theta_error << ", " 
         << start_point.kappa() << ")";
}

void TruckModelOptimizer::InitLocalVirables(
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  CHECK(boundary);
  path_boundary_ = boundary;
  boundary_start_s_ = boundary->start_s();
  boundary_delta_s_ = boundary->delta_s();
  boundary_end_s_ = boundary_start_s_ + boundary->Length();

  planning_start_point_ = start_point;
  planning_end_s_ = boundary_end_s_ - 
      truck_config_.tractor_config().wheel_base() -
      truck_config_.tractor_config().front_overhang_length();
  cost_ = std::numeric_limits<double>::infinity();
  // ADEBUG << "boundary_start_s_: " << boundary_start_s_;
  // ADEBUG << "boundary_delta_s_: " << boundary_delta_s_;
  // ADEBUG << "boundary_end_s_: " << boundary_end_s_;
  // ADEBUG << "planning_end_s_: " << planning_end_s_;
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
  return true;
}

bool TruckModelOptimizer::Optimize() {
  if (TruckStateProvider::is_trailer_jointed()) {
    AINFO << "Path Optimizer With Trailer.";
    return OptimizeWithTrailer();
  } else {
    AINFO << "Path Optimizer Without Trailer.";
    return OptimizeOnlyTractor();
  }
}

bool TruckModelOptimizer::OptimizeWithTrailer() {
  // init size of OcpQp problem
  static std::vector<pnc::hpipm::OcpQp> ocp_qps;
  ocp_qps.clear();
  ocp_qps.resize(num_of_knots_);
  SetWarmStartValue();

  // dynamics
  static Eigen::MatrixXd sys(4, 4);
  static Eigen::MatrixXd control(4, 1);
  static Eigen::VectorXd dis(4);
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    double kappa = reference_points_[i].kappa();
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &sys, &control, &dis);
    ocp_qps[i].A = sys;
    ocp_qps[i].B = control;
    ocp_qps[i].b = dis;
  }

  // cost function
  static Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(4, 4);
  static Eigen::MatrixXd R = Eigen::MatrixXd::Zero(1, 1);
  static Eigen::MatrixXd S = Eigen::MatrixXd::Zero(1, 4);
  static Eigen::VectorXd q = Eigen::VectorXd::Zero(4);
  static Eigen::VectorXd r = Eigen::VectorXd::Zero(1);
  
  const double speed = (cruise_speed_ + init_speed_) / 2.0;
  Q(0, 0) = weights_.l();
  Q(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  Q(2, 2) = weights_.beta();
  Q(3, 3) = weights_.kappa();
  R(0, 0) = weights_.dkappa();
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    ocp_qps[i].Q = Q;
    ocp_qps[i].R = R;
    ocp_qps[i].S = S;
    // ocp_qps[i].q = q;
    ocp_qps[i].r = r;
    q[3] = -weights_.kappa() * reference_points_[i].kappa();
    ocp_qps[i].q = q;
  }
  q[3] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  ocp_qps[num_of_knots_ - 1].Q = Q;
  ocp_qps[num_of_knots_ - 1].q = q;

  // box constraints
  for (int i = 0; i < num_of_knots_; ++i) {
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
    ocp_qps[i].idxbx = {0, 1, 2, 3};
    ocp_qps[i].lbx = 
        (Eigen::VectorXd(4) << bound.first, 
                               -FLAGS_tractor_heading_error_bound,
                               -FLAGS_trailer_heading_error_bound, 
                               -kappa_limit_).finished();
    ocp_qps[i].ubx = 
        (Eigen::VectorXd(4) << bound.second, 
                               FLAGS_tractor_heading_error_bound,
                               FLAGS_trailer_heading_error_bound, 
                               kappa_limit_).finished();
  }
  
  // dkappa limit is error !!!
  // static Eigen::VectorXd negative_kl = (Eigen::VectorXd(1) << -dkappa_limit_).finished();
  // static Eigen::VectorXd positive_kl = (Eigen::VectorXd(1) << dkappa_limit_).finished();
  // for (int i = 0; i < num_of_knots_ - 1; ++i) {
  //   double delta_s = index_delta_s_map_.find(i + 1)->second;
  //   ocp_qps[i].idxbu = {0};
  //   ocp_qps[i].lbu = negative_kl * delta_s;
  //   ocp_qps[i].ubu = positive_kl * delta_s;
  // }
  // general constraints
  // front corner and front alex of Tractor
  // rear corner and rear alex of Trailer
  const double wheel_base_tractor = truck_config_.tractor_config().wheel_base();
  const double foh_tractor = truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang_length();
  const double wheel_base_trailer = truck_config_.trailer_config().wheel_base();
  const double roh_trailer = truck_config_.trailer_config().wheel_base() +
      truck_config_.trailer_config().back_overhang_length();

  static Eigen::MatrixXd C = Eigen::MatrixXd::Zero(4, 4);
  static Eigen::MatrixXd D = Eigen::MatrixXd::Zero(4, 1);
  static Eigen::VectorXd lg = Eigen::VectorXd::Zero(4);
  static Eigen::VectorXd ug = Eigen::VectorXd::Zero(4);
  for (int i = 0; i < num_of_knots_; ++i) {
    // tractor tire position constraints, in lane and no collision
    double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
    auto bound1 = CalculateBoundByS(path_boundary_->path_boundary(), s_hat1);
    
    // trailer tire position constraints, in lane and no collision
    double s_hat2 = CalculateTrailerStationByInIndex(i, -wheel_base_trailer);
    auto patial2 = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::REAR_AXLE);
    auto bound2 = CalculateBoundByS(path_boundary_->path_boundary(), s_hat2);
    
    // tractor corner position constraints, no collision
    double s_hat3 = CalculateTractorStationByInIndex(i, foh_tractor);
    auto patial3 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_CORNER);
    auto bound3 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat3);
    
    // trailer corner position constraints, no collision
    double s_hat4 = CalculateTrailerStationByInIndex(i, -roh_trailer);
    auto patial4 = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::REAR_CORNER);
    auto bound4 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat4);

    C << patial1.l, patial1.theta, patial1.beta, 0.0,
         patial2.l, patial2.theta, patial2.beta, 0.0,
         patial3.l, patial3.theta, patial3.beta, 0.0,
         patial4.l, patial4.theta, patial4.beta, 0.0;
    lg << bound1.first - patial1.constant,
          bound2.first - patial2.constant,
          bound3.first - patial3.constant,
          bound4.first - patial4.constant;
    ug << bound1.second - patial1.constant,
          bound2.second - patial2.constant,
          bound3.second - patial3.constant,
          bound4.second - patial4.constant;
    ocp_qps[i].C = C;
    ocp_qps[i].D = D;
    ocp_qps[i].lg = lg;
    ocp_qps[i].ug = ug;
  }
  pnc::hpipm::OcpQpIpmSolverSettings solver_settings;
  SetIpmSolverSettings(&solver_settings);

  pnc::hpipm::OcpQpIpmSolver solver(ocp_qps, solver_settings);
  const auto status = solver.solve(init_state_, ocp_qps, solution_);
  cost_ = std::fabs(solver.solver_statistics().obj_val);
  return status == pnc::hpipm::HpipmStatus::Success;
}

bool TruckModelOptimizer::OptimizeOnlyTractor() {
  // init size of OcpQp problem
  static std::vector<pnc::hpipm::OcpQp> ocp_qps;
  ocp_qps.clear();
  ocp_qps.resize(num_of_knots_);
  SetWarmStartValue();

  // dynamics
  static Eigen::MatrixXd sys(3, 3);
  static Eigen::MatrixXd control(3, 1);
  static Eigen::VectorXd dis(3);
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    double kappa = reference_points_[i].kappa();
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &sys, &control, &dis);
    ocp_qps[i].A = sys;
    ocp_qps[i].B = control;
    ocp_qps[i].b = dis;
  }

  // cost function
  static Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(3, 3);
  static Eigen::MatrixXd R = Eigen::MatrixXd::Zero(1, 1);
  static Eigen::MatrixXd S = Eigen::MatrixXd::Zero(1, 3);
  static Eigen::VectorXd q = Eigen::VectorXd::Zero(3);
  static Eigen::VectorXd r = Eigen::VectorXd::Zero(1);

  const double speed = (cruise_speed_ + init_speed_) / 2.0;
  Q(0, 0) = weights_.l();
  Q(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  Q(2, 2) = weights_.kappa();
  R(0, 0) = weights_.dkappa();
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    ocp_qps[i].Q = Q;
    ocp_qps[i].R = R;
    ocp_qps[i].S = S;
    // ocp_qps[i].q = q;
    ocp_qps[i].r = r;

    q[2] = -weights_.kappa() * reference_points_[i].kappa();
    ocp_qps[i].q = q;
  }
  q[2] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  ocp_qps[num_of_knots_ - 1].Q = Q;
  ocp_qps[num_of_knots_ - 1].q = q;

  // box constraints
  for (int i = 0; i < num_of_knots_; ++i) {
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
    ocp_qps[i].idxbx = {0, 1, 2};
    ocp_qps[i].lbx = 
        (Eigen::VectorXd(3) << bound.first, 
                               -FLAGS_tractor_heading_error_bound,
                               -kappa_limit_).finished();
    ocp_qps[i].ubx = 
        (Eigen::VectorXd(3) << bound.second, 
                               FLAGS_tractor_heading_error_bound,
                               kappa_limit_).finished();
  }
  
  // dkappa limit is error !!!
  // static Eigen::VectorXd negative_kl = (Eigen::VectorXd(1) << -dkappa_limit_).finished();
  // static Eigen::VectorXd positive_kl = (Eigen::VectorXd(1) << dkappa_limit_).finished();
  // for (int i = 0; i < num_of_knots_ - 1; ++i) {
  //   double delta_s = index_delta_s_map_.find(i + 1)->second;
  //   ocp_qps[i].idxbu = {0};
  //   ocp_qps[i].lbu = negative_kl * delta_s;
  //   ocp_qps[i].ubu = positive_kl * delta_s;
  // }
  // general constraints
  // front corner and front alex of Tractor
  const double wheel_base_tractor = truck_config_.tractor_config().wheel_base();
  const double foh_tractor = truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang_length();
  const double roh_tractor = -truck_config_.tractor_config().back_overhang_length();

  static Eigen::MatrixXd C = Eigen::MatrixXd::Zero(3, 3);
  static Eigen::MatrixXd D = Eigen::MatrixXd::Zero(3, 1);
  static Eigen::VectorXd lg = Eigen::VectorXd::Zero(3);
  static Eigen::VectorXd ug = Eigen::VectorXd::Zero(3);
  for (int i = 0; i < num_of_knots_; ++i) {
    // tractor tire position constraints, in lane and no collision
    double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
    auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
    auto bound1 = CalculateBoundByS(path_boundary_->path_boundary(), s_hat1);
    
    // tractor corner position constraints, no collision
    double s_hat2 = CalculateTractorStationByInIndex(i, foh_tractor);
    auto patial2 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_CORNER);
    auto bound2 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat2);

    double s_hat3 = CalculateTractorStationByInIndex(i, roh_tractor);
    auto patial3 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::REAR_CORNER);
    auto bound3 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat3);

    C << patial1.l, patial1.theta, 0.0,
         patial2.l, patial2.theta, 0.0,
         patial3.l, patial3.theta, 0.0;
    lg << bound1.first - patial1.constant,
          bound2.first - patial2.constant,
          bound3.first - patial3.constant;;
    ug << bound1.second - patial1.constant,
          bound2.second - patial2.constant,
          bound3.second - patial3.constant;
    ocp_qps[i].C = C;
    ocp_qps[i].D = D;
    ocp_qps[i].lg = lg;
    ocp_qps[i].ug = ug;
  }
  pnc::hpipm::OcpQpIpmSolverSettings solver_settings;
  SetIpmSolverSettings(&solver_settings);

  pnc::hpipm::OcpQpIpmSolver solver(ocp_qps, solver_settings);
  const auto status = solver.solve(init_state_, ocp_qps, solution_);
  cost_ = std::fabs(solver.solver_statistics().obj_val);
  return status == pnc::hpipm::HpipmStatus::Success;
}

void TruckModelOptimizer::SetIpmSolverSettings(
    pnc::hpipm::OcpQpIpmSolverSettings* const solver_settings) {
  solver_settings->mode = pnc::hpipm::HpipmMode::Balance;
  solver_settings->iter_max = 50;
  solver_settings->alpha_min = 1e-8;
  solver_settings->mu0 = 1e2;
  solver_settings->tol_stat = 1e-05;
  solver_settings->tol_eq = 1e-05;
  solver_settings->tol_ineq = 1e-05;
  solver_settings->tol_comp = 1e-05;
  solver_settings->reg_prim = 1e-12;
  solver_settings->warm_start = 1;
  solver_settings->pred_corr = 1;
  solver_settings->ric_alg = 0;
  solver_settings->split_step = 1;
}

void TruckModelOptimizer::CalculateTruckStateSpace(
    const double kappa, const double delta_s,
    Eigen::MatrixXd* const sys, Eigen::MatrixXd* const control, 
    Eigen::VectorXd* const dis) {
  const double trailer_wb = truck_config_.trailer_config().wheel_base();
  const double tractor_rear_axle_to_hitch = 
      truck_config_.tractor_rear_axle_to_hitch();

  if (TruckStateProvider::is_trailer_jointed()) {
    (*sys)(0, 0) = 1.0;
    (*sys)(0, 1) = delta_s;
    (*sys)(0, 2) = 0.0;
    (*sys)(0, 3) = 0.0;

    (*sys)(1, 0) = -delta_s * kappa * kappa;
    (*sys)(1, 1) = 1.0;
    (*sys)(1, 2) = 0.0;
    (*sys)(1, 3) = delta_s;

    (*sys)(2, 0) = delta_s * kappa * kappa * (trailer_wb + tractor_rear_axle_to_hitch) / trailer_wb;
    (*sys)(2, 1) = 0.0;
    (*sys)(2, 2) = 1.0 - delta_s / trailer_wb;
    (*sys)(2, 3) = -delta_s * (tractor_rear_axle_to_hitch + trailer_wb) / trailer_wb;

    (*sys)(3, 0) = 0.0;
    (*sys)(3, 1) = 0.0;
    (*sys)(3, 2) = 0.0;
    (*sys)(3, 3) = 1.0;

    (*control)(0, 0) = 0.0;
    (*control)(1, 0) = 0.0;
    (*control)(2, 0) = 0.0;
    (*control)(3, 0) = 1.0;
    
    (*dis)(0) = 0.0;
    (*dis)(1) = -delta_s * kappa;
    (*dis)(2) = 0.0;
    (*dis)(3) = 0.0;
  } else {
    (*sys)(0, 0) = 1.0;
    (*sys)(0, 1) = delta_s;
    (*sys)(0, 2) = 0.0;
    
    (*sys)(1, 0) = -delta_s * kappa * kappa;
    (*sys)(1, 1) = 1.0;
    (*sys)(1, 2) = delta_s;

    (*sys)(2, 0) = 0.0;
    (*sys)(2, 1) = 0.0;
    (*sys)(2, 2) = 1.0;

    (*control)(0, 0) = 0.0;
    (*control)(1, 0) = 0.0;
    (*control)(2, 0) = delta_s;

    (*dis)(0) = 0.0;
    (*dis)(1) = -delta_s * kappa;
    (*dis)(2) = 0.0;
  }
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
  bound.first = std::fmax(bounds[front_index].first, bounds[back_index].first) 
                    + half_width_;
  bound.second = std::fmin(bounds[front_index].second, bounds[back_index].second)
                     - half_width_;
  return bound;
}

double TruckModelOptimizer::CalculateTractorStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  return reference_point.s() + length;
}

double TruckModelOptimizer::CalculateTrailerStationByInIndex(
    const size_t index, const double length) {
  const auto& reference_point = reference_points_[index];
  return reference_point.s() + length;
}

TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTractorEdgeLaterOffsetCoeff(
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

TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTrailerEdgeLaterOffsetCoeff(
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

void TruckModelOptimizer::GetTractorCornerParams(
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
      *d = std::hypot(*l, *w); 
      break;
    default:
      break;
  }
}

void TruckModelOptimizer::GetTrailerCornerParams(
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
      *d = std::hypot(*l, *w);
      break;
    case CornerType::REAR_CORNER:
      *l = -wheel_base - rear_oh;
      *w = 0.0;
      *d = std::hypot(*l, *w);
      break;
    default:
      break;
  }
}

void TruckModelOptimizer::SetWarmStartValue() {
  solution_.resize(num_of_knots_);
  int num_of_state = 3;
  if (TruckStateProvider::is_trailer_jointed()) {
    num_of_state = 4;
  }

  for (int i = 0; i < num_of_knots_; ++i) {
    if (solution_[i].x.size() != num_of_state) {
      solution_[i].x = Eigen::VectorXd::Zero(num_of_state);
    }
    if (solution_[i].u.size() != 1) {
      solution_[i].u = Eigen::VectorXd::Zero(1);
    }
  }
}

} // namespace planning
} // namespace deepway