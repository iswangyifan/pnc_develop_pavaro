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
#include "common/math/path_matcher.h"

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

void TruckModelOptimizer::SetTarget(
    const double x, const double y, const double theta) {
  has_target_ = true;
  target_x_ = x;
  target_y_ = y;
  target_theta_ = theta;
}

void TruckModelOptimizer::CalculateTargetInfo(
    const pnc_map::ReferenceLine& reference_line) {
  pnc::SLPoint target_pt_sl;
  reference_line.XYToSL(pnc::Vec2d(target_x_, target_y_), &target_pt_sl);
  double target_s = target_pt_sl.s();
  target_l_ = target_pt_sl.l();
  if (std::fabs(target_l_) < 0.01) {
    target_l_ = 0.0;
  }

  for(int i = 0; i < reference_points_.size(); ++i) {
    if (target_s <= reference_points_[i].s()) {
      target_index_ = i;
      break;
    }
  }
  target_index_ = std::fmax(1, target_index_ - 1);
  ADEBUG << "Target x: " << target_x_;
  ADEBUG << "Target y: " << target_y_;
  ADEBUG << "Target s: " << target_s;
  ADEBUG << "Target l: " << target_l_;
  ADEBUG << "Target index: " << target_index_;
}

void TruckModelOptimizer::RsetTargetInfo() {
  has_target_ = false;
  target_x_ = 0.0;
  target_y_ = 0.0;
  target_theta_ = 0.0;
  target_l_ = 0.0;
  target_theta_error_ = 0.0;
  target_index_ = std::numeric_limits<int>::max();
}

bool TruckModelOptimizer::OptimizePath(
    const ReferenceLine& reference_line,
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  // 1. Init local virables
  if(!InitLocalVirables(start_point, boundary)) {
    return false;
  }

  // 2. calculate reference points
  CalculateReferencePoints(reference_line);

  // 3. check
  if (!Check()) {
    RsetTargetInfo();
    AERROR << "Input of TruckModelOptimizer ERROR.";
    return false;
  }

  // 4. calculate start point constraint
  CalculateStartPointConstraint(start_point);

  // 5. calculate target info
  if (has_target_) {
    CalculateTargetInfo(reference_line);
  }

  // 6. construct optimizal problem and solve
  if (!Optimize()) {
    RsetTargetInfo();
    AERROR << " Optimize of TruckModelOptimizer ERROR With " << boundary_label_ << " Boundary.";
    return false;
  }

  RsetTargetInfo();
  status_ = true;
  return true;
}

bool TruckModelOptimizer::GetOptimizePath(
    PathData* const path_data) {
  frenet_points_.clear();
  frenet_points_.resize(num_of_knots_);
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
    frenet_points_[i] = pt;
  }
  path_data->set_reference_points(reference_points_);
  return path_data->set_frenet_points(frenet_points_);
}

void TruckModelOptimizer::CalculateReferencePoints(
    const ReferenceLine& reference_line) {
  reference_points_.clear();
  index_delta_s_map_.clear();

  const PathPoint start_reference_pt = 
      pnc::PathMatcher::MatchToPath(reference_line.reference_points(), 
                                    planning_start_point_.x(), 
                                    planning_start_point_.y());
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
  ADEBUG << "num of knots: " << num_of_knots_;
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

  double init_kappa = start_point.kappa();
  if (is_replan_ && init_speed_ < 1.0 / 3.6) {
    l = std::fabs(l) < 0.1 ? 0.0 : l;
    tractor_theta_error = std::fabs(tractor_theta_error) < 2.0 / 180.0 * M_PI ? 0.0 : tractor_theta_error;
    init_kappa = reference_point.kappa();
  }

  if (lane_change_status_.status() != LaneChangeStatus::LANE_CHANGE) {
    if (std::fabs(l) < 0.1 && 
        std::fabs(tractor_theta_error) < 1.0 / 180.0 * M_PI) {
      l = 0.0;
      tractor_theta_error = 0.0;
      init_kappa = reference_point.kappa();
    }
  }

  if (TruckStateProvider::is_trailer_jointed()) {
    double trailer_theta_error =
        pnc::NormalizeAngle(start_point.theta_sub() - start_point.theta());
    init_state_ = (Eigen::VectorXd(4) << l, 
                                         tractor_theta_error,
                                         trailer_theta_error,
                                         init_kappa).finished();
  } else {
    init_state_ = (Eigen::VectorXd(3) << l, 
                                         tractor_theta_error,
                                         init_kappa).finished();
  }
  ADEBUG << "Start Point: " << start_point.ShortDebugString();
  ADEBUG << "First Reference point: " << reference_point.ShortDebugString();
  ADEBUG << "init state: " << init_state_;
}

bool TruckModelOptimizer::InitLocalVirables(
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  if (boundary == nullptr) {
    AERROR << "Path boundary ptr is nullptr.";
    return false;
  }
  path_boundary_ = boundary;
  boundary_start_s_ = boundary->start_s();
  boundary_delta_s_ = boundary->delta_s();
  boundary_end_s_ = boundary_start_s_ + boundary->Length();

  planning_start_point_ = start_point;
  // planning_end_s_ = boundary_end_s_ - 
  //     truck_config_.tractor_config().wheel_base() -
  //     truck_config_.tractor_config().front_overhang_length();
  planning_end_s_ = boundary_end_s_;
  cost_ = std::numeric_limits<double>::infinity();
  status_ = false;
  boundary_label_ = boundary->label();
  ADEBUG << "boundary_start_s_: " << boundary_start_s_;
  ADEBUG << "boundary_delta_s_: " << boundary_delta_s_;
  ADEBUG << "boundary_end_s_: " << boundary_end_s_;
  ADEBUG << "planning_end_s_: " << planning_end_s_;
  return true;
}

bool TruckModelOptimizer::Check() {
  if (!path_boundary_->Vailed()) {
    AERROR << path_boundary_->label() << " path boundary is not vailed!";
    return false;
  }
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
    ADEBUG << "Path Optimizer With Trailer.";
    return OptimizeWithTrailer();
  } else {
    ADEBUG << "Path Optimizer Without Trailer.";
    return OptimizeOnlyTractor();
  }
}

bool TruckModelOptimizer::OptimizeWithTrailer() {
  // init size of OcpQp problem
  truck_ocp_qps_.clear();
  truck_ocp_qps_.resize(num_of_knots_);
  SetWarmStartValue();

  // dynamics
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    double kappa = reference_points_[i].kappa();
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &truck_sys_, &truck_control_, &truck_dis_);
    truck_ocp_qps_[i].A = truck_sys_;
    truck_ocp_qps_[i].B = truck_control_;
    truck_ocp_qps_[i].b = truck_dis_;
  }

  // cost function
  // const double speed = (cruise_speed_ + init_speed_) / 2.0;
  const double speed = pnc::TruckStateProvider::speed();
  truck_Q_(0, 0) = weights_.l();
  truck_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  truck_Q_(2, 2) = weights_.beta();
  truck_Q_(3, 3) = weights_.kappa();
  truck_R_(0, 0) = weights_.dkappa();
  truck_q_[0] = -weights_.l() * target_l_;
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    truck_ocp_qps_[i].Q = truck_Q_;
    truck_ocp_qps_[i].R = truck_R_;
    truck_ocp_qps_[i].S = truck_S_;
    // truck_ocp_qps_[i].q = truck_q_;
    truck_ocp_qps_[i].r = truck_r_;
    truck_q_[3] = -weights_.kappa() * reference_points_[i].kappa();
    truck_ocp_qps_[i].q = truck_q_;
  }
  truck_q_[3] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  truck_ocp_qps_[num_of_knots_ - 1].Q = truck_Q_;
  truck_ocp_qps_[num_of_knots_ - 1].q = truck_q_;

  if (has_target_) {
    Zl_(0, 0) = weights_.target_l_slack();
    Zl_(1, 1) = weights_.target_theta_slack();
    Zu_(0, 0) = weights_.target_l_slack();
    Zu_(1, 1) = weights_.target_theta_slack();
    lls_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack_(),
                                  weights_.max_target_theta_slack_()).finished();
    lus_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack_(),
                                  weights_.max_target_theta_slack_()).finished();
  } else {
    target_index_ = std::numeric_limits<int>::max();
  }

  // box constraints
  truck_ocp_qps_[0].idxbx = {0, 1, 2, 3};
  truck_ocp_qps_[0].lbx = init_state_;
  truck_ocp_qps_[0].ubx = init_state_;
  for (int i = 1; i < num_of_knots_ && i < target_index_; ++i) {
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
    truck_ocp_qps_[i].idxbx = {0, 1, 2, 3};
    truck_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(4) << bound.first, 
                               -FLAGS_tractor_heading_error_bound,
                               -FLAGS_trailer_heading_error_bound, 
                               -kappa_limit_).finished();
    truck_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(4) << bound.second, 
                               FLAGS_tractor_heading_error_bound,
                               FLAGS_trailer_heading_error_bound, 
                               kappa_limit_).finished();
  }

  for (int i = target_index_; i < num_of_knots_; ++i) {
    truck_ocp_qps_[i].Zl = Zl_;
    truck_ocp_qps_[i].Zu = Zu_;
    truck_ocp_qps_[i].zl = zl_; 
    truck_ocp_qps_[i].zu = zu_;
    truck_ocp_qps_[i].idxs = {0, 1};
    truck_ocp_qps_[i].lls = lls_;
    truck_ocp_qps_[i].lus = lus_;

    truck_ocp_qps_[i].idxbx = {0, 1, 2, 3};
    truck_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(4) << target_l_, 
                               target_theta_error_,
                               -FLAGS_trailer_heading_error_bound,
                               -kappa_limit_).finished();
    truck_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(4) << target_l_, 
                               target_theta_error_,
                               FLAGS_trailer_heading_error_bound,
                               kappa_limit_).finished();
  }
  
  // dkappa limit is error !!!
  // negative_kl = (Eigen::VectorXd(1) << -dkappa_limit_).finished();
  // positive_kl = (Eigen::VectorXd(1) << dkappa_limit_).finished();
  // for (int i = 0; i < num_of_knots_ - 1; ++i) {
  //   double delta_s = index_delta_s_map_.find(i + 1)->second;
  //   truck_ocp_qps_[i].idxbu = {0};
  //   truck_ocp_qps_[i].lbu = negative_kl * delta_s;
  //   truck_ocp_qps_[i].ubu = positive_kl * delta_s;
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
  
  constexpr double kTrailerBuffer = 0.5;
  if (path_boundary_->is_path_boundary_clear()) { 
    for (int i = 1; i < num_of_knots_; ++i) {
      // tractor tire position constraints, in lane and no collision
      double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
      auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
      auto bound1 = CalculateBoundByS(path_boundary_->lane_boundary(), s_hat1);
    
      // trailer tire position constraints, in lane and no collision
      double s_hat2 = CalculateTrailerStationByInIndex(i, -wheel_base_trailer);
      auto patial2 = CalculateTrailerEdgeLaterOffsetCoeff(i, CornerType::REAR_AXLE);
      auto bound2 = CalculateBoundByS(path_boundary_->lane_boundary(), s_hat2);

      truck_C_lane_ << patial1.l, patial1.theta, patial1.beta, 0.0,
                       patial2.l, patial2.theta, patial2.beta, 0.0;
      truck_lg_lane_ << bound1.first - patial1.constant,
                        bound2.first - patial2.constant - kTrailerBuffer;
      truck_ug_lane_ << bound1.second - patial1.constant,
                        bound2.second - patial2.constant + kTrailerBuffer;
      truck_ocp_qps_[i].C = truck_C_lane_;
      truck_ocp_qps_[i].D = truck_D_lane_;
      truck_ocp_qps_[i].lg = truck_lg_lane_;
      truck_ocp_qps_[i].ug = truck_ug_lane_;
    }
  } else {
    for (int i = 1; i < num_of_knots_; ++i) {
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

      truck_C_ << patial1.l, patial1.theta, patial1.beta, 0.0,
                  patial2.l, patial2.theta, patial2.beta, 0.0,
                  patial3.l, patial3.theta, patial3.beta, 0.0,
                  patial4.l, patial4.theta, patial4.beta, 0.0;
      truck_lg_ << bound1.first - patial1.constant,
                   bound2.first - patial2.constant - kTrailerBuffer,
                   bound3.first - patial3.constant,
                   bound4.first - patial4.constant;
      truck_ug_ << bound1.second - patial1.constant,
                   bound2.second - patial2.constant + kTrailerBuffer,
                   bound3.second - patial3.constant,
                   bound4.second - patial4.constant;
      truck_ocp_qps_[i].C = truck_C_;
      truck_ocp_qps_[i].D = truck_D_;
      truck_ocp_qps_[i].lg = truck_lg_;
      truck_ocp_qps_[i].ug = truck_ug_;
    }
  }
  
  pnc::hpipm::OcpQpIpmSolverSettings solver_settings;
  SetIpmSolverSettings(&solver_settings);

  pnc::hpipm::OcpQpIpmSolver solver;
  solver.set_solver_settings(solver_settings);
  const auto status = solver.solve(truck_ocp_qps_, solution_);
  cost_ = std::fabs(solver.solver_statistics().obj_val);
  return status == pnc::hpipm::HpipmStatus::Success;
}

bool TruckModelOptimizer::OptimizeOnlyTractor() {
  // init size of OcpQp problem
  tractor_ocp_qps_.clear();
  tractor_ocp_qps_.resize(num_of_knots_);
  SetWarmStartValue();

  // dynamics
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    double kappa = reference_points_[i].kappa();
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &tractor_sys_, &tractor_control_, &tractor_dis_);
    tractor_ocp_qps_[i].A = tractor_sys_;
    tractor_ocp_qps_[i].B = tractor_control_;
    tractor_ocp_qps_[i].b = tractor_dis_;
  }

  // cost function
  // const double speed = (cruise_speed_ + init_speed_) / 2.0;
  const double speed = std::fmax(1.0, pnc::TruckStateProvider::speed());
  tractor_Q_(0, 0) = weights_.l();
  if (speed > 75.0 / 3.6) {
    tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed * speed, 5.0) * 2.0;
    tractor_Q_(2, 2) = weights_.kappa() * speed;
    tractor_R_(0, 0) = weights_.dkappa() * speed * 2.0;
  } else if (speed > 55.0 / 3.6) {
    tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed * speed, 5.0);
    tractor_Q_(2, 2) = weights_.kappa() * speed;
    tractor_R_(0, 0) = weights_.dkappa() * speed;
  } else if (speed > 45 / 3.6) {
    tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
    tractor_Q_(2, 2) = weights_.kappa() * speed;
    tractor_R_(0, 0) = weights_.dkappa() * speed / 1.5;  // 1.0 50km/h速度变道，师傅评价非常舒适，考虑比赛限制，要稍微快一点
  } else if (speed > 35 / 3.6) {
    tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
    tractor_Q_(2, 2) = weights_.kappa() * speed;
    tractor_R_(0, 0) = weights_.dkappa() * speed / 5.0;  // 8.0稍微晃
  } else {
    tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
    tractor_Q_(2, 2) = weights_.kappa() * speed;
    tractor_R_(0, 0) = weights_.dkappa() * speed;
    if (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
      if (speed > 25 / 3.6) {
        tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
        tractor_Q_(2, 2) = weights_.kappa() * speed;
        tractor_R_(0, 0) = weights_.dkappa() * speed / 17.0;
      } else if (speed > 15 / 3.6) {
        tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
        tractor_Q_(2, 2) = weights_.kappa() * speed;
        tractor_R_(0, 0) = weights_.dkappa() * speed / 20.0;  // 35 比这个晃一点
      } else if (speed > 5 / 3.6 ) {
        tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
        tractor_Q_(2, 2) = weights_.kappa() * speed;
        tractor_R_(0, 0) = weights_.dkappa() * speed / 90.0;  // 100 晃动会更小点
      } else {
        tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
        tractor_Q_(2, 2) = weights_.kappa() * speed;
        tractor_R_(0, 0) = weights_.dkappa() * speed / 150.0;
      }
    }
  }
  
  // else if (speed > 25 / 3.6)  {
  //   tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  //   tractor_Q_(2, 2) = weights_.kappa() * speed;
  //   tractor_R_(0, 0) = weights_.dkappa() * speed / 17.0;
  // } else if (speed > 15 / 3.6 &&
  //            lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
  //   tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  //   tractor_Q_(2, 2) = weights_.kappa() * speed;
  //   tractor_R_(0, 0) = weights_.dkappa() * speed / 30.0;  // 35 比这个晃一点
  // } else if (speed > 5 / 3.6 &&
  //            lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
  //   tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  //   tractor_Q_(2, 2) = weights_.kappa() * speed;
  //   tractor_R_(0, 0) = weights_.dkappa() * speed / 120.0;  // 100 晃动会更小点
  // } else if (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
  //   tractor_Q_(1, 1) = weights_.theta() * std::fmax(speed * speed, 5.0);
  //   tractor_Q_(2, 2) = weights_.kappa() * speed;
  //   tractor_R_(0, 0) = weights_.dkappa() * speed / 150.0;
  // }
  
  tractor_q_[0] = -weights_.l() * target_l_;
  // tractor_q_[1] = -weights_.theta() * std::fmax(speed * speed, 5.0) * target_theta_error_;
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    tractor_ocp_qps_[i].Q = tractor_Q_;
    tractor_ocp_qps_[i].R = tractor_R_;
    tractor_ocp_qps_[i].S = tractor_S_;
    // tractor_ocp_qps_[i].q = tractor_q_;
    tractor_ocp_qps_[i].r = tractor_r_;
    tractor_q_[2] = -weights_.kappa() * reference_points_[i].kappa();
    tractor_ocp_qps_[i].q = tractor_q_;
  }
  tractor_q_[2] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  tractor_ocp_qps_[num_of_knots_ - 1].Q = tractor_Q_;
  tractor_ocp_qps_[num_of_knots_ - 1].q = tractor_q_;

  if (has_target_) {
    Zl_(0, 0) = weights_.target_l_slack();
    Zl_(1, 1) = weights_.target_theta_slack();
    Zu_(0, 0) = weights_.target_l_slack();
    Zu_(1, 1) = weights_.target_theta_slack();
    lls_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack_(),
                                  weights_.max_target_theta_slack_()).finished();
    lus_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack_(),
                                  weights_.max_target_theta_slack_()).finished();
  } else {
    target_index_ = std::numeric_limits<int>::max();
  }

  // box constraints
  tractor_ocp_qps_[0].idxbx = {0, 1, 2};
  tractor_ocp_qps_[0].lbx = init_state_;
  tractor_ocp_qps_[0].ubx = init_state_;
  for (int i = 1; i < num_of_knots_ && i < target_index_; ++i) {
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
    tractor_ocp_qps_[i].idxbx = {0, 1, 2};
    tractor_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(3) << bound.first, 
                               -FLAGS_tractor_heading_error_bound,
                               -kappa_limit_).finished();
    tractor_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(3) << bound.second, 
                               FLAGS_tractor_heading_error_bound,
                               kappa_limit_).finished();
  }

  for (int i = target_index_; i < num_of_knots_; ++i) {
    tractor_ocp_qps_[i].Zl = Zl_;
    tractor_ocp_qps_[i].Zu = Zu_;
    tractor_ocp_qps_[i].zl = zl_; 
    tractor_ocp_qps_[i].zu = zu_;
    tractor_ocp_qps_[i].idxs = {0, 1};
    tractor_ocp_qps_[i].lls = lls_;
    tractor_ocp_qps_[i].lus = lus_;

    tractor_ocp_qps_[i].idxbx = {0, 1, 2};
    tractor_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(3) << target_l_, 
                               target_theta_error_,
                               -kappa_limit_).finished();
    tractor_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(3) << target_l_, 
                               target_theta_error_,
                               kappa_limit_).finished();
  }
  
  // dkappa limit is error !!!
  // negative_kl = (Eigen::VectorXd(1) << -dkappa_limit_).finished();
  // positive_kl = (Eigen::VectorXd(1) << dkappa_limit_).finished();
  // for (int i = 0; i < num_of_knots_ - 1; ++i) {
  //   double delta_s = index_delta_s_map_.find(i + 1)->second;
  //   tractor_ocp_qps_[i].idxbu = {0};
  //   tractor_ocp_qps_[i].lbu = negative_kl * delta_s;
  //   tractor_ocp_qps_[i].ubu = positive_kl * delta_s;
  // }
  // general constraints
  // front corner and front alex of Tractor
  const double wheel_base_tractor = truck_config_.tractor_config().wheel_base();
  const double foh_tractor = truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang_length();
  const double roh_tractor = -truck_config_.tractor_config().back_overhang_length();
  
  if (path_boundary_->is_path_boundary_clear()) {
    for (int i = 1; i < num_of_knots_; ++i) {
      // tractor tire position constraints, in lane and no collision
      double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
      auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
      auto bound1 = CalculateBoundByS(path_boundary_->lane_boundary(), s_hat1);

      tractor_C_lane_ << patial1.l, patial1.theta, 0.0;
      tractor_lg_lane_ << bound1.first - patial1.constant;
      tractor_ug_lane_ << bound1.second - patial1.constant;
      tractor_ocp_qps_[i].C = tractor_C_lane_;
      tractor_ocp_qps_[i].D = tractor_D_lane_;
      tractor_ocp_qps_[i].lg = tractor_lg_lane_;
      tractor_ocp_qps_[i].ug = tractor_ug_lane_;
    }
  } else {
    for (int i = 1; i < num_of_knots_; ++i) {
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

      tractor_C_ << patial1.l, patial1.theta, 0.0,
                    patial2.l, patial2.theta, 0.0,
                    patial3.l, patial3.theta, 0.0;
      tractor_lg_ << bound1.first - patial1.constant,
                     bound2.first - patial2.constant,
                     bound3.first - patial3.constant;
      tractor_ug_ << bound1.second - patial1.constant,
                     bound2.second - patial2.constant,
                     bound3.second - patial3.constant;
      tractor_ocp_qps_[i].C = tractor_C_;
      tractor_ocp_qps_[i].D = tractor_D_;
      tractor_ocp_qps_[i].lg = tractor_lg_;
      tractor_ocp_qps_[i].ug = tractor_ug_;
    }
  }
  
  pnc::hpipm::OcpQpIpmSolverSettings solver_settings;
  SetIpmSolverSettings(&solver_settings);

  pnc::hpipm::OcpQpIpmSolver solver;
  solver.set_solver_settings(solver_settings);
  const auto status = solver.solve(tractor_ocp_qps_, solution_);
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

TruckModelOptimizer::Partial 
TruckModelOptimizer::CalculateTractorEdgeLaterOffsetCoeffTest(
    const CornerType& type, const double kappa) {
  // const double kappa = reference_points_[index].kappa();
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
TruckModelOptimizer::CalculateTrailerEdgeLaterOffsetCoeffTest(
    const CornerType& type, const double kappa) {
  // const double kappa = reference_points_[index].kappa();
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