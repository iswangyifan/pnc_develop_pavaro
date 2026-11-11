/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/path_optimizer/truck_model_optimizer.h"

#include <algorithm>
#include <cmath>
#include <iomanip>

#ifndef ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
#define ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG 0
#endif

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/math_utils.h"
#include "common/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/logger.h"
#include "common/math/lookup_table_1d.h"
#include "common/math/path_matcher.h"
#include "common/math/linear_interpolation.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

using deepway::pnc::TaskConfig;
using deepway::pnc::TruckConfigProvider;
using deepway::pnc::TruckStateProvider;
using deepway::pnc::PathPoint;
using deepway::pnc::TrajectoryPoint;
using deepway::pnc::kMathEpsilon;
using deepway::pnc::FrenetFramePoint;

void TruckModelOptimizer::Init(const Miscellaneous& miscellaneous) {
  toll_gate_avm_weights_active_ = false;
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
  miscellaneous_ = miscellaneous;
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

void TruckModelOptimizer::SetPassThroughTarget(
    const double x, const double y, const double theta) {
  has_pass_through_target_ = true;
  pass_through_target_x_ = x;
  pass_through_target_y_ = y;
  pass_through_target_theta_ = theta;
}

void TruckModelOptimizer::CalculateTargetInfo(
    const ReferenceLine& reference_line) {
  pass_through_target_l_ = 0.0;
  pass_through_target_theta_error_ = 0.0;
  pass_through_target_index_ = std::numeric_limits<int>::max();
  constexpr double kTargetSBuffer = 6.0;

  if (has_pass_through_target_) {
    pnc::SLPoint pass_through_target_pt_sl;
    reference_line.XYToSL(pnc::Vec2d(pass_through_target_x_, pass_through_target_y_), 
                          &pass_through_target_pt_sl);
    double pass_through_target_s = pass_through_target_pt_sl.s();
    if (internal_->planning_status().emergency_pull_over_status().plan_pull_over_path()) {
      pass_through_target_s = std::fmax(pass_through_target_s - kTargetSBuffer, 0.0);
      if (TruckStateProvider::is_trailer_jointed()) {
        pass_through_target_s = std::fmax(pass_through_target_s - 4.0, 0.0);
      }
    }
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
  if (internal_->planning_status().has_lateral_shift_status() &&
      internal_->planning_status().has_lane_borrow_status() && 
      internal_->planning_status().lane_borrow_status().side_pass_direction() != LaneBorrowStatus::NONE) {
    if (internal_->planning_status().lateral_shift_status().type() == 
          LateralShiftStatus::LEFT &&
        internal_->planning_status().lane_borrow_status().side_pass_direction() ==
          LaneBorrowStatus::LEFT_BORROW) {
      target_lateral_shift_ = 
          internal_->planning_status().lateral_shift_status().distance_m();
      target_lateral_shift_ = std::fmax(target_lateral_shift_, init_state_(0));
    } else if (internal_->planning_status().lateral_shift_status().type() == 
                 LateralShiftStatus::RIGHT && 
               internal_->planning_status().lane_borrow_status().side_pass_direction() ==
                 LaneBorrowStatus::RIGHT_BORROW) {
      target_lateral_shift_ = 
          -internal_->planning_status().lateral_shift_status().distance_m();
      target_lateral_shift_ = std::fmin(target_lateral_shift_, init_state_(0));
    } else if (internal_->planning_status().lateral_shift_status().type() == 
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
  } else if (internal_->planning_status().has_lateral_shift_status()) {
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

void TruckModelOptimizer::RsetTargetInfo() {
  has_pass_through_target_ = false;
  pass_through_target_x_ = 0.0;
  pass_through_target_y_ = 0.0;
  pass_through_target_theta_ = 0.0;
  pass_through_target_l_ = 0.0;
  pass_through_target_theta_error_ = 0.0;
  pass_through_target_index_ = std::numeric_limits<int>::max();
  target_lateral_shift_ = 0.0;
  last_lane_id_ = reference_line_.id();

  // last_lane_change_status_ = lane_change_status_;
}

void TruckModelOptimizer::UpdateTollGateAvmWeightsState(
    const PathBoundary* const boundary) {
  if (internal_ == nullptr ||
      internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE) {
    toll_gate_avm_weights_active_ = false;
    return;
  }
  // The last status is from the last successful plan, including EUDM/MCTO
  // cycles that do not run this optimizer. Reset stale activation on re-entry.
  const auto& last_status = internal_->last_planning_status();
  const bool last_successful_plan_was_toll_gate =
      last_status.has_scenario_status() &&
      last_status.scenario_status().has_scenario_type() &&
      last_status.scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE;
  if (!last_successful_plan_was_toll_gate) {
    toll_gate_avm_weights_active_ = false;
  }
  if (boundary != nullptr && boundary->label() == "regular" &&
      boundary->has_toll_gate_bilateral_constraint()) {
    toll_gate_avm_weights_active_ = true;
  }
}

bool TruckModelOptimizer::IsTollGateAvmWeightsActiveForCurrentBoundary() const {
  return internal_ != nullptr &&
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE &&
      toll_gate_avm_weights_active_ && path_boundary_ != nullptr &&
      path_boundary_->label() == "regular";
}

bool TruckModelOptimizer::OptimizePath(
    const ReferenceLine& reference_line,
    const PathPoint& start_point,
    const PathBoundary* const boundary) {
  UpdateTollGateAvmWeightsState(boundary);
  // 1. Init local virables
  if(!InitLocalVirables(start_point, boundary)) {
    return false;
  }

  reference_line_ = reference_line;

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
  CalculateTargetInfo(reference_line);

  // 6. construct optimizal problem and solve
  if (!Optimize()) {
    RsetTargetInfo();
    AERROR << "Optimize of TruckModelOptimizer ERROR With "
           << boundary_label_ << " Boundary.";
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
  FrenetFramePoint pt;
  for (int i = 0; i < num_of_knots_; ++i) {
    pt.set_s(reference_points_[i].s());
    pt.set_l(solution_[i].x[0]);
    pt.set_tractor_heading_error(solution_[i].x[1]);
    if (TruckStateProvider::is_trailer_jointed() &&
        !FLAGS_path_plan_ignore_trailer) {
      pt.set_trailer_heading_error(solution_[i].x[2]);
      pt.set_kappa(solution_[i].x[3]);
    } else {
      pt.set_trailer_heading_error(0.0);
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
  origin_kappas_.clear();
  smooth_kappas_.clear();

  std::vector<std::pair<double, double>> smooth_kappas;
  SmoothKappa(reference_line.reference_points(), &smooth_kappas);
  all_smooth_kappas_ = smooth_kappas;

  const PathPoint start_reference_pt = 
      pnc::PathMatcher::MatchToPath(reference_line.reference_points(), 
                                    planning_start_point_.x(), 
                                    planning_start_point_.y());
  const PathPoint& end_reference_pt = 
    reference_line.GetReferencePoint(planning_end_s_);

  reference_points_.push_back(start_reference_pt);
  double start_kappa = FindSmoothKappa(start_reference_pt.s(), smooth_kappas);
  // reference_points_.back().set_kappa(start_kappa);
  origin_kappas_.push_back(start_reference_pt.kappa());
  smooth_kappas_.push_back(start_kappa);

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
    // reference_points_.back().set_kappa(smooth_kappas[i].second);
    origin_kappas_.push_back(pt.kappa());
    smooth_kappas_.push_back(smooth_kappas[i].second);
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
  // reference_points_.back().set_kappa(end_kappa);

  origin_kappas_.push_back(end_reference_pt.kappa());
  smooth_kappas_.push_back(end_kappa);

  num_of_knots_ = static_cast<int>(reference_points_.size());
  ADEBUG << "num of knots: " << num_of_knots_;
  // DrawSLDebugInfo(origin_reference_points);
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
  const double projected_l = l;
  start_point_stitching_l_used_ = false;
  constexpr double kMaxStitchingProjectedLDiff = 0.3;
  if (has_stitching_frenet_l_ &&
      std::fabs(projected_l - stitching_frenet_l_) <
          kMaxStitchingProjectedLDiff) {
    l = stitching_frenet_l_;
    start_point_stitching_l_used_ = true;
    ADEBUG << "Use stitching Frenet l for OCP init. projected_l="
           << projected_l << ", stitching_l=" << l;
  }
  double tractor_theta_error = 
      pnc::NormalizeAngle(start_point.theta() - reference_point.theta());

  double init_kappa = start_point.kappa();
  if (is_replan_ && init_speed_ < 18.0 / 3.6) {
    l = std::fabs(l) < 0.1 ? 0.0 : l;
    tractor_theta_error = std::fabs(tractor_theta_error) < 2.0 / 180.0 * M_PI ? 0.0 : tractor_theta_error;
    init_kappa = reference_point.kappa();
  }

  // if (lane_change_status_.status() != LaneChangeStatus::LANE_CHANGE &&
  //     !has_target_) {
  //   if (std::fabs(l) < 0.1 && 
  //       std::fabs(tractor_theta_error) < 1.0 / 180.0 * M_PI) {
  //     l = 0.0;
  //     tractor_theta_error = 0.0;
  //     init_kappa = reference_point.kappa();
  //   }
  // }

  if (is_replan_ && IsInLargeCurveTurn(reference_points_) &&
      init_speed_ < 15.0 / 3.6) {
    if (l * tractor_theta_error > kMathEpsilon) {
      tractor_theta_error = 0.0;
      init_kappa = 0.0;
    } else {
      init_kappa = reference_point.kappa();
    }
  }

  if (is_replan_ && IsADCInRightTurn() &&
      init_speed_ < 15.0 / 3.6) {
    ADEBUG << "IsADCInRightTurn, reset start error.";
    tractor_theta_error = 0.0;
    init_kappa = 0.0;
  }

  if (TruckStateProvider::is_trailer_jointed() &&
      !FLAGS_path_plan_ignore_trailer) {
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
#if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
  ADEBUG << "Start Point: " << start_point.DebugString();
  ADEBUG << "First Reference point: " << reference_point.DebugString();
  ADEBUG << "init state: " << init_state_;
#endif
  // TrickLocalizeError();
  last_init_l_ = init_state_(0);
  last_lane_id_ = reference_line_.id();
}

void TruckModelOptimizer::TrickLocalizeError() {
  if (last_pattern_type_ != PatternFsm::Instance()->pattern_type() ||
      last_stage_ != internal_->planning_status().scenario_status().stage_type() ||
      last_lane_id_ != reference_line_.id()) {
    last_init_l_ = init_state_(0);
    last_pattern_type_ = PatternFsm::Instance()->pattern_type();
    last_stage_ = internal_->planning_status().scenario_status().stage_type();
    last_lane_id_ = reference_line_.id();
    return;
  }

  last_pattern_type_ = PatternFsm::Instance()->pattern_type();
  last_stage_ = internal_->planning_status().scenario_status().stage_type();
  last_lane_id_ = reference_line_.id();

  if (!is_replan_ &&
      lane_change_status_.status() == LaneChangeStatus::LANE_FOLLOW &&
      path_boundary_->is_path_boundary_clear() &&
      internal_->planning_status().has_lateral_shift_status() &&
      internal_->planning_status().lateral_shift_status().type() 
          == LateralShiftStatus::NONE &&
      internal_->planning_status().has_lane_borrow_status() &&
      internal_->planning_status().lane_borrow_status().side_pass_direction() 
          == LaneBorrowStatus::NONE &&
      !IsADCInRightTurn() &&
      init_speed_ > 25.0 / 3.6) {
    if (std::fabs(init_state_(0)) > std::fabs(last_init_l_) + pnc::kMathEpsilon) {
      ADEBUG << "Trick Localiza error.";
      constexpr double l_min = 0.00;
      constexpr double l_max = 0.01;
      double speed = init_speed_;
      if (speed < 25.0 / 3.6) {
        speed = 0.0;
      } else if (speed > 22.22) {
        speed = 22.22;
      }
      double speed_ratio = speed / 22.22;
      double l_amend = l_min * (1.0 - speed_ratio) + speed_ratio * l_max;
      double l = last_init_l_ > 0.0 ? std::fmax(0.0, last_init_l_ - l_amend)
                                    : std::fmin(0.0, last_init_l_ + l_amend);
      init_state_(0) = l;
    }
  }

  if (!is_replan_ && IsADCInRightTurn() && init_speed_ < 20.0 / 3.6) {
    if (std::fabs(init_state_(0)) > std::fabs(last_init_l_) + pnc::kMathEpsilon) {
      ADEBUG << "Trick Localiza error in right turn.";
      constexpr double l_min = 0.00;
      constexpr double l_max = 0.01;
      double speed = init_speed_;
      if (speed < 2.0 / 3.6) {
        speed = 2.0 / 3.6;
      } else if (speed > 22.22) {
        speed = 22.22;
      }
      double speed_ratio = speed / 22.22 * 0.01;
      double l_amend = l_min * (1.0 - speed_ratio) + speed_ratio * l_max;
      ADEBUG << "l_amend: " << l_amend;
      double l = last_init_l_ > 0.0 ? std::fmax(0.0, last_init_l_ - l_amend)
                                    : std::fmin(0.0, last_init_l_ + l_amend);
      init_state_(0) = l;
    }
  }

  last_init_l_ = init_state_(0);
}

void TruckModelOptimizer::CalculateTargetGapLWeightScale() {
  if (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
    target_gap_scale_ = 1.0;
    return;
  }

  if (is_replan_ || is_replan_delacy_) {
    target_gap_scale_ = 1.0;
    return;
  }

  if (internal_->planning_status().has_lateral_shift_status() &&
      internal_->planning_status().lateral_shift_status().type() != LateralShiftStatus::NONE &&
      internal_->planning_status().lateral_shift_status().emergency_shift()) {
    target_gap_scale_ = 1.0;
    return;
  }

  double gap = std::fabs(target_lateral_shift_ - init_state_(0));
  constexpr double kMaxGap = 0.5;  // scale: 0.2
  constexpr double kMidGap = 0.2;  // scale: 0.8
  constexpr double kMinGap = 0.08; // scale: 1.0
  
  constexpr double kMinLWeightScale = 0.2;
  constexpr double kMidLWeightScale = 0.8;

  if (gap < kMinGap + 1e-5) {
    target_gap_scale_ = 1.0;
  } else if (gap <= kMidGap + 1e-5) {
    double scale = (1.0 - kMidLWeightScale) / (kMinGap - kMidGap) * (gap - kMinGap) + 1.0;
    target_gap_scale_ = std::fmin(1.0, std::fmax(kMidLWeightScale, scale));
  } else {
    double scale = (kMidLWeightScale - kMinLWeightScale) /
        (kMidGap - kMaxGap) * (gap - kMidGap) + kMidLWeightScale;
    target_gap_scale_ = std::fmin(1.0, std::fmax(kMinLWeightScale, scale));
    ADEBUG << "target gap l weight scale, gap: " << gap
           << ", scale: " << scale
           << ", final scale: " << target_gap_scale_;
  }
}

double TruckModelOptimizer::SmoothLConvergenceRateWithTargetGapScale(
    const double base_l_convergence_rate) const {
  constexpr TargetGapLRateMode kTargetGapLRateMode =
      TargetGapLRateMode::SMOOTHSTEP;
  constexpr double kMinTargetGapLRate = 100.0;
  constexpr double kMinGap = 0.08;
  constexpr double kMidGap = 0.2;
  constexpr double kMaxGap = 0.5;
  if (base_l_convergence_rate <= kMinTargetGapLRate) {
    return base_l_convergence_rate;
  }

  const double gap = std::fabs(target_lateral_shift_ - init_state_(0));
  if (kTargetGapLRateMode == TargetGapLRateMode::LUT) {
    static const pnc::LookupTable1D l_rate_scale_lut({
        {kMinGap, 1.0},
        {kMidGap, kMinTargetGapLRate / 1000.0},
        {kMaxGap, kMinTargetGapLRate / 1000.0},
    });
    const double scale =
        std::fmin(1.0, std::fmax(0.0, l_rate_scale_lut.Lookup(gap)));
    return std::fmax(kMinTargetGapLRate,
                     base_l_convergence_rate * scale);
  }

  if (gap <= kMinGap) {
    return base_l_convergence_rate;
  }
  if (gap >= kMidGap) {
    return kMinTargetGapLRate;
  }
  const double ratio = (gap - kMinGap) / (kMidGap - kMinGap);
  const double smooth_ratio = ratio * ratio * (3.0 - 2.0 * ratio);
  return base_l_convergence_rate +
      (kMinTargetGapLRate - base_l_convergence_rate) * smooth_ratio;
}

bool TruckModelOptimizer::IsLateralShiftActive() const {
  return internal_ != nullptr &&
      internal_->planning_status().has_lateral_shift_status() &&
      internal_->planning_status().lateral_shift_status().type() !=
          LateralShiftStatus::NONE;
}

double TruckModelOptimizer::GetCurrentLateralShiftTargetL() const {
  if (!IsLateralShiftActive()) {
    return 0.0;
  }

  const auto& lateral_shift_status =
      internal_->planning_status().lateral_shift_status();
  if (lateral_shift_status.type() == LateralShiftStatus::LEFT) {
    return lateral_shift_status.distance_m();
  }
  if (lateral_shift_status.type() == LateralShiftStatus::RIGHT) {
    return -lateral_shift_status.distance_m();
  }
  return 0.0;
}

bool TruckModelOptimizer::LateralShiftExitLRateRecovery::ShouldStartRecovery(
    const double last_shift_target_l) const {
  constexpr bool kEnableLateralShiftExitLRateRecovery = true;
  constexpr double kLaneShiftExitRecoveryMinGap = 0.1;
  constexpr double kLaneShiftExitRecoveryMaxGap = 0.2;
  if (!kEnableLateralShiftExitLRateRecovery) {
    return false;
  }
  const double last_shift_offset = std::fabs(last_shift_target_l);
  return last_shift_offset >= kLaneShiftExitRecoveryMinGap &&
      last_shift_offset <= kLaneShiftExitRecoveryMaxGap;
}

double TruckModelOptimizer::LateralShiftExitLRateRecovery::
    CalculateRecoveryLRate(const double current_gap) const {
  constexpr double kLaneShiftExitRecoveryMinGap = 0.1;
  constexpr double kLaneShiftExitRecoveryMaxGap = 0.2;
  constexpr double kLaneShiftExitRecoveryMinLRate = 50.0;
  constexpr double kLaneShiftExitRecoveryMaxLRate = 100.0;

  const double ratio =
      (kLaneShiftExitRecoveryMaxGap - current_gap) /
      (kLaneShiftExitRecoveryMaxGap - kLaneShiftExitRecoveryMinGap);
  const double smooth_ratio = ratio * ratio * (3.0 - 2.0 * ratio);
  return kLaneShiftExitRecoveryMinLRate +
      (kLaneShiftExitRecoveryMaxLRate - kLaneShiftExitRecoveryMinLRate) *
      smooth_ratio;
}

double TruckModelOptimizer::LateralShiftExitLRateRecovery::UpdateAndApply(
    const double now, const bool lateral_shift_active,
    const double lateral_shift_target_l, const double current_gap,
    const bool recovery_allowed, const double original_l_convergence_rate) {
  constexpr bool kEnableLateralShiftExitLRateRecovery = true;
  constexpr double kLaneShiftExitRecoveryMinGap = 0.1;
  constexpr double kLaneShiftExitRecoveryMaxGap = 0.2;
  constexpr double kLaneShiftExitRecoveryMaxDuration = 3.0;

  if (!kEnableLateralShiftExitLRateRecovery) {
    was_lateral_shift_active_ = false;
    recovery_active_ = false;
    recovery_allowed_ = false;
    last_active_lateral_shift_target_l_ = 0.0;
    return original_l_convergence_rate;
  }
  recovery_allowed_ = recovery_allowed;

  if (lateral_shift_active) {
    last_active_lateral_shift_target_l_ = lateral_shift_target_l;
    recovery_active_ = false;
    was_lateral_shift_active_ = true;
    return original_l_convergence_rate;
  }

  if (was_lateral_shift_active_) {
    recovery_active_ = ShouldStartRecovery(last_active_lateral_shift_target_l_);
    recovery_start_time_ = now;
  }

  was_lateral_shift_active_ = false;

  if (!recovery_active_) {
    return original_l_convergence_rate;
  }

  const double elapsed_time = now - recovery_start_time_;
  if (elapsed_time < 0.0 || elapsed_time > kLaneShiftExitRecoveryMaxDuration) {
    recovery_active_ = false;
    return original_l_convergence_rate;
  }

  if (!recovery_allowed) {
    recovery_active_ = false;
    return original_l_convergence_rate;
  }

  if (current_gap < kLaneShiftExitRecoveryMinGap) {
    recovery_active_ = false;
    return original_l_convergence_rate;
  }
  if (current_gap >= kLaneShiftExitRecoveryMaxGap) {
    return original_l_convergence_rate;
  }

  const double recovery_l_rate = CalculateRecoveryLRate(current_gap);
  const double l_convergence_rate =
      std::max(original_l_convergence_rate, recovery_l_rate);
  return l_convergence_rate;
}

void TruckModelOptimizer::ApplyTargetLaneConvergenceReplanScaleFloor() {
  if (!IsRapidTargetLaneConvergenceMode()) {
    return;
  }
  const double original_replan_scale = replan_delacy_scale_;
  replan_delacy_scale_ = std::max(
      replan_delacy_scale_,
      target_lane_convergence_result_.replan_scale_floor);
  if (replan_delacy_scale_ > original_replan_scale + pnc::kMathEpsilon) {
    ADEBUG << "Apply target lane rapid convergence replan scale floor. "
           << "original=" << original_replan_scale
           << ", compensated=" << replan_delacy_scale_
           << ", l=" << target_lane_convergence_result_.lateral_offset
           << ", theta=" << target_lane_convergence_result_.theta_error
           << ", kappa=" << target_lane_convergence_result_.kappa
           << ", tlc=" << target_lane_convergence_result_.tlc;
  }
}

bool TruckModelOptimizer::IsRapidTargetLaneConvergenceMode() const {
  return target_lane_convergence_result_.mode ==
      TargetLaneConvergenceMode::RAPID_CONVERGENCE_MODE;
}

double TruckModelOptimizer::CalculateTurnAroundDirectionalKappa() const {
  constexpr double kLSignDeadband = 0.2;
  const double init_l = init_state_(0);
  if (std::fabs(init_l) < kLSignDeadband) {
    return 0.0;
  }
  return init_l > 0.0 ? -init_state_(2) : init_state_(2);
}

double TruckModelOptimizer::CalculateTurnAroundLConvergenceRate(
    const double original_l_convergence_rate) const {
  constexpr double kBaseTurnAroundLRate = 2000.0;
  constexpr double kMinTurnAroundLRate = 2.0;
  constexpr double kMaxTurnAroundLRate = 2000.0;
  static const pnc::LookupTable1D l_scale_lut({
      {0.0, 2.00},
      {0.5, 2.00},
      {1.0, 1.00},
      {1.5, 0.55},
      {2.0, 0.30},
      {2.5, 0.001},
      {3.0, 0.0005},
      {4.0, 0.0003},
      {5.0, 0.0001},
  });
  static const pnc::LookupTable1D directional_kappa_scale_lut({
      {-0.20, 0.10},
      {-0.10, 0.20},
      {-0.05, 0.40},
      {-0.02, 0.70},
      {0.00, 1.00},
      {0.02, 1.00},
      {0.05, 0.90},
      {0.08, 0.70},
      {0.10, 0.55},
      {0.12, 0.50},
      {0.20, 0.50},
  });

  const double init_l = init_state_(0);
  const double init_kappa = init_state_(2);
  const double directional_kappa = CalculateTurnAroundDirectionalKappa();
  const double l_scale = l_scale_lut.Lookup(std::fabs(init_l));
  const double kappa_scale =
      directional_kappa_scale_lut.Lookup(directional_kappa);
  const double combined_scale = std::min(1.0, l_scale * kappa_scale);
  double l_rate = kBaseTurnAroundLRate * combined_scale;
  l_rate = std::max(kMinTurnAroundLRate,
                    std::min(kMaxTurnAroundLRate, l_rate));
  l_rate = std::max(l_rate, original_l_convergence_rate);

  ADEBUG << "Turn-around l convergence rate lookup. original="
         << original_l_convergence_rate
         << ", init_l=" << init_l
         << ", init_kappa=" << init_kappa
         << ", directional_kappa=" << directional_kappa
         << ", l_scale=" << l_scale
         << ", kappa_scale=" << kappa_scale
         << ", combined_scale=" << combined_scale
         << ", result=" << l_rate;
  return l_rate;
}

void TruckModelOptimizer::CalculateLaneChangeLWeightScale() {
  if (lane_change_status_.status() != LaneChangeStatus::LANE_CHANGE) {
    lane_change_l_weight_scale_ = 1.0;
    return;
  }

  if (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
    constexpr double kDefaultLaneWidth = 3.6;
    constexpr double kMaxLaneWidth = 4.5;
    constexpr double kMinLWeightScale = 0.3;
    double init_l = std::fabs(init_state_(0));
    double scale = (1.0 - kMinLWeightScale) / (kDefaultLaneWidth - kMaxLaneWidth) * (init_l - kDefaultLaneWidth) + 1.0;
    lane_change_l_weight_scale_ = std::fmin(1.0, std::fmax(kMinLWeightScale, scale));
    return;
  }
}

void TruckModelOptimizer::CalculateLaneFollowLWeightScale() {
  if (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
    lane_follow_l_weight_scale_ = 1.0;
    return;
  }

  if (lane_change_status_.status() != LaneChangeStatus::LANE_CHANGE) {
    constexpr double kMaxL = 3.6;
    constexpr double kMinL = 2.0;
    constexpr double kMinLWeightScale = 0.15;
    double init_l = std::fabs(init_state_(0));
    double scale = (1.0 - kMinLWeightScale) / (kMinL - kMaxL) * (init_l - kMinL) + 1.0;
    lane_follow_l_weight_scale_ = std::fmin(1.0, std::fmax(kMinLWeightScale, scale));
    // AERROR << "lane_follow_l_weight_scale_: " << lane_follow_l_weight_scale_;
    return;
  }
}

double TruckModelOptimizer::CalculateLateralConvergenceRate() {
  const double init_l = init_state_(0);
  const double init_theta_error = init_state_(1);
  const double target_l = target_lateral_shift_;
  const double now = pnc::Time::NowInSeconds();
  const bool lateral_shift_active = IsLateralShiftActive();
  const double lateral_shift_target_l = GetCurrentLateralShiftTargetL();

  double l_convergence_rate = 1.0;
  if (has_pass_through_target_) {
    if (std::fabs(init_l - pass_through_target_l_) < 0.1 && 
        std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI &&
        path_boundary_->is_path_boundary_clear() &&
        !is_replan_ &&
        !is_replan_delacy_) {
      l_convergence_rate =
          SmoothLConvergenceRateWithTargetGapScale(1000.0);
    }
  } else {
    if (std::fabs(init_l - target_l) < 0.1 &&
        std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI &&
        // init_speed_ < 50.0 / 3.6 &&
        lane_change_status_.status() == LaneChangeStatus::LANE_FOLLOW &&
        (path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_) &&
        !is_replan_ &&
        !is_replan_delacy_) {
      l_convergence_rate =
          SmoothLConvergenceRateWithTargetGapScale(1000.0);
    }
  }
  const bool lateral_shift_exit_l_rate_recovery_allowed =
      !has_pass_through_target_ &&
      lane_change_status_.status() == LaneChangeStatus::LANE_FOLLOW &&
      (path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_) &&
      !is_replan_ &&
      !is_replan_delacy_;
  l_convergence_rate = lateral_shift_exit_l_rate_recovery_.UpdateAndApply(
      now, lateral_shift_active, lateral_shift_target_l,
      std::fabs(init_l - target_lateral_shift_),
      lateral_shift_exit_l_rate_recovery_allowed, l_convergence_rate);
  if (internal_->planning_status().has_lateral_shift_status() &&
      internal_->planning_status().lateral_shift_status().type() != LateralShiftStatus::NONE &&
      internal_->planning_status().lateral_shift_status().emergency_shift()) {
    double shift_gap = std::fabs(init_l - target_lateral_shift_);
    if (shift_gap < 0.1) {
      AERROR << "Emergency Shift, Set l_convergence_rate 100.";
      l_convergence_rate = 100.0;
    } else if (shift_gap < 0.3) {
      AERROR << "Emergency Shift, Set l_convergence_rate 100.";
      l_convergence_rate = 100.0;
    } else {
      AERROR << "Emergency Shift, Set l_convergence_rate 50.";
      l_convergence_rate = 50.0;
    }
  }
  if ((IsRightTurnBeforeADC() || IsLeadVehicleInTurn()) && 
      init_speed_ < 55.0 / 3.6 &&
      lane_change_status_.status() == LaneChangeStatus::LANE_FOLLOW &&
      (internal_->planning_status().has_lateral_shift_status() &&
       internal_->planning_status().lateral_shift_status().type() 
           == LateralShiftStatus::NONE &&
       internal_->planning_status().has_lane_borrow_status() &&
       internal_->planning_status().lane_borrow_status().side_pass_direction() 
           == LaneBorrowStatus::NONE) &&
      !is_replan_ &&
      !is_replan_delacy_ &&
      (std::fabs(init_l - target_lateral_shift_) < 0.2 || std::fabs(init_l - last_init_l_) < 0.2) && 
      std::fabs(init_theta_error) < 10.0 / 180.0 * M_PI) {
    if (l_convergence_rate < 100.0) {
      l_convergence_rate =
          SmoothLConvergenceRateWithTargetGapScale(500.0);
    }

    if ((std::fabs(init_l - target_l) < 0.15 || std::fabs(init_l - last_init_l_) < 0.2) &&
        std::fabs(init_theta_error) < 8.0 / 180.0 * M_PI &&
        (path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_)) {
      l_convergence_rate =
          SmoothLConvergenceRateWithTargetGapScale(1000.0);
    }

    ADEBUG << "In right turn, l_convergence_rate: " << l_convergence_rate;
  }
  if (l_convergence_rate < 100 && !is_replan_ && !is_replan_delacy_) {
    if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON &&
        lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
      if (std::fabs(init_l - pass_through_target_l_) < 0.1 && 
          std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI &&
        path_boundary_->is_path_boundary_clear()) {
        l_convergence_rate = 1000.0;
        ADEBUG << "In PLATOON && LANE_CHANGE: " << l_convergence_rate;
      } else if (std::fabs(init_l - pass_through_target_l_) < 0.1 && 
                 std::fabs(init_theta_error) < 5.0 / 180.0 * M_PI) {
        l_convergence_rate = 500.0;
        ADEBUG << "In PLATOON && LANE_CHANGE && obstacle: " << l_convergence_rate;
      } else if (std::fabs(init_l - pass_through_target_l_) < 0.2 && 
                 std::fabs(init_theta_error) < 10.0 / 180.0 * M_PI) {
        l_convergence_rate = 100.0;
        ADEBUG << "In PLATOON && LANE_CHANGE && big init error: " << l_convergence_rate;
      }
    }
  }
  if (internal_->planning_status().scenario_status().scenario_type() 
         == pnc::ScenarioType::PLATOON_TOLL_GATE &&
      init_speed_ < 10.0 / 3.6) {
    l_convergence_rate = 1000.0;
    if (IsTollGateAvmWeightsActiveForCurrentBoundary()) {
      l_convergence_rate = 10.0;
    }
    leave_toll_scenario_time_ = pnc::Time::NowInSeconds();
    ADEBUG << "In PLATOON_TOLL_GATE Scenario";
  } else {
    double leave_toll_duration = pnc::Time::NowInSeconds() - leave_toll_scenario_time_;
    if (leave_toll_duration < 5.0 && leave_toll_duration > 0.0) {
      l_convergence_rate = 1000.0;
      ADEBUG << "Just Leave PLATOON_TOLL_GATE Scenario";
    }
  }
#if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
  ADEBUG << "l_convergence_rate: " << l_convergence_rate;
#endif
  return l_convergence_rate;
}

bool TruckModelOptimizer::IsLeadVehicleInTurn() {
  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON &&
      internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::VEHICLE_FOLLOW) {
    return false;
  }

  if (internal_->planning_status().scenario_status().stage_type() 
          == pnc::StageType::PLATOON_FOLLOW_STAGE &&
      internal_->planning_status().lane_change_status().status() == 
          LaneChangeStatus::LANE_CHANGE ) {
    return false;
  }
  double ego_speed = pnc::TruckStateProvider::speed();
  if (ego_speed > 35.0 / 3.6) {
    return false;
  }

  pnc::PathPoint lv_pose = LeadVehicle::Instance()->current_path_point();

  pnc::SLPoint  ego_sl_point, lv_sl_point;
  reference_line_.XYToSL(pnc::Vec2d(planning_start_point_.x(), 
                                    planning_start_point_.y()),
                         &ego_sl_point);
  reference_line_.XYToSL(pnc::Vec2d(lv_pose.x(), 
                                    lv_pose.y()),
                         &lv_sl_point);
  double preview = 50.0;
  preview = std::fmin(ego_sl_point.s() + preview, lv_sl_point.s());
  
  constexpr double max_kappa = 0.01;
  for (const auto& pt : reference_line_.reference_points()) {
    if (pt.s() < ego_sl_point.s() - 10.0) {
      continue;
    } 
    if (pt.s() > preview) {
      break;;
    }
    if (std::fabs(pt.kappa()) > max_kappa + pnc::kMathEpsilon) {
      return true;
    }
  }

  return false;  
}

bool TruckModelOptimizer::SmoothKappa(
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
  constexpr double kMaxDKappa = 0.001;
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

double TruckModelOptimizer::FindSmoothKappa(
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

bool TruckModelOptimizer::IsInLargeCurveTurn(
    const std::vector<pnc::PathPoint>& path_points) {
  double sum = 0;
  double size = 0;
  for (int i = 0; i < std::min(static_cast<int>(path_points.size()), 5); ++i) {
    sum += path_points[i].kappa();
    ++size;
  }
  if (size < 1) {
    return false;
  }
  return (sum / size) > 0.02;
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
  ocp_debug_snapshot_.valid = false;
  boundary_label_ = boundary->label();
#if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
  ADEBUG << "boundary_start_s_: " << boundary_start_s_;
  ADEBUG << "boundary_delta_s_: " << boundary_delta_s_;
  ADEBUG << "boundary_end_s_: " << boundary_end_s_;
  ADEBUG << "planning_end_s_: " << planning_end_s_;
#endif
  CalculatePathBoundClear();
  return true;
}

void TruckModelOptimizer::CaptureOcpDebugSnapshot(
    const bool trailer, const double l_rate, const double ratio_com,
    const int constraint_mode, const bool lane_change_right_turn,
    const int right_turn_index) {
  ocp_debug_snapshot_.valid = true;
  ocp_debug_snapshot_.trailer = trailer;
  ocp_debug_snapshot_.boundary = boundary_label_;
  ocp_debug_snapshot_.init_l = init_state_(0);
  ocp_debug_snapshot_.init_theta = init_state_(1);
  ocp_debug_snapshot_.init_kappa = init_state_(trailer ? 3 : 2);
  ocp_debug_snapshot_.init_beta = trailer ? init_state_(2) : 0.0;
  ocp_debug_snapshot_.weights = weights_;
  ocp_debug_snapshot_.l_rate = l_rate;
  ocp_debug_snapshot_.replan_scale = replan_delacy_scale_;
  ocp_debug_snapshot_.lane_change_scale = lane_change_l_weight_scale_;
  ocp_debug_snapshot_.lane_follow_scale = lane_follow_l_weight_scale_;
  ocp_debug_snapshot_.target_gap_scale = target_gap_scale_;
  ocp_debug_snapshot_.ratio_com = ratio_com;
  ocp_debug_snapshot_.has_pass_through_target = has_pass_through_target_;
  ocp_debug_snapshot_.pass_through_target_index =
      has_pass_through_target_ ? pass_through_target_index_ : -1;
  ocp_debug_snapshot_.pass_through_target_l = pass_through_target_l_;
  ocp_debug_snapshot_.pass_through_target_theta =
      pass_through_target_theta_error_;
  ocp_debug_snapshot_.switch_protection =
      reference_line_switch_protection_active_ ||
      lane_cruise_to_lead_follow_switch_protection_active_;
  ocp_debug_snapshot_.path_boundary_clear =
      path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_;
  ocp_debug_snapshot_.constraint_mode = constraint_mode;
  ocp_debug_snapshot_.lane_change_right_turn = lane_change_right_turn;
  ocp_debug_snapshot_.right_turn_index =
      lane_change_right_turn ? right_turn_index : -1;
  ocp_debug_snapshot_.target_lane_convergence_mode =
      static_cast<int>(target_lane_convergence_result_.mode);
  ocp_debug_snapshot_.target_lane_convergence_l =
      target_lane_convergence_result_.lateral_offset;
  ocp_debug_snapshot_.target_lane_convergence_theta =
      target_lane_convergence_result_.theta_error;
  ocp_debug_snapshot_.target_lane_convergence_kappa =
      target_lane_convergence_result_.kappa;
  ocp_debug_snapshot_.target_lane_convergence_tlc =
      target_lane_convergence_result_.tlc;
  ocp_debug_snapshot_.lateral_shift_exit_recovery_active =
      lateral_shift_exit_l_rate_recovery_.active();
  ocp_debug_snapshot_.lateral_shift_exit_recovery_allowed =
      lateral_shift_exit_l_rate_recovery_.allowed();
  ocp_debug_snapshot_.start_point_stitching_l_used =
      start_point_stitching_l_used_;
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

void TruckModelOptimizer::CalculatePathBoundClear() {
  is_path_boundary_clear_ = true;
  int bound_size = static_cast<int>(path_boundary_->lane_boundary().size());
  int obs_bound_size = static_cast<int>(path_boundary_->obstacle_boundary().size());
  if (bound_size != obs_bound_size) {
    return;
  }
  for (int i = 0; i < bound_size; ++i) {
    if (std::fabs(path_boundary_->lane_boundary().at(i).first - 
            path_boundary_->obstacle_boundary().at(i).first) < pnc::kMathEpsilon ||
        std::fabs(path_boundary_->lane_boundary().at(i).second - 
            path_boundary_->obstacle_boundary().at(i).second) < pnc::kMathEpsilon) {
      is_path_boundary_clear_ = false;
      return;
    }
  }
}

bool TruckModelOptimizer::Optimize() {
  if (TruckStateProvider::is_trailer_jointed() &&
      !FLAGS_path_plan_ignore_trailer) {
    ADEBUG << "Path Optimizer With Trailer.";
    return OptimizeWithTrailer();
  } else {
    ADEBUG << "Path Optimizer Without Trailer.";
    return OptimizeOnlyTractor();
  }
}

bool TruckModelOptimizer::IsSimilarReferenceLineSwitchAllowed() const {
  constexpr double kMaxSimilarSwitchAbsTargetLateralShift = 0.1;
  return similar_reference_line_switch_active_ &&
      path_boundary_ != nullptr && !has_pass_through_target_ &&
      std::fabs(target_lateral_shift_) <
          kMaxSimilarSwitchAbsTargetLateralShift;
}

bool TruckModelOptimizer::OptimizeWithTrailer() {
  // init size of OcpQp problem
  truck_ocp_qps_.clear();
  truck_ocp_qps_.resize(num_of_knots_);
  SetWarmStartValue();

  // dynamics
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    
    double kappa = smooth_kappas_[i];
    if (!FLAGS_enable_restrict_kappa_path_optimization) {
      kappa = origin_kappas_[i];
    }
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &truck_sys_, &truck_control_, &truck_dis_);
    truck_ocp_qps_[i].A = truck_sys_;
    truck_ocp_qps_[i].B = truck_control_;
    truck_ocp_qps_[i].b = truck_dis_;
  }

  double l_convergence_rate = CalculateLateralConvergenceRate();
  if (IsRapidTargetLaneConvergenceMode()) {
    const double original_l_convergence_rate = l_convergence_rate;
    l_convergence_rate =
        target_lane_convergence_result_.l_convergence_rate;
    ADEBUG << "Apply target lane rapid convergence l rate. original="
           << original_l_convergence_rate
           << ", compensated=" << l_convergence_rate;
  }

  // cost function
  truck_Q_(0, 0) = weights_.l() * l_convergence_rate;
  truck_Q_(1, 1) = weights_.theta();
  truck_Q_(2, 2) = weights_.beta();
  // truck_Q_(3, 3) = weights_.kappa();
  truck_R_(0, 0) = weights_.dkappa();
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    truck_ocp_qps_[i].Q = truck_Q_;
    truck_ocp_qps_[i].R = truck_R_;
    truck_ocp_qps_[i].S = truck_S_;
    // truck_ocp_qps_[i].q = truck_q_;
    truck_ocp_qps_[i].r = truck_r_;
    truck_q_[0] = -weights_.l() * l_convergence_rate * target_l_[i];
    // truck_q_[3] = -weights_.kappa() * reference_points_[i].kappa();
    truck_ocp_qps_[i].q = truck_q_;
  }
  // truck_q_[3] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  truck_ocp_qps_[num_of_knots_ - 1].Q = truck_Q_;
  truck_ocp_qps_[num_of_knots_ - 1].q = truck_q_;

  if (has_pass_through_target_) {
    Zl_(0, 0) = weights_.target_l_slack();
    Zl_(1, 1) = weights_.target_theta_slack();
    Zu_(0, 0) = weights_.target_l_slack();
    Zu_(1, 1) = weights_.target_theta_slack();
    lls_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack(),
                                  weights_.max_target_theta_slack()).finished();
    lus_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack(),
                                  weights_.max_target_theta_slack()).finished();
  } else {
    pass_through_target_index_ = std::numeric_limits<int>::max();
  }

  // box constraints
  truck_ocp_qps_[0].idxbx = {0, 1, 2, 3};
  truck_ocp_qps_[0].lbx = init_state_;
  truck_ocp_qps_[0].ubx = init_state_;
  for (int i = 1; i < num_of_knots_ && i < pass_through_target_index_; ++i) {
    std::pair<double, double> bound = 
        CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());

    double l_lb = bound.first;
    double l_ub = bound.second;
    Zl_opl_(0, 0) = weights_.target_l_slack();
    Zu_opl_(0, 0) = weights_.target_l_slack();
    if (init_state_(0) > 0.0) {
      l_lb = -0.01;
      lls_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
      lus_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
    } else {
      l_ub = 0.01;
      lls_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
      lus_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
    }
    
    truck_ocp_qps_[i].Zl = Zl_opl_;
    truck_ocp_qps_[i].Zu = Zu_opl_;
    truck_ocp_qps_[i].zl = zl_opl_; 
    truck_ocp_qps_[i].zu = zu_opl_;
    truck_ocp_qps_[i].idxs = {0};
    truck_ocp_qps_[i].lls = lls_opl_;
    truck_ocp_qps_[i].lus = lus_opl_;


    truck_ocp_qps_[i].idxbx = {0, 1, 2, 3};
    truck_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(4) << l_lb, 
                               -FLAGS_tractor_heading_error_bound,
                               -FLAGS_trailer_heading_error_bound, 
                               -kappa_limit_).finished();
    truck_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(4) << l_ub, 
                               FLAGS_tractor_heading_error_bound,
                               FLAGS_trailer_heading_error_bound, 
                               kappa_limit_).finished();
  }

  for (int i = pass_through_target_index_; i < num_of_knots_; ++i) {
    truck_ocp_qps_[i].Zl = Zl_;
    truck_ocp_qps_[i].Zu = Zu_;
    truck_ocp_qps_[i].zl = zl_; 
    truck_ocp_qps_[i].zu = zu_;
    truck_ocp_qps_[i].idxs = {0, 1};
    truck_ocp_qps_[i].lls = lls_;
    truck_ocp_qps_[i].lus = lus_;

    truck_ocp_qps_[i].idxbx = {0, 1, 2, 3};
    truck_ocp_qps_[i].lbx = 
        (Eigen::VectorXd(4) << pass_through_target_l_, 
                               pass_through_target_theta_error_,
                               -FLAGS_trailer_heading_error_bound,
                               -kappa_limit_).finished();
    truck_ocp_qps_[i].ubx = 
        (Eigen::VectorXd(4) << pass_through_target_l_, 
                               pass_through_target_theta_error_,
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
  
  constexpr double kTrailerBuffer = 0.0;
  if (path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_) { 
    for (int i = 1; i < num_of_knots_; ++i) {
      // double distance_to_turn;
      // reference_line_.DistanceToTurn(reference_points_[i].s(), 
      //                                &distance_to_turn);
      // if (std::fabs(distance_to_turn) < 10.0) {
      //   continue;
      // }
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

  CaptureOcpDebugSnapshot(
      true, l_convergence_rate, 0.0,
      has_pass_through_target_ ? 4 : 0, false, -1);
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

  CalculateLaneChangeLWeightScale();
  CalculateLaneFollowLWeightScale();
  CalculateTargetGapLWeightScale();

  // dynamics
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    double kappa = smooth_kappas_[i];
    if (!FLAGS_enable_restrict_kappa_path_optimization) {
      kappa = origin_kappas_[i];
    }
    double delta_s = index_delta_s_map_.find(i + 1)->second;
    CalculateTruckStateSpace(kappa, delta_s, &tractor_sys_, &tractor_control_, &tractor_dis_);
    tractor_ocp_qps_[i].A = tractor_sys_;
    tractor_ocp_qps_[i].B = tractor_control_;
    tractor_ocp_qps_[i].b = tractor_dis_;
  }

  double l_convergence_rate = CalculateLateralConvergenceRate();
  double kappa_limit = kappa_limit_;
  const bool raw_is_turn_around = IsTurnAround();
  const bool is_turn_around = UpdateTurnAroundState(raw_is_turn_around);
  if (is_turn_around) {
    l_convergence_rate =
        CalculateTurnAroundLConvergenceRate(l_convergence_rate);
    // kappa_limit = 2.0 * kappa_limit_;
  }
  if (reference_line_switch_protection_active_)
  {
    l_convergence_rate = std::min(
        l_convergence_rate, 200.0);
  }
  if (lane_cruise_to_lead_follow_switch_protection_active_)
  {
    l_convergence_rate = std::min(l_convergence_rate, 50.0);
  }
  if (IsRapidTargetLaneConvergenceMode()) {
    const double original_l_convergence_rate = l_convergence_rate;
    l_convergence_rate =
        target_lane_convergence_result_.l_convergence_rate;
    ADEBUG << "Apply target lane rapid convergence l rate. original="
           << original_l_convergence_rate
           << ", compensated=" << l_convergence_rate;
  }
  const bool similar_switch_allowed =
      IsSimilarReferenceLineSwitchAllowed() && !is_turn_around;
  if (similar_switch_allowed) {
    l_convergence_rate = 1000.0;
  }
//   constexpr double kEmergencyStopRecenterLRateCap = 1.0;
//   if (UpdateEmergencyStopRecenterLRateHoldState(l_convergence_rate)) {
// #if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
//     const double original_l_convergence_rate = l_convergence_rate;
// #endif
//     l_convergence_rate =
//         std::min(l_convergence_rate, kEmergencyStopRecenterLRateCap);
// #if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
//     ADEBUG << "Apply emergency stop recenter l rate cap. original="
//            << original_l_convergence_rate
//            << ", capped=" << l_convergence_rate;
// #endif
//   }
  // cost function
  tractor_Q_(0, 0) = weights_.l() * l_convergence_rate;
  tractor_Q_(1, 1) = weights_.theta();
  // tractor_Q_(2, 2) = weights_.kappa();
  tractor_Q_(2, 2) = 0.0;
  tractor_R_(0, 0) = weights_.dkappa();
  if (is_turn_around) {
    tractor_R_(0, 0) = weights_.dkappa() * 0.03;
  }
  // if (IsTollGateAvmWeightsActiveForCurrentBoundary()) {
  //   tractor_Q_(2, 2) = weights_.kappa() * 5.0;
  //   tractor_R_(0, 0) = weights_.dkappa() * 100.0;
  // }
  if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON &&
      internal_->planning_status().lane_change_status().status() == 
          LaneChangeStatus::LANE_CHANGE &&
      internal_->planning_status().lane_change_status().turn_signal() != 
          pnc::TurnSignal::TURN_NONE) {
    tractor_Q_(2, 2) = weights_.kappa();
    // if (init_speed_ > 50.0 / 3.6) {
      tractor_R_(0, 0) = weights_.dkappa() * 5.0;
    // }
  }
  if (reference_line_switch_protection_active_) {
    tractor_Q_(2, 2) = weights_.kappa();
    tractor_R_(0, 0) =
        weights_.dkappa() * (similar_switch_allowed ? 1.0 : 100.0);
  }
  if (lane_cruise_to_lead_follow_switch_protection_active_) {
    tractor_Q_(2, 2) = weights_.kappa();
    tractor_R_(0, 0) = weights_.dkappa() * 5.0;
  }
  // tractor_q_[1] = -weights_.theta() * target_theta_error_;
  // AERROR << "weight l: " << weights_.l() * l_convergence_rate 
  //        << ", weight theta: " << weights_.theta()
  //        << ", weight kappa: " << weights_.kappa()
  //        << ", weight dkappa: " << weights_.dkappa();
  double ratio_com = lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE ? 0.0 : 1.0;
  bool is_lane_change_right_turn = 
      (lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) &&
      IsRightTurnBeforeADC(200.0);
  int right_trun_index = num_of_knots_;
  if (is_lane_change_right_turn) {
    right_trun_index = DistanceToRightTurn(0.02);
    // kappa_limit = 2.0 * kappa_limit_;
  }
  
  if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON &&
      lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) {
    ratio_com = 1.0;
  }

  constexpr double kEmergencyPullOverPreTargetLWeightScale = 0.2;
  const bool is_emergency_pull_over_with_pass_through_target =
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::EMERGENCY_PULL_OVER &&
      internal_->planning_status().emergency_pull_over_status()
          .plan_pull_over_path() &&
      has_pass_through_target_;
  const auto pre_target_l_weight_scale =
      [&](const int index) {
        return is_emergency_pull_over_with_pass_through_target &&
                       index < pass_through_target_index_
                   ? kEmergencyPullOverPreTargetLWeightScale
                   : 1.0;
      };

  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    tractor_Q_com_(0, 0) = i * ratio_com;
    if (is_lane_change_right_turn && i >= right_trun_index) {
      tractor_Q_com_(0, 0) = i * 3000.0;
    }
    tractor_ocp_qps_[i].Q =
        (tractor_Q_ + tractor_Q_com_) * 
        replan_delacy_scale_ * 
        lane_change_l_weight_scale_ * 
        lane_follow_l_weight_scale_ * 
        target_gap_scale_;
    tractor_ocp_qps_[i].Q(0, 0) *= pre_target_l_weight_scale(i);
    tractor_ocp_qps_[i].R = tractor_R_;
    tractor_ocp_qps_[i].S = tractor_S_;
    // tractor_ocp_qps_[i].q = tractor_q_;
    tractor_ocp_qps_[i].r = tractor_r_;
    // Note: do not set this cost, which will make part of path deviate from the reference
    tractor_q_[0] = (-(weights_.l() * 
        l_convergence_rate + i * ratio_com) *
        target_l_[i]) * 
        replan_delacy_scale_ * 
        lane_change_l_weight_scale_ * 
        lane_follow_l_weight_scale_ * 
        target_gap_scale_;
    tractor_q_[0] *= pre_target_l_weight_scale(i);
    // tractor_q_[2] = -weights_.kappa() * reference_points_[i].kappa();
    tractor_ocp_qps_[i].q = tractor_q_;
  }
  // Note: do not set this cost, which will make part of path deviate from the reference 
  // tractor_q_[2] = -weights_.kappa() * reference_points_[num_of_knots_ - 1].kappa();
  tractor_ocp_qps_[num_of_knots_ - 1].Q = tractor_Q_;
  tractor_ocp_qps_[num_of_knots_ - 1].Q(0, 0) *=
      pre_target_l_weight_scale(num_of_knots_ - 1);
  tractor_ocp_qps_[num_of_knots_ - 1].q = tractor_q_;

  if (has_pass_through_target_) {
    Zl_(0, 0) = weights_.target_l_slack();
    Zl_(1, 1) = weights_.target_theta_slack();
    Zu_(0, 0) = weights_.target_l_slack();
    Zu_(1, 1) = weights_.target_theta_slack();
    lls_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack(),
                                  weights_.max_target_theta_slack()).finished();
    lus_ = (Eigen::VectorXd(2) << weights_.max_target_l_slack(),
                                  weights_.max_target_theta_slack()).finished();
  } else {
    pass_through_target_index_ = std::numeric_limits<int>::max();
  }

  // box constraints
  tractor_ocp_qps_[0].idxbx = {0, 1, 2};
  tractor_ocp_qps_[0].lbx = init_state_;
  tractor_ocp_qps_[0].ubx = init_state_;
  bool is_lane_borrow = internal_->planning_status().has_lane_borrow_status() &&
      internal_->planning_status().lane_borrow_status().is_in_lane_borrow_scenario();
  bool is_lane_shift = internal_->planning_status().has_lateral_shift_status() && 
      internal_->planning_status().lateral_shift_status().type() != LateralShiftStatus::NONE;
  int constraint_mode = has_pass_through_target_ ? 4 : 0;
  
  if (internal_->planning_status().scenario_status().stage_type() == pnc::StageType::PLATOON_FOLLOW_STAGE &&
      IsLeadVehicleInTurn()) {
    AINFO << "IsLeadVehicleInTurn, skip path constraints but keep kappa bound";
    constraint_mode = 3;
    for (int i = 1; i < num_of_knots_; ++i) {
      tractor_ocp_qps_[i].idxbx = {2};
      tractor_ocp_qps_[i].lbx =
          (Eigen::VectorXd(1) << -kappa_limit).finished();
      tractor_ocp_qps_[i].ubx =
          (Eigen::VectorXd(1) << kappa_limit).finished();
    }
  } else {

    if ((internal_->planning_status().scenario_status().scenario_type() !=
            pnc::ScenarioType::PLATOON  && 
        lane_change_status_.status() != LaneChangeStatus::LANE_CHANGE) ||
        (internal_->planning_status().scenario_status().scenario_type() ==
            pnc::ScenarioType::PLATOON &&
        lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE) ||
        is_lane_borrow) {
      if (is_lane_borrow) {
        constraint_mode = 2;
      }
      for (int i = 1; i < num_of_knots_ && i < pass_through_target_index_; ++i) {
        std::pair<double, double> bound = 
            CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
      
        tractor_ocp_qps_[i].idxbx = {0, 1, 2};
        tractor_ocp_qps_[i].lbx = 
            (Eigen::VectorXd(3) << bound.first,
                                  -FLAGS_tractor_heading_error_bound,
                                  -kappa_limit).finished();
        tractor_ocp_qps_[i].ubx = 
            (Eigen::VectorXd(3) << bound.second, 
                                  FLAGS_tractor_heading_error_bound,
                                  kappa_limit).finished();
        
        if (is_lane_change_right_turn && i >= right_trun_index) {
          tractor_ocp_qps_[i].lbx = 
            (Eigen::VectorXd(3) << -100.0,
                                  -FLAGS_tractor_heading_error_bound * 20.0,
                                  -kappa_limit * 2.0).finished();
          tractor_ocp_qps_[i].ubx = 
            (Eigen::VectorXd(3) << 100.0, 
                                  FLAGS_tractor_heading_error_bound * 20.0,
                                  kappa_limit * 2.0).finished();
        }
      }
    } else {
      constraint_mode = 1;
      for (int i = 1; i < num_of_knots_ && i < pass_through_target_index_; ++i) {
        std::pair<double, double> bound = 
            CalculateBoundByS(path_boundary_->path_boundary(), reference_points_[i].s());
        double l_lb = bound.first;
        double l_ub = bound.second;
        Zl_opl_(0, 0) = weights_.target_l_slack();
        Zu_opl_(0, 0) = weights_.target_l_slack();
        if (init_state_(0) > 0.0) {
          l_lb = -0.01;
          lls_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
          lus_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
        } else {
          l_ub = 0.01;
          lls_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
          lus_opl_ = (Eigen::VectorXd(1) << 0.0).finished();
        }

        if (is_lane_shift && internal_->planning_status().lateral_shift_status().type() == LateralShiftStatus::LEFT) {
          if (init_state_(0) > internal_->planning_status().lateral_shift_status().distance_m()) {
            l_lb = internal_->planning_status().lateral_shift_status().distance_m() - 0.01;
          } else {
            l_ub = internal_->planning_status().lateral_shift_status().distance_m() + 0.01;
          }
        }

        if (is_lane_shift && internal_->planning_status().lateral_shift_status().type() == LateralShiftStatus::RIGHT) {
          if (init_state_(0) > -internal_->planning_status().lateral_shift_status().distance_m()) {
            l_lb = -internal_->planning_status().lateral_shift_status().distance_m() - 0.01;
          } else {
            l_ub = -internal_->planning_status().lateral_shift_status().distance_m() + 0.01;
          }
        }
      
        tractor_ocp_qps_[i].Zl = Zl_opl_;
        tractor_ocp_qps_[i].Zu = Zu_opl_;
        tractor_ocp_qps_[i].zl = zl_opl_; 
        tractor_ocp_qps_[i].zu = zu_opl_;
        tractor_ocp_qps_[i].idxs = {0};
        tractor_ocp_qps_[i].lls = lls_opl_;
        tractor_ocp_qps_[i].lus = lus_opl_;

      
        tractor_ocp_qps_[i].idxbx = {0, 1, 2};
        tractor_ocp_qps_[i].lbx = 
            (Eigen::VectorXd(3) << l_lb, 
                                  -FLAGS_tractor_heading_error_bound,
                                  -kappa_limit).finished();
        tractor_ocp_qps_[i].ubx = 
            (Eigen::VectorXd(3) << l_ub, 
                                  FLAGS_tractor_heading_error_bound,
                                  kappa_limit).finished();

        if (is_lane_change_right_turn && i >= right_trun_index) {
          tractor_ocp_qps_[i].lbx = 
            (Eigen::VectorXd(3) << -100.0,
                                  -FLAGS_tractor_heading_error_bound * 20.0,
                                  -kappa_limit * 2.0).finished();
          tractor_ocp_qps_[i].ubx = 
            (Eigen::VectorXd(3) << 100.0, 
                                  FLAGS_tractor_heading_error_bound * 20.0,
                                  kappa_limit * 2.0).finished();
        }
      }
    }

    for (int i = pass_through_target_index_; i < num_of_knots_; ++i) {
      tractor_ocp_qps_[i].Zl = Zl_;
      tractor_ocp_qps_[i].Zu = Zu_;
      tractor_ocp_qps_[i].zl = zl_; 
      tractor_ocp_qps_[i].zu = zu_;
      tractor_ocp_qps_[i].idxs = {0, 1};
      tractor_ocp_qps_[i].lls = lls_;
      tractor_ocp_qps_[i].lus = lus_;

      tractor_ocp_qps_[i].idxbx = {0, 1, 2};
      tractor_ocp_qps_[i].lbx = 
          (Eigen::VectorXd(3) << pass_through_target_l_, 
                                pass_through_target_theta_error_,
                                -kappa_limit).finished();
      tractor_ocp_qps_[i].ubx = 
          (Eigen::VectorXd(3) << pass_through_target_l_, 
                                pass_through_target_theta_error_,
                                kappa_limit).finished();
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
    
    if (path_boundary_->is_path_boundary_clear() || is_path_boundary_clear_) {
      for (int i = 1; i < num_of_knots_; ++i) {
        // double distance_to_turn;
        // reference_line_.DistanceToTurn(reference_points_[i].s(), 
        //                                &distance_to_turn);
        // if (std::fabs(distance_to_turn) < 1.0) {
        //   continue;
        // }
        // tractor tire position constraints, in lane and no collision
        // double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
        // auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
        // auto bound1 = CalculateBoundByS(path_boundary_->lane_boundary(), s_hat1);

        // tractor_C_lane_ << patial1.l, patial1.theta, 0.0;
        // tractor_lg_lane_ << bound1.first - patial1.constant;
        // tractor_ug_lane_ << bound1.second - patial1.constant;
        // tractor_ocp_qps_[i].C = tractor_C_lane_;
        // tractor_ocp_qps_[i].D = tractor_D_lane_;
        // tractor_ocp_qps_[i].lg = tractor_lg_lane_;
        // tractor_ocp_qps_[i].ug = tractor_ug_lane_;

        if (!is_lane_change_right_turn || (is_lane_change_right_turn && i < right_trun_index)) {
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
      }
    } else {
      for (int i = 1; i < num_of_knots_; ++i) {
        // double distance_to_turn;
        // reference_line_.DistanceToTurn(reference_points_[i].s(), 
        //                                &distance_to_turn);
        // if (std::fabs(distance_to_turn) < 1.0) {
        //   continue;
        // }
        // tractor tire position constraints, in lane and no collision
        // double s_hat1 = CalculateTractorStationByInIndex(i, wheel_base_tractor);
        // auto patial1 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_AXLE);
        // auto bound1 = CalculateBoundByS(path_boundary_->path_boundary(), s_hat1);
      
        // // tractor corner position constraints, no collision
        // double s_hat2 = CalculateTractorStationByInIndex(i, foh_tractor);
        // auto patial2 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::FRONT_CORNER);
        // auto bound2 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat2);

        // double s_hat3 = CalculateTractorStationByInIndex(i, roh_tractor);
        // auto patial3 = CalculateTractorEdgeLaterOffsetCoeff(i, CornerType::REAR_CORNER);
        // auto bound3 = CalculateBoundByS(path_boundary_->obstacle_boundary(), s_hat3);

        // tractor_C_ << patial1.l, patial1.theta, 0.0,
        //               patial2.l, patial2.theta, 0.0,
        //               patial3.l, patial3.theta, 0.0;
        // tractor_lg_ << bound1.first - patial1.constant,
        //                bound2.first - patial2.constant,
        //                bound3.first - patial3.constant;
        // tractor_ug_ << bound1.second - patial1.constant,
        //                bound2.second - patial2.constant,
        //                bound3.second - patial3.constant;
        // tractor_ocp_qps_[i].C = tractor_C_;
        // tractor_ocp_qps_[i].D = tractor_D_;
        // tractor_ocp_qps_[i].lg = tractor_lg_;
        // tractor_ocp_qps_[i].ug = tractor_ug_;

        if (!is_lane_change_right_turn || (is_lane_change_right_turn && i < right_trun_index)) {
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
    }
  }
  
  pnc::hpipm::OcpQpIpmSolverSettings solver_settings;
  SetIpmSolverSettings(&solver_settings);

  CaptureOcpDebugSnapshot(
      false, l_convergence_rate, ratio_com, constraint_mode,
      is_lane_change_right_turn, right_trun_index);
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

  if (TruckStateProvider::is_trailer_jointed() &&
      !FLAGS_path_plan_ignore_trailer) {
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
  double kappa = smooth_kappas_[index];
  // kappa = (kappa > 0.03 - pnc::kMathEpsilon) ? 0.03 : kappa;
  // kappa = (kappa < -0.03 + pnc::kMathEpsilon) ? -0.03 : kappa;
  double l, w, d;
  GetTractorCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(kappa) < kMathEpsilon + 5e-2) {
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
  const double kappa = smooth_kappas_[index];
  double l, w, d;
  GetTrailerCornerParams(type, &l, &w, &d);
  
  Partial partial;
  if (std::fabs(kappa) < kMathEpsilon + 5e-2) {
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
  if (std::fabs(kappa) < kMathEpsilon + 5e-2) {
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
  if (std::fabs(kappa) < kMathEpsilon + 5e-2) {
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
      *d = -std::hypot(*l, *w); 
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

void TruckModelOptimizer::SetWarmStartValue() {
  solution_.resize(num_of_knots_);
  int num_of_state = 3;
  if (TruckStateProvider::is_trailer_jointed() &&
      !FLAGS_path_plan_ignore_trailer) {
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

void TruckModelOptimizer::DrawSLDebugInfo(
    const std::vector<pnc::PathPoint>& path_points) {
  pnc::Debug* debug_info = internal_->mutable_debug_info();

  // add s-l chart
  pnc::Chart* chart_s_kappa = debug_info->add_charts();
  chart_s_kappa->set_title("s-kappa");

  double kappa_min = 100.0;
  double kappa_max = -100.0;

  pnc::Line* line_orign = chart_s_kappa->add_line();
  line_orign->set_label("Orign kappa");
  (*line_orign->mutable_properties())["color"] = "k";
  for (const auto& pt : path_points) {
    pnc::Point2D* point2d = line_orign->add_point();
    point2d->set_x(pt.s());
    point2d->set_y(pt.kappa());

    kappa_min = std::fmin(kappa_min, pt.kappa());
    kappa_max = std::fmax(kappa_max, pt.kappa());
  }

  pnc::Line* line_orign_sample = chart_s_kappa->add_line();
  line_orign_sample->set_label("Orign Sample kappa");
  (*line_orign_sample->mutable_properties())["color"] = "r";
  for (const auto& pt : reference_points_) {
    pnc::Point2D* point2d = line_orign_sample->add_point();
    point2d->set_x(pt.s());
    point2d->set_y(pt.kappa());

    kappa_min = std::fmin(kappa_min, pt.kappa());
    kappa_max = std::fmax(kappa_max, pt.kappa());
  }

  chart_s_kappa->mutable_options()->mutable_x()->set_min(0);
  chart_s_kappa->mutable_options()->mutable_x()->set_max(150);
  chart_s_kappa->mutable_options()->mutable_x()->set_label_string("s(m)");

  chart_s_kappa->mutable_options()->mutable_y()->set_min(kappa_min);
  chart_s_kappa->mutable_options()->mutable_y()->set_max(kappa_max);
  chart_s_kappa->mutable_options()->mutable_y()->set_label_string("kappa(1/m)");

}

bool TruckModelOptimizer::IsRightTurnBeforeADC() {
  double distance = 0.0;
  RightTurnPosition right_turn_position = RightTurnPosition::UNKNOWNPOSITION;
  reference_line_.DistanceToTurn(boundary_start_s_, &distance, &right_turn_position);
  if ((right_turn_position == RightTurnPosition::RIGHTTURNFRONT) &&
      distance > -pnc::kMathEpsilon &&
      distance < 100.0) {
    return true;
  } else if ((right_turn_position == RightTurnPosition::RIGHTTURNBACK) &&
             distance > -pnc::kMathEpsilon &&
             distance < 20.0) {
    return true;
  } else if (right_turn_position == RightTurnPosition::INRIGHTTURN) {
    return true;
  }
  return false;
}

bool TruckModelOptimizer::IsRightTurnBeforeADC(
    const double dis_thr) {
  double distance = 0.0;
  reference_line_.DistanceToTurn(boundary_start_s_, &distance);
  if (distance > -pnc::kMathEpsilon &&
      distance < dis_thr) {
    return true;
  }
  return false;
}

int TruckModelOptimizer::DistanceToRightTurn(
    const double kappa_thr) {
  int size = static_cast<int>(reference_points_.size());
  for (int i = 0; i < size; ++i) {
    if (std::fabs(reference_points_[i].kappa()) > kappa_thr) {
      return i;
    }
  }
  return size - 1;
}

bool TruckModelOptimizer::IsADCInRightTurn() {
  double distance = 0.0;
  reference_line_.DistanceToTurn(boundary_start_s_, &distance);
  if (distance > -pnc::kMathEpsilon &&
      distance < pnc::kMathEpsilon) {
    return true;
  }
  return false;  
}

bool TruckModelOptimizer::IsTurnAround() {
  // if (((internal_->planning_status().scenario_status().scenario_type() ==
  //           pnc::ScenarioType::LANE_FOLLOW || 
  //       internal_->planning_status().scenario_status().scenario_type() ==
  //           pnc::ScenarioType::PLATOON) &&
  //      lane_change_status_.status() == LaneChangeStatus::LANE_CHANGE)) {
  //   return false;
  // }

  if (init_speed_ > 30.0 / 3.6) {
    return false;
  }

  if ((internal_->planning_status().scenario_status().scenario_type() ==
             pnc::ScenarioType::PLATOON &&
           reference_line_.id() == std::to_string(9999)) || 
      (internal_->planning_status().scenario_status().scenario_type() ==
             pnc::ScenarioType::VEHICLE_FOLLOW &&
           reference_line_.id() == std::to_string(9998)) ||
      (internal_->planning_status().scenario_status().scenario_type() ==
             pnc::ScenarioType::LANE_FOLLOW &&
           IsTurnAround(boundary_start_s_))) {

    constexpr double kKappaThr = 0.05;
    // Set to 1 to keep the legacy single-point trigger behavior.
    constexpr int kMinContinuousKappaPointCount = 5;

    int continuous_kappa_count = 0;
    int previous_kappa_sign = 0;
    for (const auto kappa : origin_kappas_) {
      const int kappa_sign = kappa > 0.0 ? 1 : -1;
      if (std::fabs(kappa) > kKappaThr &&
          (previous_kappa_sign == 0 ||
           kappa_sign == previous_kappa_sign)) {
        ++continuous_kappa_count;
        previous_kappa_sign = kappa_sign;
        if (continuous_kappa_count >= kMinContinuousKappaPointCount) {
          return true;
        }
      } else {
        continuous_kappa_count = 0;
        previous_kappa_sign = 0;
      }
    }
  }
  
  return false;
}

bool TruckModelOptimizer::UpdateEmergencyStopRecenterLRateHoldState(
    const double l_convergence_rate) {
  constexpr double kEmergencyStopRecenterEgoKappaThreshold = 0.01; // change from 0.02 to 0.01
  const bool is_emergency_stop_recenter =
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::EMERGENCY_STOP &&
      internal_->planning_status().scenario_status().stage_type() ==
          pnc::StageType::EMERGENCY_STOP_RECENTER;
  if (!is_emergency_stop_recenter) {
    emergency_stop_recenter_l_rate_hold_active_ = false;
    return false;
  }

  const double state_kappa =
      init_state_.size() > 2 ? init_state_(2) : pnc::TruckStateProvider::kappa();

  double steer_geometry_kappa = 0.0;
  const double wheel_base = truck_config_.tractor_config().wheel_base();
  if (wheel_base > pnc::kMathEpsilon) {
    steer_geometry_kappa =
        std::tan(pnc::TruckStateProvider::front_wheel_angle()) / wheel_base;
  }

  const double ego_curve_kappa =
      std::max(std::fabs(state_kappa), std::fabs(steer_geometry_kappa));
  const bool trigger_l_rate_hold =
      ego_curve_kappa > kEmergencyStopRecenterEgoKappaThreshold;
  if (trigger_l_rate_hold) {
    emergency_stop_recenter_l_rate_hold_active_ = true;
  }

#if ENABLE_TRUCK_MODEL_OPTIMIZER_VERBOSE_DEBUG
  ADEBUG << "Emergency stop recenter kappa gate. state_kappa="
         << state_kappa
         << ", steer_geometry_kappa=" << steer_geometry_kappa
         << ", ego_curve_kappa=" << ego_curve_kappa
         << ", threshold=" << kEmergencyStopRecenterEgoKappaThreshold
         << ", l_convergence_rate=" << l_convergence_rate
         << ", trigger_hold=" << trigger_l_rate_hold
         << ", hold_active="
         << emergency_stop_recenter_l_rate_hold_active_;
#endif
  return emergency_stop_recenter_l_rate_hold_active_;
}

bool TruckModelOptimizer::UpdateTurnAroundState(
    const bool raw_is_turn_around) {
  constexpr double kTurnAroundSpeedThreshold = 30.0 / 3.6;
  constexpr double kMaxTurnAroundRecoveryHoldTime = 3.0;
  constexpr double kTurnAroundRecoveredKappaThreshold = 0.005;
  // Set to 1 to keep the legacy single-frame raw trigger behavior.
  constexpr int kMinContinuousRawTurnAroundFrameCount = 5;
  const double now = pnc::Time::NowInSeconds();
  const double init_kappa = init_state_.size() > 2 ? init_state_(2) : 0.0;
  const double current_abs_kappa = std::fabs(init_kappa);
  const bool previous_active = turn_around_state_active_;
  const bool previous_raw = was_raw_turn_around_;
  double abs_kappa_rate = 0.0;
  double recovery_hold_time = 0.0;
  const auto log_state = [&](const char* reason) {
    ADEBUG << "Turn-around state update. raw=" << raw_is_turn_around
           << ", active=" << turn_around_state_active_
           << ", init_kappa=" << init_kappa
           << ", abs_kappa_rate=" << abs_kappa_rate
           << ", recovery_hold_time=" << recovery_hold_time
           << ", keep_until=" << turn_around_keep_until_time_
           << ", now=" << now
           << ", reason=" << reason;
  };

  if (init_speed_ > kTurnAroundSpeedThreshold) {
    turn_around_state_active_ = false;
    was_raw_turn_around_ = raw_is_turn_around;
    continuous_raw_turn_around_frame_count_ = 0;
    turn_around_keep_until_time_ = 0.0;
    last_turn_around_kappa_ = current_abs_kappa;
    last_turn_around_kappa_time_ = now;
    if (previous_active) {
      log_state("speed_exit");
    }
    return false;
  }

  if (raw_is_turn_around) {
    ++continuous_raw_turn_around_frame_count_;
    if (continuous_raw_turn_around_frame_count_ <
        kMinContinuousRawTurnAroundFrameCount) {
      was_raw_turn_around_ = false;
      last_turn_around_kappa_ = current_abs_kappa;
      last_turn_around_kappa_time_ = now;
      return false;
    }

    turn_around_state_active_ = true;
    was_raw_turn_around_ = true;
    turn_around_keep_until_time_ = now + kMaxTurnAroundRecoveryHoldTime;
    last_turn_around_kappa_ = current_abs_kappa;
    last_turn_around_kappa_time_ = now;
    if (!previous_active || !previous_raw) {
      recovery_hold_time = kMaxTurnAroundRecoveryHoldTime;
      log_state("raw_active");
    }
    return true;
  }
  continuous_raw_turn_around_frame_count_ = 0;

  if (current_abs_kappa < kTurnAroundRecoveredKappaThreshold) {
    turn_around_state_active_ = false;
    was_raw_turn_around_ = false;
    turn_around_keep_until_time_ = 0.0;
    last_turn_around_kappa_ = current_abs_kappa;
    last_turn_around_kappa_time_ = now;
    if (previous_active) {
      log_state("kappa_recovered");
    }
    return false;
  }

  if (previous_raw && turn_around_state_active_) {
    abs_kappa_rate = CalculateCurrentKappaRate();
    recovery_hold_time = EstimateTurnAroundRecoveryTimeByKappaRate(
        current_abs_kappa, abs_kappa_rate);
    turn_around_keep_until_time_ = now + recovery_hold_time;
    was_raw_turn_around_ = false;
    last_turn_around_kappa_ = current_abs_kappa;
    last_turn_around_kappa_time_ = now;
    log_state("falling_edge_hold");
    return true;
  }

  if (turn_around_state_active_ && now < turn_around_keep_until_time_) {
    was_raw_turn_around_ = false;
    last_turn_around_kappa_ = current_abs_kappa;
    last_turn_around_kappa_time_ = now;
    log_state("hold_active");
    return true;
  }

  turn_around_state_active_ = false;
  was_raw_turn_around_ = false;
  continuous_raw_turn_around_frame_count_ = 0;
  turn_around_keep_until_time_ = 0.0;
  last_turn_around_kappa_ = current_abs_kappa;
  last_turn_around_kappa_time_ = now;
  if (previous_active) {
    log_state("hold_timeout");
  }
  return false;
}

double TruckModelOptimizer::CalculateCurrentKappaRate() {
  constexpr double kMinDeltaTime = 1e-3;
  const double now = pnc::Time::NowInSeconds();
  const double current_abs_kappa =
      init_state_.size() > 2 ? std::fabs(init_state_(2)) : 0.0;
  const double dt = now - last_turn_around_kappa_time_;
  if (dt <= kMinDeltaTime) {
    return 0.0;
  }
  return std::fabs(current_abs_kappa - last_turn_around_kappa_) / dt;
}

double TruckModelOptimizer::EstimateTurnAroundRecoveryTimeByKappaRate(
    const double current_abs_kappa, const double abs_kappa_rate) const {
  constexpr double kMinTurnAroundRecoveryHoldTime = 1.5;
  constexpr double kMaxTurnAroundRecoveryHoldTime = 4.0;
  constexpr double kTurnAroundRecoveredKappaThreshold = 0.005;
  static const pnc::LookupTable1D recovery_time_lut({
      {0.000, 4.0},
      {0.005, 4.0},
      {0.010, 3.8},
      {0.020, 3.4},
      {0.040, 3.0},
      {0.080, 3.0},
      {0.120, 3.0},
  });

  if (current_abs_kappa < kTurnAroundRecoveredKappaThreshold) {
    return 0.0;
  }
  const double recovery_time = recovery_time_lut.Lookup(abs_kappa_rate);
  return std::max(kMinTurnAroundRecoveryHoldTime,
                  std::min(kMaxTurnAroundRecoveryHoldTime, recovery_time));
}

bool TruckModelOptimizer::IsTurnAround(
    const double s) {
  double dis;
  reference_line_.DistanceToUTurn(s, &dis);

  if (dis < 5.0) {
    return true;
  }
  return false;
}

} // namespace planning
} // namespace deepway
