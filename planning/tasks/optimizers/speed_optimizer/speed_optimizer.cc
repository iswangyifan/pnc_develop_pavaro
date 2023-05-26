/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/speed_optimizer/speed_optimizer.h"

#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

namespace deepway {
namespace planning {
constexpr double kMathEpsilon = 1e-5;

constexpr double KStopBuffer = 10.0;
constexpr double KYieldBuffer = 10.0;
constexpr double KFollowBuffer = 20.0;
constexpr double KOverTakeBuffer = 30.0;

SpeedOptimizer::SpeedOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void SpeedOptimizer::Init(const pnc::TaskConfig& config) { config_ = config; }

void SpeedOptimizer::Reset() {}

bool SpeedOptimizer::Process(ReferenceLineInfo* const reference_line_info,
                             Frame* const frame) {
  Task::Process(reference_line_info, frame);

  auto reference_speed_data = reference_line_info->speed_data();
  auto speed_data = reference_line_info->mutable_speed_data();
  auto path_data = reference_line_info->path_data();
  if (path_data.planned_path().empty()) {
    AERROR << "Empty path data";
    return false;
  }
  if (reference_speed_data.empty()) {
    AERROR << "Empty speed data";
    return false;
  }

  auto st_graph_data = reference_line_info->st_graph_data();
  std::array<double, 3> init_s = {0.0, st_graph_data.init_point().v(),
                                  st_graph_data.init_point().a()};
  double delta_t = 0.1;
  // double total_time = FLAGS_trajectory_time_length;  // 8.0
  double total_time = reference_speed_data.back().t();
  int num_of_knots = static_cast<int>(total_time / delta_t) + 1;

  PiecewiseJerkSpeedOptimizer piecewise_jerk_speed_optimizer(num_of_knots,
                                                             delta_t, init_s);
  // weight
  auto weight_config = config_.speed_optimizer_config().default_weights();
  piecewise_jerk_speed_optimizer.set_weight_dds(weight_config.dds());
  piecewise_jerk_speed_optimizer.set_weight_ddds(weight_config.ddds());
  piecewise_jerk_speed_optimizer.set_weight_a_c(weight_config.a_c());
  piecewise_jerk_speed_optimizer.set_weight_s_ref(weight_config.s_ref());
  piecewise_jerk_speed_optimizer.set_weight_ds_ref(weight_config.ds_ref());

  // s bounds
  std::vector<std::pair<double, double>> s_bounds;
  for (int i = 0; i < num_of_knots; i++) {
    double t = i * delta_t;
    double s_lower_bound = 0.0;
    double s_upper_bound = st_graph_data.path_length();
    for (const STBoundary* boundary : st_graph_data.st_boundaries()) {
      double s_lower = 0.0;
      double s_upper = 0.0;
      if (!boundary->GetUnblockSRange(t, s_upper, s_lower)) {
        continue;
      }
      switch (boundary->boundary_type()) {
        case STBoundary::BoundaryType::STOP:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KStopBuffer);
          break;
        case STBoundary::BoundaryType::YIELD:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KYieldBuffer);
          break;
        case STBoundary::BoundaryType::FOLLOW:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KFollowBuffer);
          break;
        case STBoundary::BoundaryType::OVERTAKE:
          s_lower_bound = std::fmax(s_lower_bound + KOverTakeBuffer, s_lower);
          break;
        default:
          break;
      }
      if (s_lower_bound > s_upper_bound) {
        AERROR << "s_lower_bound larger than s_upper_bound on STGraph";
        speed_data->clear();
        return false;
      }
    }
    s_bounds.emplace_back(s_lower_bound, s_upper_bound);
  }
  piecewise_jerk_speed_optimizer.set_s_bounds(s_bounds);

  // dds bounds
  piecewise_jerk_speed_optimizer.set_dds_bounds(
      FLAGS_longitudinal_acceleration_lower_bound,
      FLAGS_longitudinal_acceleration_upper_bound);

  // ddds_bounds //jerk
  piecewise_jerk_speed_optimizer.set_ddds_bounds(
      FLAGS_longitudinal_jerk_lower_bound, FLAGS_longitudinal_jerk_lower_bound);

  // stack_bounds
  //  piecewise_jerk_speed_optimizer.set_stack_bounds();

  // s_ref   // ds_ref  // kappa_ref  // start_s
  std::vector<double> s_ref(num_of_knots);
  std::vector<double> ds_ref(num_of_knots);
  std::vector<double> kappa_ref(num_of_knots);
  std::vector<double> start_s(4 * num_of_knots);
  for (int i = 0; i < num_of_knots; i++) {
    double t = i * delta_t;

    pnc::SpeedPoint speed_point;
    if (!reference_speed_data.EvaluateByTime(t, &speed_point)) {
      AERROR << "EvaluateByTime error, t = " << t;
      return false;
    }
    ds_ref[i] = speed_point.v();
    s_ref[i] = speed_point.s();
    pnc::PathPoint path_point = path_data.GetPathPointByS(speed_point.s());
    kappa_ref[i] = path_point.kappa();

    start_s[i] = speed_point.s();
    start_s[num_of_knots + i] = speed_point.v();
    start_s[2 * num_of_knots + i] = speed_point.a();
    start_s[3 * num_of_knots + i] = 0.0;
  }
  piecewise_jerk_speed_optimizer.set_s_ref(s_ref);
  piecewise_jerk_speed_optimizer.set_ds_ref(ds_ref);
  piecewise_jerk_speed_optimizer.set_kappa_ref(kappa_ref);
  piecewise_jerk_speed_optimizer.set_start_s(start_s);

  // ds_bounds
  std::vector<std::pair<double, double>> ds_bounds;
  for (int i = 0; i < num_of_knots; i++) {
    double upper_bound = FLAGS_speed_upper_bound;
    double speed_limit = st_graph_data.speed_limit().GetSpeedLimitByS(s_ref[i]);
    double ac_speed_limit;
    if (std::fabs(kappa_ref[i]) < kMathEpsilon) {
      ac_speed_limit = std::numeric_limits<double>::max();
    } else {
      ac_speed_limit = std::sqrt(
          std::fabs(FLAGS_max_centripetal_acceleration / kappa_ref[i]));
    }
    upper_bound = std::min(upper_bound, speed_limit);
    upper_bound = std::min(upper_bound, ac_speed_limit);
    ds_bounds.emplace_back(0.0, std::fmax(upper_bound, 0.0));
  }
  piecewise_jerk_speed_optimizer.set_ds_bounds(ds_bounds);

  // optimize and get speed data
  std::vector<double> opt_s;
  std::vector<double> opt_ds;
  std::vector<double> opt_dds;
  if (!piecewise_jerk_speed_optimizer.Optimize(opt_s, opt_ds, opt_dds)) {
    AERROR << "Optimize of PiecewiseJerkSpeedOptimizer ERROR";
    speed_data->clear();
    return false;
  }

  speed_data->clear();
  speed_data->AppendSpeedPoint(0.0, opt_s[0], opt_ds[0], opt_dds[0], 0.0);
  for (int i = 1; i < num_of_knots; i++) {
    if (opt_ds[i] <= 0.0) {
      break;
    }
    speed_data->AppendSpeedPoint(delta_t * i, opt_s[i], opt_ds[i], opt_dds[i],
                                 (opt_dds[i] - opt_dds[i - 1]) / delta_t);
  }

  // void SpeedProfileGenerator::FillEnoughSpeedPoints(
  //     SpeedData* const speed_data) {
  //   const SpeedPoint last_point = speed_data->back();
  //   if (last_point.t() >= FLAGS_fallback_total_time) {
  //     return;
  //   }
  //   for (double t = last_point.t() + FLAGS_fallback_time_unit;
  //        t < FLAGS_fallback_total_time; t += FLAGS_fallback_time_unit) {
  //     speed_data->AppendSpeedPoint(last_point.s(), t, 0.0, 0.0, 0.0);
  //   }
  // }

  return true;
}

}  // namespace planning
}  // namespace deepway
