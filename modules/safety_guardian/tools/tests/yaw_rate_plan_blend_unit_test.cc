/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// CMake GLOB target yaw_rate_plan_blend_unit_test.
// Covers yaw_rate_kappa_blend_enable + hold_sec + max_weight soft blend.

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/types/trajectory_point.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

EgoModel MakeEgo(double speed_mps) {
  EgoModel ego;
  ego.has_state = true;
  ego.state.valid = true;
  ego.state.loc_x = 0.0;
  ego.state.loc_y = 0.0;
  ego.state.loc_heading = 0.0;
  ego.state.speed_mps = speed_mps;
  ego.has_chassis = true;
  ego.chassis.valid = true;
  ego.chassis.speed_mps = speed_mps;
  return ego;
}

EgoLongitudinalMotionEstimate MakeMotion(double speed_mps) {
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = speed_mps;
  motion.acceleration_mps2 = 0.0;
  return motion;
}

SafetyGuardianConfig MakeBaseConfig() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 2.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.0;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 1.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 1.0;
  config.ego_predicted_trajectory.acceleration_deadband_mps2 = 0.0;
  return config;
}

void TestEnableOffConstantOmega() {
  SafetyGuardianConfig config = MakeBaseConfig();
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.05;
  }
  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = false;
  options.blend_kappa_path = &curve;
  int effective = -1;
  options.effective_rollout_mode = &effective;
  EgoPredictedTrajectory traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
      &traj);
  ExpectTrue(effective == 0, "enable off → effective 0");
  ExpectTrue(!traj.trajectory_samples.empty(), "enable off samples");
  if (!traj.trajectory_samples.empty()) {
    const double t = traj.trajectory_samples.back().relative_time;
    ExpectTrue(std::fabs(traj.trajectory_samples.back().theta - omega0 * t) <
                   1.0e-3,
               "enable off holds constant ω0");
  }
}

void TestKappaBlendCurveExitAndEntry() {
  SafetyGuardianConfig config = MakeBaseConfig();
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  std::vector<WorldModelTrajectoryPoint> straight(3);
  for (int i = 0; i < 3; ++i) {
    straight[i].s = static_cast<double>(i) * 10.0;
    straight[i].x = straight[i].s;
    straight[i].kappa = 0.0;
  }
  VehicleMotionYawRateOptions exit_options;
  exit_options.kappa_blend_enable = true;
  exit_options.blend_kappa_path = &straight;
  int exit_effective = -1;
  exit_options.effective_rollout_mode = &exit_effective;
  EgoPredictedTrajectory exit_traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, exit_options,
      &exit_traj);

  VehicleMotionYawRateOptions constant_options;
  constant_options.kappa_blend_enable = false;
  EgoPredictedTrajectory constant_traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false,
      constant_options, &constant_traj);
  ExpectTrue(exit_effective == 1, "κ blend effective with path");
  ExpectTrue(!exit_traj.trajectory_samples.empty() &&
                 !constant_traj.trajectory_samples.empty(),
             "κ blend exit samples");
  if (!exit_traj.trajectory_samples.empty() &&
      !constant_traj.trajectory_samples.empty()) {
    ExpectTrue(std::fabs(exit_traj.trajectory_samples.back().theta) <
                   std::fabs(constant_traj.trajectory_samples.back().theta),
               "curve-exit blend heading smaller than constant ω");
  }

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.05;
  }
  VehicleMotionYawRateOptions entry_options;
  entry_options.kappa_blend_enable = true;
  entry_options.blend_kappa_path = &curve;
  int entry_effective = -1;
  entry_options.effective_rollout_mode = &entry_effective;
  EgoPredictedTrajectory entry_traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, 0.0, true, false, entry_options,
      &entry_traj);
  ExpectTrue(entry_effective == 1, "curve-entry effective 1");
  if (!entry_traj.trajectory_samples.empty()) {
    ExpectTrue(std::fabs(entry_traj.trajectory_samples.back().theta) > 0.05,
               "curve-entry blend grows heading vs zero ω0");
  }
}

void TestEnableOnWithoutKappaFallsBackToOmega0() {
  SafetyGuardianConfig config = MakeBaseConfig();
  EgoModel ego = MakeEgo(6.0);
  ego.chassis.steer_angle_valid = true;
  ego.chassis.steer_angle_rad = 2.0;
  ego.chassis.steer_angle_speed_valid = true;
  ego.chassis.steer_angle_speed_radps = -0.5;
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = true;
  options.blend_kappa_path = nullptr;
  int effective = -1;
  options.effective_rollout_mode = &effective;
  EgoPredictedTrajectory traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
      &traj);
  ExpectTrue(effective == 0, "no κ path → effective 0 (no steer-rate mode)");
  if (!traj.trajectory_samples.empty()) {
    const double t = traj.trajectory_samples.back().relative_time;
    ExpectTrue(std::fabs(traj.trajectory_samples.back().theta - omega0 * t) <
                   1.0e-3,
               "no κ path holds constant ω0 despite steer rate");
  }
}

void TestBuildKappaPathFromCenterlineXy() {
  std::vector<WorldModelTrajectoryPoint> history_xy;
  for (int i = 0; i < 8; ++i) {
    WorldModelTrajectoryPoint point;
    const double s = static_cast<double>(i) * 5.0;
    point.x = 20.0 * std::sin(s / 20.0);
    point.y = 20.0 * (1.0 - std::cos(s / 20.0));
    point.theta = s / 20.0;
    history_xy.push_back(point);
  }
  const auto kappa_path = BuildKappaPathFromXyPoints(history_xy);
  ExpectTrue(kappa_path.size() >= 2U, "centerline kappa path built");

  SafetyGuardianConfig config = MakeBaseConfig();
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = true;
  options.blend_kappa_path = &kappa_path;
  int effective = -1;
  options.effective_rollout_mode = &effective;
  EgoPredictedTrajectory blended;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, 0.0, true, false, options,
      &blended);
  ExpectTrue(effective == 1, "centerline κ → effective 1");
  ExpectTrue(!blended.trajectory_samples.empty(), "centerline blend samples");
  if (!blended.trajectory_samples.empty()) {
    ExpectTrue(std::fabs(blended.trajectory_samples.back().theta) > 0.05,
               "centerline blend grows heading from zero ω0");
  }
}


void TestHoldFreezesOmega0() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 1.0;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.35;
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.05;
  }

  VehicleMotionYawRateOptions blend_options;
  blend_options.kappa_blend_enable = true;
  blend_options.blend_kappa_path = &curve;
  EgoPredictedTrajectory blended;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, blend_options,
      &blended);

  VehicleMotionYawRateOptions constant_options;
  constant_options.kappa_blend_enable = false;
  EgoPredictedTrajectory constant;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false,
      constant_options, &constant);

  ExpectTrue(!blended.trajectory_samples.empty() &&
                 !constant.trajectory_samples.empty(),
             "hold freeze samples");
  for (std::size_t i = 0; i < blended.trajectory_samples.size() &&
                          i < constant.trajectory_samples.size();
       ++i) {
    const double t = blended.trajectory_samples[i].relative_time;
    if (t > 1.0 + 1.0e-6) {
      break;
    }
    ExpectTrue(std::fabs(blended.trajectory_samples[i].theta -
                         constant.trajectory_samples[i].theta) < 1.0e-3,
               "t<=hold matches constant ω0 heading");
  }
}

void TestMaxWeightZeroIsConstantOmega() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.0;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.0;
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.05;
  }
  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = true;
  options.blend_kappa_path = &curve;
  int effective = -1;
  options.effective_rollout_mode = &effective;
  EgoPredictedTrajectory blended;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
      &blended);
  ExpectTrue(effective == 1, "w_max=0 still effective mode 1");
  if (!blended.trajectory_samples.empty()) {
    const double t = blended.trajectory_samples.back().relative_time;
    ExpectTrue(std::fabs(blended.trajectory_samples.back().theta - omega0 * t) <
                   1.0e-3,
               "w_max=0 holds constant ω0 for full horizon");
  }
}

void TestSituationalCurveScheduleByAbsOmega() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.4;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.60;
  config.ego_predicted_trajectory.yaw_rate_curve_enter_radps = 0.06;
  config.ego_predicted_trajectory.yaw_rate_curve_full_radps = 0.15;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec_curve = 0.2;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec_curve = 0.4;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight_curve = 0.90;

  // κ→0 path: residual far-end ω ≈ (1-w_max)*ω0; higher w_max → less overshoot.
  std::vector<WorldModelTrajectoryPoint> straight_kappa(3);
  for (int i = 0; i < 3; ++i) {
    straight_kappa[i].s = static_cast<double>(i) * 20.0;
    straight_kappa[i].x = straight_kappa[i].s;
    straight_kappa[i].kappa = 0.0;
  }

  auto build = [&](double omega0, double* curve_u, double* hold_eff,
                   double* blend_eff, double* w_max_eff) {
    EgoModel ego = MakeEgo(10.0);
    const auto motion = MakeMotion(10.0);
    VehicleMotionYawRateOptions options;
    options.kappa_blend_enable = true;
    options.blend_kappa_path = &straight_kappa;
    options.effective_curve_u = curve_u;
    options.effective_hold_sec = hold_eff;
    options.effective_blend_time_sec = blend_eff;
    options.effective_max_weight = w_max_eff;
    EgoPredictedTrajectory traj;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj);
    return traj;
  };

  double curve_u = -1.0;
  double hold_eff = -1.0;
  double blend_eff = -1.0;
  double w_max_eff = -1.0;
  EgoPredictedTrajectory straight_sched =
      build(0.02, &curve_u, &hold_eff, &blend_eff, &w_max_eff);
  ExpectTrue(curve_u < 1.0e-6, "ω0 below enter → curve_u≈0");
  ExpectTrue(std::fabs(hold_eff - 0.4) < 1.0e-9, "straight hold effective");
  ExpectTrue(std::fabs(w_max_eff - 0.60) < 1.0e-9, "straight w_max effective");

  curve_u = -1.0;
  hold_eff = -1.0;
  blend_eff = -1.0;
  w_max_eff = -1.0;
  EgoPredictedTrajectory curve_sched =
      build(0.20, &curve_u, &hold_eff, &blend_eff, &w_max_eff);
  ExpectTrue(std::fabs(curve_u - 1.0) < 1.0e-9, "ω0 above full → curve_u=1");
  ExpectTrue(std::fabs(hold_eff - 0.2) < 1.0e-9, "curve hold effective");
  ExpectTrue(std::fabs(blend_eff - 0.4) < 1.0e-9, "curve blend effective");
  ExpectTrue(std::fabs(w_max_eff - 0.90) < 1.0e-9, "curve w_max effective");

  ExpectTrue(!straight_sched.trajectory_samples.empty() &&
                 !curve_sched.trajectory_samples.empty(),
             "situational samples");
  if (!straight_sched.trajectory_samples.empty() &&
      !curve_sched.trajectory_samples.empty()) {
    const double theta_low_omega =
        std::fabs(straight_sched.trajectory_samples.back().theta);
    // Force same high ω0 but disable situational (enter=0) for baseline.
    config.ego_predicted_trajectory.yaw_rate_curve_enter_radps = 0.0;
    config.ego_predicted_trajectory.yaw_rate_curve_full_radps = 0.0;
    double unused_u = 0.0;
    double unused_h = 0.0;
    double unused_b = 0.0;
    double unused_w = 0.0;
    EgoPredictedTrajectory no_situational =
        build(0.20, &unused_u, &unused_h, &unused_b, &unused_w);
    ExpectTrue(!no_situational.trajectory_samples.empty(),
               "no-situational samples");
    if (!no_situational.trajectory_samples.empty()) {
      const double theta_curve =
          std::fabs(curve_sched.trajectory_samples.back().theta);
      const double theta_no_sit =
          std::fabs(no_situational.trajectory_samples.back().theta);
      ExpectTrue(theta_curve + 1.0e-3 < theta_no_sit,
                 "curve schedule reduces κ=0 overshoot vs straight schedule");
      ExpectTrue(theta_low_omega > 0.0, "low-ω0 still integrates");
    }
  }
}

void TestKappaPathFilterReducesFarTipJitter() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.2;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.4;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.90;
  config.ego_predicted_trajectory.yaw_rate_kappa_path_filter_time_constant_sec =
      0.5;
  config.ego_predicted_trajectory.yaw_rate_kappa_path_sample_ds_m = 1.0;
  config.ego_predicted_trajectory.max_filter_gap_sec = 2.0;

  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.18;

  auto make_kappa = [](double kappa_far) {
    std::vector<WorldModelTrajectoryPoint> path(5);
    for (int i = 0; i < 5; ++i) {
      path[i].s = static_cast<double>(i) * 8.0;
      path[i].x = path[i].s;
      path[i].y = 0.0;
      // Ramp kappa toward far value so tip is sensitive to far κ.
      path[i].kappa = kappa_far * (static_cast<double>(i) / 4.0);
    }
    return path;
  };

  EgoKappaPathFilter filter;
  double raw_jump = 0.0;
  double filtered_jump = 0.0;
  {
    const auto k_a = make_kappa(-0.02);
    const auto k_b = make_kappa(-0.05);
    VehicleMotionYawRateOptions options;
    options.kappa_blend_enable = true;
    options.blend_kappa_path = &k_a;
    EgoPredictedTrajectory traj_a;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj_a);
    options.blend_kappa_path = &k_b;
    EgoPredictedTrajectory traj_b;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj_b);
    ExpectTrue(!traj_a.trajectory_samples.empty() &&
                   !traj_b.trajectory_samples.empty(),
               "raw kappa jitter samples");
    if (!traj_a.trajectory_samples.empty() &&
        !traj_b.trajectory_samples.empty()) {
      raw_jump = std::fabs(traj_b.trajectory_samples.back().y -
                           traj_a.trajectory_samples.back().y);
    }
  }
  {
    const auto k_a = make_kappa(-0.02);
    const auto k_b = make_kappa(-0.05);
    const auto f_a =
        filter.Update(k_a, 100.0, 40.0, config.ego_predicted_trajectory);
    const auto f_b =
        filter.Update(k_b, 100.1, 40.0, config.ego_predicted_trajectory);
    VehicleMotionYawRateOptions options;
    options.kappa_blend_enable = true;
    options.blend_kappa_path = &f_a;
    EgoPredictedTrajectory traj_a;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj_a);
    options.blend_kappa_path = &f_b;
    EgoPredictedTrajectory traj_b;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj_b);
    ExpectTrue(!traj_a.trajectory_samples.empty() &&
                   !traj_b.trajectory_samples.empty(),
               "filtered kappa jitter samples");
    if (!traj_a.trajectory_samples.empty() &&
        !traj_b.trajectory_samples.empty()) {
      filtered_jump = std::fabs(traj_b.trajectory_samples.back().y -
                                traj_a.trajectory_samples.back().y);
    }
  }
  ExpectTrue(raw_jump > 1.0e-3, "raw far tip actually moves when κ jumps");
  ExpectTrue(filtered_jump + 1.0e-4 < raw_jump * 0.75,
             "κ path EMA reduces far-tip frame jump vs raw κ");
}

void TestCurveUTemporalFilterLimitsStep() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.yaw_rate_curve_enter_radps = 0.06;
  config.ego_predicted_trajectory.yaw_rate_curve_full_radps = 0.15;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.4;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.60;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec_curve = 0.3;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec_curve = 0.4;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight_curve = 0.85;
  config.ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec =
      0.0;
  config.ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec_down =
      0.0;
  config.ego_predicted_trajectory.yaw_rate_curve_u_max_step = 0.08;
  config.ego_predicted_trajectory.yaw_rate_curve_u_max_step_down = 0.25;
  config.ego_predicted_trajectory.max_filter_gap_sec = 2.0;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.0;
  }

  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  bool has_u = false;
  double filtered_u = 0.0;
  double u_low = -1.0;
  double u_high = -1.0;
  double u_down = -1.0;
  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = true;
  options.blend_kappa_path = &curve;
  options.has_filtered_curve_u = &has_u;
  options.filtered_curve_u = &filtered_u;
  options.effective_curve_u = &u_low;
  options.curve_u_filter_dt_sec = 0.1;
  EgoPredictedTrajectory traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, 0.02, true, false, options, &traj);
  ExpectTrue(has_u, "curve_u filter initialized");
  ExpectTrue(u_low < 1.0e-6, "low ω0 → curve_u≈0");

  options.effective_curve_u = &u_high;
  options.curve_u_filter_dt_sec = 0.1;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, 0.20, true, false, options, &traj);
  ExpectTrue(u_high > 0.0 && u_high <= 0.08 + 1.0e-9,
             "max_step_up caps curve_u rise to 0.08/frame");

  // Force filtered state to full curve, then drop ω → asymmetric down step.
  filtered_u = 1.0;
  has_u = true;
  options.effective_curve_u = &u_down;
  options.curve_u_filter_dt_sec = 0.1;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, 0.02, true, false, options, &traj);
  ExpectTrue(u_down < 1.0 - 1.0e-6, "exit reduces curve_u");
  ExpectTrue(u_down >= 1.0 - 0.25 - 1.0e-9 && u_down <= 1.0 - 0.25 + 1.0e-9,
             "max_step_down allows 0.25 drop per frame");
  // Asymmetry is on the per-frame step, not the value: the capped rise is
  // u_high (<= max_step_up), the drop is 1.0 - u_down (= max_step_down).
  ExpectTrue((1.0 - u_down) > u_high,
             "exit step larger than enter step (asymmetric)");
}

void TestScheduleOmegaDecouplesCurveUFromRolloutOmega() {
  // Integration ω stays high (rollout lag), schedule ω already below enter →
  // curve_u must fall even though Build(... filtered_yaw_rate) is still high.
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.yaw_rate_curve_enter_radps = 0.06;
  config.ego_predicted_trajectory.yaw_rate_curve_full_radps = 0.15;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 0.4;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = 0.60;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec_curve = 0.3;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec_curve = 0.4;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight_curve = 0.85;
  config.ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec =
      0.0;
  config.ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec_down =
      0.0;
  config.ego_predicted_trajectory.yaw_rate_curve_u_max_step = 0.08;
  config.ego_predicted_trajectory.yaw_rate_curve_u_max_step_down = 0.25;
  config.ego_predicted_trajectory.max_filter_gap_sec = 2.0;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.0;
  }

  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  bool has_u = true;
  double filtered_u = 1.0;
  double u_eff = -1.0;
  double w_max_eff = -1.0;
  VehicleMotionYawRateOptions options;
  options.kappa_blend_enable = true;
  options.blend_kappa_path = &curve;
  options.has_filtered_curve_u = &has_u;
  options.filtered_curve_u = &filtered_u;
  options.effective_curve_u = &u_eff;
  options.effective_max_weight = &w_max_eff;
  options.curve_u_filter_dt_sec = 0.1;
  options.schedule_yaw_rate_radps = 0.02;  // primary EMA already straight
  EgoPredictedTrajectory traj;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0,
      /*rollout omega*/ 0.18, true, false, options, &traj);
  ExpectTrue(u_eff <= 0.75 + 1.0e-9,
             "schedule ω below enter drops curve_u despite high rollout ω");
  ExpectTrue(w_max_eff < 0.85 - 1.0e-3,
             "effective w_max leaves curve-side when schedule exits");
}

void TestMaxWeightSoftensVersusFullFollow() {
  SafetyGuardianConfig config = MakeBaseConfig();
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  config.ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec = 1.0;
  config.ego_predicted_trajectory.yaw_rate_blend_time_sec = 0.8;
  EgoModel ego = MakeEgo(6.0);
  const auto motion = MakeMotion(6.0);
  const double omega0 = 0.12;

  std::vector<WorldModelTrajectoryPoint> curve(3);
  for (int i = 0; i < 3; ++i) {
    curve[i].s = static_cast<double>(i) * 10.0;
    curve[i].x = curve[i].s;
    curve[i].kappa = 0.05;
  }

  auto build_with_wmax = [&](double w_max) {
    config.ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight = w_max;
    VehicleMotionYawRateOptions options;
    options.kappa_blend_enable = true;
    options.blend_kappa_path = &curve;
    EgoPredictedTrajectory traj;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
        config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false, options,
        &traj);
    return traj;
  };

  EgoPredictedTrajectory soft = build_with_wmax(0.35);
  EgoPredictedTrajectory full = build_with_wmax(1.0);

  VehicleMotionYawRateOptions constant_options;
  constant_options.kappa_blend_enable = false;
  EgoPredictedTrajectory constant;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, 5.0, 20.0, omega0, true, false,
      constant_options, &constant);

  ExpectTrue(!soft.trajectory_samples.empty() &&
                 !full.trajectory_samples.empty() &&
                 !constant.trajectory_samples.empty(),
             "soft vs full samples");
  if (!soft.trajectory_samples.empty() && !full.trajectory_samples.empty() &&
      !constant.trajectory_samples.empty()) {
    const double theta_soft = soft.trajectory_samples.back().theta;
    const double theta_full = full.trajectory_samples.back().theta;
    const double theta_const = constant.trajectory_samples.back().theta;
    // κ target (0.05*6=0.3) > ω0 (0.12) → full pulls heading up more than soft.
    ExpectTrue(theta_full > theta_soft + 1.0e-3,
               "w_max=1 pulls farther toward κ than w_max=0.35");
    ExpectTrue(theta_soft > theta_const + 1.0e-3,
               "w_max=0.35 still moves off constant ω0 by end");
    ExpectTrue(theta_soft < theta_full - 1.0e-3 &&
                   theta_soft > theta_const + 1.0e-3,
               "w_max=0.35 end heading between const ω0 and full κ follow");
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

using namespace deepway::safety_guardian;

TEST(yaw_rate_plan_blend_unit_test, TestEnableOffConstantOmega) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestEnableOffConstantOmega();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestKappaBlendCurveExitAndEntry) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestKappaBlendCurveExitAndEntry();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestEnableOnWithoutKappaFallsBackToOmega0) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestEnableOnWithoutKappaFallsBackToOmega0();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestBuildKappaPathFromCenterlineXy) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestBuildKappaPathFromCenterlineXy();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestHoldFreezesOmega0) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestHoldFreezesOmega0();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestMaxWeightZeroIsConstantOmega) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestMaxWeightZeroIsConstantOmega();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestMaxWeightSoftensVersusFullFollow) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestMaxWeightSoftensVersusFullFollow();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestSituationalCurveScheduleByAbsOmega) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestSituationalCurveScheduleByAbsOmega();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestKappaPathFilterReducesFarTipJitter) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestKappaPathFilterReducesFarTipJitter();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test, TestCurveUTemporalFilterLimitsStep) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestCurveUTemporalFilterLimitsStep();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_plan_blend_unit_test,
     TestScheduleOmegaDecouplesCurveUFromRolloutOmega) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestScheduleOmegaDecouplesCurveUFromRolloutOmega();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

