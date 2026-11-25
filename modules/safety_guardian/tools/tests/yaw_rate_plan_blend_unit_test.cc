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

