/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;

void ExpectTrue(bool ok, const char* message) {
  if (!ok) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}

void ExpectNear(double actual, double expected, double tol,
                const char* message) {
  if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
    ++failures;
    std::cerr << "[FAILED] " << message << " actual=" << actual
              << " expected=" << expected << '\n';
  }
}

constexpr double kWheelBaseM = 4.0;
constexpr double kSteerRatio = 20.0;

EgoPredictedTrajectoryConfig MakeConfig() {
  EgoPredictedTrajectoryConfig config;
  config.yaw_rate_filter_time_constant_sec = 0.0;
  config.yaw_rate_steer_delta_table_enabled = true;
  config.yaw_rate_steer_bicycle_band_enabled = false;
  config.yaw_rate_steer_bicycle_abs_tol_radps = 0.05;
  config.yaw_rate_steer_validate_min_speed_mps = 1.0;
  config.yaw_rate_steer_delta_deadzone_radps = 0.03;
  config.yaw_rate_steer_delta_eps_deg = 0.5;
  config.yaw_rate_steer_delta_speed_mps = {10.0};
  config.yaw_rate_steer_delta_abs_deg = {0.0, 20.0};
  config.yaw_rate_steer_delta_max_dw_radps = {0.0, 0.10};
  config.max_filter_gap_sec = 1.0;
  return config;
}

double Run(EgoYawRateSanitizer* sanitizer,
           const EgoPredictedTrajectoryConfig& config, double t, double omega,
           double speed, bool steer_valid, double steer_rad, bool* clamped) {
  return sanitizer->Update(t, omega, speed, steer_valid, steer_rad, kWheelBaseM,
                           kSteerRatio, config, clamped);
}

void Seed(EgoYawRateSanitizer* sanitizer,
          const EgoPredictedTrajectoryConfig& config, double t, double omega,
          double steer_rad) {
  bool clamped = true;
  ExpectNear(Run(sanitizer, config, t, omega, 10.0, true, steer_rad, &clamped),
             omega, 1.0e-9, "seed should pass through");
  ExpectTrue(!clamped, "seed should not clamp");
}

void TestSteerStillSpikeClampedToDeadzone() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 1.0, 10.0, true, 0.0, &clamped);
  ExpectTrue(clamped, "steer still + omega spike should clamp");
  ExpectNear(out, 0.1 + 0.03, 1.0e-9, "spike limited to +deadzone");
}

void TestSameSignWithinBudgetPasses() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  const double steer = 20.0 * M_PI / 180.0;
  bool clamped = true;
  const double out =
      Run(&sanitizer, config, 1.1, 0.18, 10.0, true, steer, &clamped);
  ExpectTrue(!clamped, "same-sign under budget should pass");
  ExpectNear(out, 0.18, 1.0e-9, "under-budget omega passes");
}

void TestSameSignOverBudgetClamped() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  const double steer = 20.0 * M_PI / 180.0;
  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 0.1 + 0.25, 10.0, true, steer, &clamped);
  ExpectTrue(clamped, "same-sign over budget should clamp");
  ExpectNear(out, 0.1 + 0.10, 1.0e-9, "clamped to table budget");
}

void TestOppositeSignOnlyDeadzone() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  const double steer = 20.0 * M_PI / 180.0;
  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 0.1 - 0.5, 10.0, true, steer, &clamped);
  ExpectTrue(clamped, "opposite-sign jump should clamp");
  ExpectNear(out, 0.1 - 0.03, 1.0e-9, "opposite limited to -deadzone");
}

void TestLowSpeedSkipsClamp() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  bool clamped = true;
  const double out =
      Run(&sanitizer, config, 1.1, 1.5, 0.5, true, 0.0, &clamped);
  ExpectTrue(!clamped, "below min speed should skip clamp");
  ExpectNear(out, 1.5, 1.0e-9, "low speed passes raw");
}

void TestInvalidSteerUsesDeadzoneOnly() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);

  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 1.5, 10.0, false, 0.0, &clamped);
  ExpectTrue(clamped, "invalid steer still deadzone-clamps");
  ExpectNear(out, 0.1 + 0.03, 1.0e-9, "invalid steer uses deadzone");
}

void TestFirstFramePassesThrough() {
  EgoYawRateSanitizer sanitizer;
  const auto config = MakeConfig();
  bool clamped = true;
  const double out =
      Run(&sanitizer, config, 1.0, 1.0, 10.0, true, 0.0, &clamped);
  ExpectTrue(!clamped, "first frame has no history to clamp");
  ExpectNear(out, 1.0, 1.0e-9, "first frame passes raw");
}

void TestBothDisabledPassesRaw() {
  EgoYawRateSanitizer sanitizer;
  auto config = MakeConfig();
  config.yaw_rate_steer_delta_table_enabled = false;
  config.yaw_rate_steer_bicycle_band_enabled = false;
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);
  bool clamped = true;
  const double out =
      Run(&sanitizer, config, 1.1, 1.5, 10.0, true, 0.0, &clamped);
  ExpectTrue(!clamped, "both disabled should not clamp");
  ExpectNear(out, 1.5, 1.0e-9, "both disabled passes raw");
}

void TestBicycleBandClampsSpike() {
  EgoYawRateSanitizer sanitizer;
  auto config = MakeConfig();
  config.yaw_rate_steer_delta_table_enabled = false;
  config.yaw_rate_steer_bicycle_band_enabled = true;
  config.yaw_rate_steer_bicycle_abs_tol_radps = 0.05;
  // steer=0 → bike ω=0, band [-0.05, 0.05]
  Seed(&sanitizer, config, 1.0, 0.0, 0.0);
  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 1.0, 10.0, true, 0.0, &clamped);
  ExpectTrue(clamped, "bike band should clamp spike");
  ExpectNear(out, 0.05, 1.0e-9, "clamped to bike upper band");
}

void TestIntersectionEmptyFallsBackToTable() {
  EgoYawRateSanitizer sanitizer;
  auto config = MakeConfig();
  config.yaw_rate_steer_delta_table_enabled = true;
  config.yaw_rate_steer_bicycle_band_enabled = true;
  config.yaw_rate_steer_bicycle_abs_tol_radps = 0.02;
  // prev=0.1, steer still → table [0.07, 0.13]
  // steer large so bike ω far from 0.1 → empty intersection with table
  Seed(&sanitizer, config, 1.0, 0.1, 0.0);
  const double steer = 40.0 * M_PI / 180.0;  // front ≈ 2 deg, bike≈0.087
  // bike band ≈ [0.067, 0.107] actually might overlap... use bigger steer
  const double big_steer = 200.0 * M_PI / 180.0;  // front=10deg
  // ω_bike = 10 * tan(0.1745)/4 ≈ 0.440
  // band [0.42, 0.46]; table with steer still deadzone [0.07,0.13] — empty
  bool clamped = false;
  const double out =
      Run(&sanitizer, config, 1.1, 0.5, 10.0, true, big_steer, &clamped);
  // Fall back to table: clamp 0.5 into [0.07, 0.13] → 0.13
  // Wait: when steer changes, table uses budget not just deadzone!
  // Δδ huge → budget 0.10 same-sign → table [0.07, 0.20]
  // bike [0.42, 0.46] still empty with table → fallback table → clamp 0.5→0.20
  ExpectTrue(clamped, "should clamp via table fallback");
  ExpectNear(out, 0.1 + 0.10, 1.0e-6, "empty intersection uses table");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

using namespace deepway::safety_guardian;

TEST(yaw_rate_steer_sanitize_unit_test, TestSteerStillSpikeClampedToDeadzone) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestSteerStillSpikeClampedToDeadzone();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestSameSignWithinBudgetPasses) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestSameSignWithinBudgetPasses();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestSameSignOverBudgetClamped) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestSameSignOverBudgetClamped();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestOppositeSignOnlyDeadzone) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestOppositeSignOnlyDeadzone();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestLowSpeedSkipsClamp) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestLowSpeedSkipsClamp();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestInvalidSteerUsesDeadzoneOnly) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestInvalidSteerUsesDeadzoneOnly();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestFirstFramePassesThrough) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestFirstFramePassesThrough();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestBothDisabledPassesRaw) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestBothDisabledPassesRaw();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestBicycleBandClampsSpike) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestBicycleBandClampsSpike();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_steer_sanitize_unit_test, TestIntersectionEmptyFallsBackToTable) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestIntersectionEmptyFallsBackToTable();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

