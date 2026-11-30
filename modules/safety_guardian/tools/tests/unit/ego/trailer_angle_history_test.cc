/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/trailer_signal_resolver.h"

#include <cmath>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/geometry/trailer_kinematics.h"
#include "common/input/input_snapshot.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNow = 10.0;
constexpr double kTimeout = 1.0;

TrailerCollisionConfig HistoryConfig(double hitch_to_axle_m = 9.0,
                                     double rear_to_hitch_m = 0.3) {
  TrailerCollisionConfig trailer;
  trailer.enabled = true;
  trailer.angle_source = TrailerAngleSourceMode::kHistory;
  trailer.hitch_to_trailer_axle_m = hitch_to_axle_m;
  trailer.tractor_rear_axle_to_hitch_m = rear_to_hitch_m;
  return trailer;
}

EgoModel MakeEgo(double world_x, double world_y = 0.0,
                 double world_heading = 0.0, double speed_mps = 5.0,
                 bool reversing = false) {
  EgoModel ego;
  ego.has_state = true;
  ego.state.valid = true;
  ego.state.world_x = world_x;
  ego.state.world_y = world_y;
  ego.state.world_heading = world_heading;
  ego.state.loc_heading = world_heading;
  ego.state.speed_mps = speed_mps;
  ego.has_chassis = true;
  ego.chassis.valid = true;
  ego.chassis.trailer_jointed = true;
  ego.chassis.speed_mps = speed_mps;
  if (reversing) {
    ego.chassis.gear = kGearReverse;
  }
  return ego;
}

void SetDetection(InputSnapshot* input, double theta, double ts = kNow) {
  input->trailer_detection.received = true;
  input->trailer_detection.last_receive_time_sec = ts;
  input->trailer_detection_snapshot.set_valid(true);
  input->trailer_detection_snapshot.set_theta(theta);
}

TEST(TrailerAngleHistoryTest, DetectionInitializesThenPropagatesWithoutLidar) {
  const auto config = HistoryConfig();
  TrailerAngleStickyState sticky;

  // Frame 0: detection initializes kinematics immediately on frame 1.
  InputSnapshot with_det;
  SetDetection(&with_det, 0.25, kNow);
  const TrailerAngleResult first = ResolveTrailerAngle(
      with_det, MakeEgo(0.0), config, true, kNow, kTimeout, &sticky);
  EXPECT_EQ(first.source, "history");
  EXPECT_FALSE(first.history_rejected);
  EXPECT_TRUE(first.has_articulation);
  EXPECT_NEAR(first.articulation_rad, 0.25, 1.0e-9);

  // Subsequent frames without lidar: propagates along straight motion and
  // decays smoothly toward 0 without ever re-seeding.
  InputSnapshot no_det;
  TrailerAngleResult cur = first;
  for (int i = 1; i <= 10; ++i) {
    const double t = kNow + 0.2 * i;
    cur = ResolveTrailerAngle(no_det, MakeEgo(1.0 * i), config, true, t,
                              kTimeout, &sticky);
    EXPECT_EQ(cur.source, "history");
    EXPECT_FALSE(cur.history_rejected);
  }
  EXPECT_GT(cur.articulation_rad, 0.01);
  EXPECT_LT(cur.articulation_rad, 0.15);
}

TEST(TrailerAngleHistoryTest, TurnMatchesExactKinematicsWithoutTimeMismatch) {
  // Reproduces the controlled turn counterexample: L = 4.65 m, R = 10 m,
  // arc = 9.3 m, starting straight (0 rad). Incremental propagation must match
  // direct integration from start heading without double-counting the turn.
  constexpr double kL = 4.65;
  constexpr double kHitch = 0.0;
  constexpr double kRadius = 10.0;
  constexpr double kArc = 9.3;
  constexpr int kSteps = 93;  // 0.1 m per step
  const auto config = HistoryConfig(kL, kHitch);

  TrailerAngleStickyState sticky;
  double expected_heading = 0.0;
  geometry::Point2D prev_hitch{0.0, 0.0};

  // Frame 0: straight detection (0 rad) initializes kinematics at start.
  InputSnapshot det;
  SetDetection(&det, 0.0, kNow);
  TrailerAngleResult res = ResolveTrailerAngle(
      det, MakeEgo(0.0, 0.0, 0.0, 5.0), config, true, kNow, kTimeout, &sticky);
  ASSERT_EQ(res.source, "history");
  EXPECT_NEAR(res.articulation_rad, 0.0, 1.0e-9);

  for (int i = 1; i <= kSteps; ++i) {
    const double s = kArc * static_cast<double>(i) / kSteps;
    const double ang = s / kRadius;
    const double x = kRadius * std::sin(ang);
    const double y = kRadius * (1.0 - std::cos(ang));
    const double t = kNow + 0.02 * i;
    const geometry::Point2D curr_hitch =
        geometry::HitchFromTractorRearAxle(x, y, ang, kHitch);
    geometry::IntegrateTrailerHeading(prev_hitch, curr_hitch, kL,
                                      &expected_heading);
    prev_hitch = curr_hitch;
    const double expected_art =
        geometry::NormalizeAngle(expected_heading - ang);

    // Even with accurate same-frame lidar present on every step, incremental
    // kinematics does not re-seed the start and matches ground truth exactly.
    SetDetection(&det, expected_art, t);
    res = ResolveTrailerAngle(det, MakeEgo(x, y, ang, 5.0), config, true, t,
                              kTimeout, &sticky);
    ASSERT_EQ(res.source, "history");
  }

  const double final_ang = kArc / kRadius;
  const double expected_final_art =
      geometry::NormalizeAngle(expected_heading - final_ang);
  EXPECT_NEAR(res.articulation_rad, expected_final_art, 1.0e-6);
}

TEST(TrailerAngleHistoryTest, ColdStartWithoutDetectionTreatsAsNoTrailerUntil2L) {
  const auto config = HistoryConfig(9.0, 0.3);  // 2L = 18.0 m
  InputSnapshot no_det;
  TrailerAngleStickyState sticky;

  // First 17 m of forward motion: neither kinematics nor detection is valid,
  // so source is "none" and downstream treats ego as having no trailer.
  for (int i = 0; i <= 17; ++i) {
    const double t = kNow + 0.2 * i;
    const TrailerAngleResult res = ResolveTrailerAngle(
        no_det, MakeEgo(1.0 * i), config, true, t, kTimeout, &sticky);
    EXPECT_EQ(res.source, "none");
    EXPECT_TRUE(res.history_rejected);
    EXPECT_FALSE(res.has_articulation);
    EXPECT_FALSE(res.has_heading);
  }

  // At 18 m (>= 2L): unknown initial angle has decayed; kinematics converges.
  const TrailerAngleResult converged = ResolveTrailerAngle(
      no_det, MakeEgo(18.0), config, true, kNow + 3.6, kTimeout, &sticky);
  EXPECT_EQ(converged.source, "history");
  EXPECT_FALSE(converged.history_rejected);
  EXPECT_TRUE(converged.has_articulation);
  EXPECT_NEAR(converged.articulation_rad, 0.0, 1.0e-9);
}

TEST(TrailerAngleHistoryTest, ReversingResetsAndFallsBackToDetectionOrNone) {
  const auto config = HistoryConfig();
  TrailerAngleStickyState sticky;

  // Initialize forward with detection.
  InputSnapshot det;
  SetDetection(&det, 0.20, kNow);
  const TrailerAngleResult init = ResolveTrailerAngle(
      det, MakeEgo(0.0), config, true, kNow, kTimeout, &sticky);
  ASSERT_EQ(init.source, "history");

  // Reversing with valid detection: kinematics rejected, detection_fallback.
  SetDetection(&det, 0.22, kNow + 0.2);
  const TrailerAngleResult rev_det = ResolveTrailerAngle(
      det, MakeEgo(-0.5, 0.0, 0.0, 1.0, /*reversing=*/true), config, true,
      kNow + 0.2, kTimeout, &sticky);
  EXPECT_TRUE(rev_det.history_rejected);
  EXPECT_EQ(rev_det.source, "detection_fallback");
  EXPECT_NEAR(rev_det.articulation_rad, 0.22, 1.0e-9);

  // Reversing without detection: returns "none" (no trailer), no sticky leak.
  InputSnapshot no_det;
  const TrailerAngleResult rev_none = ResolveTrailerAngle(
      no_det, MakeEgo(-1.0, 0.0, 0.0, 1.0, /*reversing=*/true), config, true,
      kNow + 0.4, kTimeout, &sticky);
  EXPECT_TRUE(rev_none.history_rejected);
  EXPECT_EQ(rev_none.source, "none");
  EXPECT_FALSE(rev_none.has_articulation);
  EXPECT_FALSE(rev_none.has_heading);
  EXPECT_FALSE(sticky.valid);
}

TEST(TrailerAngleHistoryTest, StandstillPersistsWhileJumpAndTimeoutReset) {
  const auto config = HistoryConfig();
  TrailerAngleStickyState sticky;

  InputSnapshot det;
  SetDetection(&det, 0.15, kNow);
  ASSERT_EQ(ResolveTrailerAngle(det, MakeEgo(0.0), config, true, kNow,
                                kTimeout, &sticky)
                .source,
            "history");

  // Standing still for 5 s in 0.2 s ticks: timestamp refreshes, stays valid.
  InputSnapshot no_det;
  for (int i = 1; i <= 25; ++i) {
    const double t = kNow + 0.2 * i;
    const TrailerAngleResult still = ResolveTrailerAngle(
        no_det, MakeEgo(0.0, 0.0, 0.0, 0.0), config, true, t, kTimeout,
        &sticky);
    EXPECT_EQ(still.source, "history");
    EXPECT_NEAR(still.articulation_rad, 0.15, 1.0e-9);
  }

  // Sudden 50 m localization jump without detection resets kinematics -> none.
  const TrailerAngleResult jumped = ResolveTrailerAngle(
      no_det, MakeEgo(50.0, 0.0, 0.0, 5.0), config, true, kNow + 5.2, kTimeout,
      &sticky);
  EXPECT_TRUE(jumped.history_rejected);
  EXPECT_EQ(jumped.source, "none");

  // Re-initialize with detection, then exceed timeout (> 1.0 s) without det.
  SetDetection(&det, 0.10, kNow + 5.4);
  ASSERT_EQ(ResolveTrailerAngle(det, MakeEgo(50.0), config, true, kNow + 5.4,
                                kTimeout, &sticky)
                .source,
            "history");
  const TrailerAngleResult timed_out = ResolveTrailerAngle(
      no_det, MakeEgo(51.0), config, true, kNow + 7.0, kTimeout, &sticky);
  EXPECT_TRUE(timed_out.history_rejected);
  EXPECT_EQ(timed_out.source, "none");
}

TEST(TrailerAngleHistoryTest, ResolveInitialTrailerHeadingReturnsFalseOnNone) {
  EgoModel ego = MakeEgo(0.0);
  ego.has_trailer_articulation = false;
  ego.has_trailer_heading = false;
  double heading = 1.23;
  EXPECT_FALSE(geometry::ResolveInitialTrailerHeading(ego, 0.0, &heading));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
