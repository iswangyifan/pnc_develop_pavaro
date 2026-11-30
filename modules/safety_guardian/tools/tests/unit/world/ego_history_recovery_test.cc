/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/history_trajectory_tracker.h"

#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

HistoryRecoveryOptions Enabled(bool reversing = false) {
  HistoryRecoveryOptions options;
  options.enabled = true;
  options.ego_reversing = reversing;
  return options;
}

// Ego-style call: reference pose is the current pose, first-segment ref off.
void Feed(HistoryTrajectoryTracker* tracker, double timestamp_sec, double x,
          double y, double speed_mps, const HistoryRecoveryOptions& recovery) {
  tracker->Update(timestamp_sec, x, y, 0.0, speed_mps, 0.0, x, y, 0.0, 30.0,
                  speed_mps, /*judge_first_segment_in_ref_frame=*/false, 0.2,
                  recovery);
}

// Forward run along +x at 1 m per 0.2 s, ending at x = 10 (ts = 2.0).
void BuildForwardRun(HistoryTrajectoryTracker* tracker,
                     const HistoryRecoveryOptions& recovery) {
  for (int i = 0; i <= 10; ++i) {
    Feed(tracker, 0.2 * i, static_cast<double>(i), 0.0, 5.0, recovery);
  }
}

TEST(EgoHistoryRecoveryTest, FrozenEndWithoutRecoveryStaysStuck) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, HistoryRecoveryOptions());
  ASSERT_EQ(tracker.points().size(), 11U);

  // Forward-moving samples that sit behind the buffer end: move-back forever.
  for (int i = 0; i < 20; ++i) {
    Feed(&tracker, 2.2 + 0.2 * i, 9.5, 0.0, 5.0, HistoryRecoveryOptions());
  }
  EXPECT_EQ(tracker.points().size(), 11U);
  WorldModelHistoryTrajectory trajectory;
  tracker.FillTrajectory(&trajectory);
  EXPECT_EQ(trajectory.recovery_reset_count, 0U);
}

TEST(EgoHistoryRecoveryTest, FiveRejectsWhileMovingReseedBuffer) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());
  ASSERT_EQ(tracker.points().size(), 11U);

  // Four rejects are tolerated; the fifth drops the frozen buffer.
  for (int i = 0; i < 4; ++i) {
    Feed(&tracker, 2.2 + 0.2 * i, 9.5, 0.0, 5.0, Enabled());
  }
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);

  Feed(&tracker, 3.0, 9.5, 0.0, 5.0, Enabled());
  ASSERT_EQ(tracker.points().size(), 1U);
  EXPECT_DOUBLE_EQ(tracker.points().front().x, 9.5);
  EXPECT_DOUBLE_EQ(tracker.points().front().s, 0.0);
  EXPECT_EQ(tracker.recovery_reset_count(), 1U);
}

TEST(EgoHistoryRecoveryTest, StandingStillRejectsAreNotCounted) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());
  for (int i = 0; i < 20; ++i) {
    Feed(&tracker, 2.2 + 0.2 * i, 9.5, 0.0, 0.0, Enabled());
  }
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);
}

TEST(EgoHistoryRecoveryTest, AcceptedSampleResetsRejectCounter) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());
  for (int i = 0; i < 4; ++i) {
    Feed(&tracker, 2.2 + 0.2 * i, 9.5, 0.0, 5.0, Enabled());
  }
  // A normal forward sample clears the streak.
  Feed(&tracker, 3.0, 11.0, 0.0, 5.0, Enabled());
  for (int i = 0; i < 4; ++i) {
    Feed(&tracker, 3.2 + 0.2 * i, 10.5, 0.0, 5.0, Enabled());
  }
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);
  EXPECT_EQ(tracker.points().size(), 12U);
}

TEST(EgoHistoryRecoveryTest, ReversingClearsAndKeepsNoHistory) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());
  Feed(&tracker, 2.2, 10.2, 0.0, 1.0, Enabled(/*reversing=*/true));
  EXPECT_TRUE(tracker.points().empty());
  EXPECT_EQ(tracker.recovery_reset_count(), 1U);

  // Still reversing: nothing to drop, so the counter does not grow.
  Feed(&tracker, 2.4, 10.4, 0.0, 1.0, Enabled(/*reversing=*/true));
  EXPECT_TRUE(tracker.points().empty());
  EXPECT_EQ(tracker.recovery_reset_count(), 1U);

  // Forward again: history starts fresh from the first accepted sample.
  Feed(&tracker, 2.6, 10.6, 0.0, 1.0, Enabled());
  ASSERT_EQ(tracker.points().size(), 1U);
}

TEST(EgoHistoryRecoveryTest, FiveClockRollbacksBeyondToleranceReseed) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());  // last ts = 2.0

  // Within 1 s of the last sample: ignored even across many frames.
  for (int i = 0; i < 10; ++i) {
    Feed(&tracker, 1.5, 11.0, 0.0, 5.0, Enabled());
  }
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);
  EXPECT_DOUBLE_EQ(tracker.points().back().timestamp, 2.0);

  // Up to 4 out-of-order samples beyond 1 s rollback are tolerated.
  for (int i = 0; i < 4; ++i) {
    Feed(&tracker, 0.5, 11.0, 0.0, 5.0, Enabled());
  }
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);

  // Fifth consecutive rollback > 1 s drops the frozen buffer and reseeds.
  Feed(&tracker, 0.5, 11.0, 0.0, 5.0, Enabled());
  ASSERT_EQ(tracker.points().size(), 1U);
  EXPECT_DOUBLE_EQ(tracker.points().front().timestamp, 0.5);
  EXPECT_DOUBLE_EQ(tracker.points().front().x, 11.0);
  EXPECT_DOUBLE_EQ(tracker.points().front().s, 0.0);
  EXPECT_EQ(tracker.recovery_reset_count(), 1U);
}

TEST(EgoHistoryRecoveryTest, ClockRollbackIgnoredWithoutRecovery) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, HistoryRecoveryOptions());
  Feed(&tracker, 0.5, 11.0, 0.0, 5.0, HistoryRecoveryOptions());
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_DOUBLE_EQ(tracker.points().back().timestamp, 2.0);
}

TEST(EgoHistoryRecoveryTest, DuplicateTimestampIsIgnored) {
  HistoryTrajectoryTracker tracker;
  BuildForwardRun(&tracker, Enabled());
  Feed(&tracker, 2.0, 12.0, 0.0, 5.0, Enabled());
  EXPECT_EQ(tracker.points().size(), 11U);
  EXPECT_EQ(tracker.recovery_reset_count(), 0U);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
