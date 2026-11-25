/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "support/control_replay_runner.h"

#include <cmath>

#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

TEST(ControlReplayTest, FirstRealControlRecordProducesStableCommands) {
  ControlReplayRunner runner;
  ASSERT_TRUE(runner.Init("replay/control_2226_60s.rec.gz"));

  int frame_count = 0;
  runner.Run([&](const ControlReplayRunner::FrameResult& frame) {
    ++frame_count;
    ASSERT_NE(frame.control_command, nullptr);
    EXPECT_TRUE(std::isfinite(frame.control_command->acceleration()));
    EXPECT_TRUE(std::isfinite(frame.control_command->steering()));
    EXPECT_TRUE(std::isfinite(frame.control_command->wheel_torque()));
    EXPECT_TRUE(std::isfinite(frame.control_command->decelerate()));
  }, 300);

  EXPECT_GT(frame_count, 200);
}

TEST(ControlReplayTest, LongitudinalReplayRecordsProduceFiniteCommands) {
  const char* records[] = {
      "replay/control_1041_60s.rec.gz",
      "replay/control_1042_60s.rec.gz",
      "replay/control_1927_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);
          EXPECT_TRUE(std::isfinite(frame.control_command->acceleration()))
              << record;
          EXPECT_TRUE(std::isfinite(frame.control_command->steering()))
              << record;
          EXPECT_TRUE(std::isfinite(frame.control_command->wheel_torque()))
              << record;
          EXPECT_TRUE(std::isfinite(frame.control_command->decelerate()))
              << record;
          EXPECT_EQ(frame.control_command->header().module_name(), "control");
          EXPECT_GE(frame.control_command->header().sequence_num(), 0);
        },
        300);
    EXPECT_GT(frame_count, 200) << record;
  }
}

// Extended replay: run all records for full duration to exercise
// multi-frame convergence, warm start, gain scheduling, MPC mode switching
TEST(ControlReplayTest, ExtendedReplayExercisesMultiFramePaths) {
  const char* records[] = {
      "replay/control_1041_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);
          // Check debug info is populated
          EXPECT_TRUE(frame.control_command->debug().has_post_debug());
          EXPECT_TRUE(frame.control_command->debug().has_pre_debug());
          EXPECT_TRUE(std::isfinite(frame.control_command->acceleration()));
          EXPECT_TRUE(std::isfinite(frame.control_command->steering()));
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 500) << record;
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
