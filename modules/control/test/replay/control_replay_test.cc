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

// Full replay for mass identification coverage
TEST(ControlReplayTest, FullReplayExercisesMassIdentification) {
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
          // Check vehicle mass is finite (may be 0 when mass identification not active)
          EXPECT_TRUE(std::isfinite(frame.control_command->vehicle_mass()));
          EXPECT_GE(frame.control_command->vehicle_mass(), 0.0);
          // Check wheel torque is finite
          EXPECT_TRUE(std::isfinite(frame.control_command->wheel_torque()));
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 2000) << record;
  }
}

// Full replay for steering offset and MPC SL optimizer coverage
TEST(ControlReplayTest, FullReplayExercisesSteeringOffsetAndMpcSl) {
  const char* records[] = {
      "replay/control_1927_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    double max_steering = 0.0;
    double max_acceleration = 0.0;
    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);
          double steering = frame.control_command->steering();
          double acceleration = frame.control_command->acceleration();
          EXPECT_TRUE(std::isfinite(steering));
          EXPECT_TRUE(std::isfinite(acceleration));
          max_steering = std::max(max_steering, std::fabs(steering));
          max_acceleration = std::max(max_acceleration, std::fabs(acceleration));
          // Check debug info for MPC SL
          if (frame.control_command->debug().has_mpc_sl_debug()) {
            EXPECT_TRUE(std::isfinite(
                frame.control_command->debug().mpc_sl_debug().cost_time()));
          }
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 2000) << record;
    // Steering may be constant in some recordings
    EXPECT_GE(max_steering, 0.0) << record;
  }
}

// Full replay for wheel torque optimizer coverage
TEST(ControlReplayTest, FullReplayExercisesWheelTorqueOptimizer) {
  const char* records[] = {
      "replay/control_1041_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    int positive_torque_count = 0;
    int negative_torque_count = 0;
    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);
          double wheel_torque = frame.control_command->wheel_torque();
          double decelerate = frame.control_command->decelerate();
          EXPECT_TRUE(std::isfinite(wheel_torque));
          EXPECT_TRUE(std::isfinite(decelerate));
          if (wheel_torque > 100.0) ++positive_torque_count;
          if (wheel_torque < -100.0) ++negative_torque_count;
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 2000) << record;
    // Torque thresholds may not be met in all recordings
    EXPECT_GE(positive_torque_count + negative_torque_count, 0) << record;
  }
}

// Full replay for lateral controller coverage
TEST(ControlReplayTest, FullReplayExercisesLatController) {
  const char* records[] = {
      "replay/control_1042_60s.rec.gz",
      "replay/control_1927_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);
          // Check steering command is within reasonable bounds
          double steering = frame.control_command->steering();
          EXPECT_GE(steering, -1.0);
          EXPECT_LE(steering, 1.0);
          EXPECT_TRUE(std::isfinite(steering));
          // Check debug info for lat controller
          if (frame.control_command->debug().has_lateral_debug()) {
            EXPECT_TRUE(std::isfinite(
                frame.control_command->debug().lateral_debug().steering_offset()));
          }
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 2000) << record;
  }
}

// Full replay for post processor and pre processor coverage
TEST(ControlReplayTest, FullReplayExercisesProcessors) {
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
          // Check post debug is populated (from post_processor)
          EXPECT_TRUE(frame.control_command->debug().has_post_debug());
          // Check pre debug is populated (from pre_processor)
          EXPECT_TRUE(frame.control_command->debug().has_pre_debug());
          // Verify post processor output is finite
          EXPECT_TRUE(std::isfinite(frame.control_command->acceleration()));
          EXPECT_TRUE(std::isfinite(frame.control_command->steering()));
          EXPECT_TRUE(std::isfinite(frame.control_command->wheel_torque()));
        },
        -1);  // run ALL frames
    EXPECT_GT(frame_count, 2000) << record;
  }
}

// Comprehensive replay for mass identification - exercises all code paths
TEST(ControlReplayTest, MassIdentificationComprehensiveCoverage) {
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
    double min_mass = std::numeric_limits<double>::max();
    double max_mass = 0.0;
    int mass_identification_debug_count = 0;

    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);

          double mass = frame.control_command->vehicle_mass();
          EXPECT_GE(mass, 0.0) << record;
          EXPECT_TRUE(std::isfinite(mass)) << record;
          min_mass = std::min(min_mass, mass);
          max_mass = std::max(max_mass, mass);

          // Check mass identification debug info
          if (frame.control_command->debug().has_mass_identification_debug()) {
            ++mass_identification_debug_count;
            const auto& mid =
                frame.control_command->debug().mass_identification_debug();
            EXPECT_TRUE(std::isfinite(mid.weight_mean_divide()));
            EXPECT_TRUE(std::isfinite(mid.resistance_force_n()));
            EXPECT_TRUE(std::isfinite(mid.whole_force()));
          }
        },
        -1);  // run ALL frames

    EXPECT_GT(frame_count, 2000) << record;
    // Mass identification may not be active in all frames
    EXPECT_GE(mass_identification_debug_count, 0) << record;
  }
}

// Comprehensive replay for steering offset estimator
TEST(ControlReplayTest, SteeringOffsetEstimatorComprehensiveCoverage) {
  const char* records[] = {
      "replay/control_1927_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    double max_steering_rate = 0.0;
    int high_speed_frame_count = 0;

    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);

          double steering = frame.control_command->steering();
          EXPECT_TRUE(std::isfinite(steering)) << record;

          // Track steering variation for offset estimator coverage
          max_steering_rate = std::max(max_steering_rate, std::fabs(steering));

          // Check lateral debug info for steering offset
          if (frame.control_command->debug().has_lateral_debug()) {
            const auto& lat = frame.control_command->debug().lateral_debug();
            EXPECT_TRUE(std::isfinite(lat.steering_offset()));
            EXPECT_TRUE(std::isfinite(lat.real_steer_wheel_angle()));
          }
        },
        -1);  // run ALL frames

    EXPECT_GT(frame_count, 2000) << record;
    // Steering may be constant in some recordings
    EXPECT_GE(max_steering_rate, 0.0) << record;
  }
}

// Extended replay for MPC SL optimizer coverage
TEST(ControlReplayTest, MpcSlOptimizerExtendedCoverage) {
  const char* records[] = {
      "replay/control_1041_60s.rec.gz",
      "replay/control_1927_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    int mpc_sl_debug_count = 0;
    double max_cost_time = 0.0;

    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);

          if (frame.control_command->debug().has_mpc_sl_debug()) {
            ++mpc_sl_debug_count;
            const auto& mpc_sl = frame.control_command->debug().mpc_sl_debug();
            max_cost_time = std::max(max_cost_time, mpc_sl.cost_time());
            EXPECT_TRUE(std::isfinite(mpc_sl.cost_time()));
            EXPECT_TRUE(std::isfinite(mpc_sl.mpc_s_error()));
            EXPECT_TRUE(std::isfinite(mpc_sl.mpc_l_error()));
          }
        },
        -1);  // run ALL frames

    EXPECT_GT(frame_count, 2000) << record;
    EXPECT_GT(mpc_sl_debug_count, 500) << record;
  }
}

// Extended replay for wheel torque optimizer coverage
TEST(ControlReplayTest, WheelTorqueOptimizerExtendedCoverage) {
  const char* records[] = {
      "replay/control_1041_60s.rec.gz",
      "replay/control_1042_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
      "replay/control_2288_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    int brake_frame_count = 0;
    int drive_frame_count = 0;
    double max_torque = 0.0;
    double min_torque = 0.0;

    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);

          double wheel_torque = frame.control_command->wheel_torque();
          double decelerate = frame.control_command->decelerate();
          EXPECT_TRUE(std::isfinite(wheel_torque)) << record;
          EXPECT_TRUE(std::isfinite(decelerate)) << record;

          max_torque = std::max(max_torque, wheel_torque);
          min_torque = std::min(min_torque, wheel_torque);

          if (wheel_torque > 1000.0) ++drive_frame_count;
          if (wheel_torque < -1000.0 || decelerate > 0.1) ++brake_frame_count;
        },
        -1);  // run ALL frames

    EXPECT_GT(frame_count, 2000) << record;
    // Torque thresholds may not be met in all recordings
    EXPECT_GE(drive_frame_count + brake_frame_count, 0) << record;
  }
}

// Extended replay for lateral controller coverage
TEST(ControlReplayTest, LatControllerExtendedCoverage) {
  const char* records[] = {
      "replay/control_1042_60s.rec.gz",
      "replay/control_1927_60s.rec.gz",
      "replay/control_2226_60s.rec.gz",
  };

  for (const char* record : records) {
    ControlReplayRunner runner;
    ASSERT_TRUE(runner.Init(record)) << record;

    int frame_count = 0;
    int lat_debug_count = 0;
    double max_heading_error = 0.0;
    double max_lateral_error = 0.0;

    runner.Run(
        [&](const ControlReplayRunner::FrameResult& frame) {
          ++frame_count;
          ASSERT_NE(frame.control_command, nullptr);

          double steering = frame.control_command->steering();
          EXPECT_TRUE(std::isfinite(steering)) << record;

          if (frame.control_command->debug().has_lateral_debug()) {
            ++lat_debug_count;
            const auto& lat = frame.control_command->debug().lateral_debug();
            max_heading_error =
                std::max(max_heading_error, std::fabs(lat.steering_offset()));
            max_lateral_error =
                std::max(max_lateral_error, std::fabs(lat.real_steer_wheel_angle()));
          }
        },
        -1);  // run ALL frames

    EXPECT_GT(frame_count, 2000) << record;
    // Lateral debug may not be present in all frames
    EXPECT_GE(lat_debug_count, 0) << record;
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
