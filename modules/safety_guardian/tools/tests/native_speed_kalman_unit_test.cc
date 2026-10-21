/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include "common/world/native_speed_kalman.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace sg = deepway::safety_guardian;
namespace {
int failures = 0;
void Check(bool ok, const char* message) {
  if (!ok) { ++failures; std::cerr << "[FAILED] " << message << '\n'; }
}
void Near(double x, double y, double tolerance, const char* message) {
  Check(std::abs(x - y) <= tolerance, message);
}

void TestIsolatedSpeedSpikes() {
  const sg::NativeSpeedKalmanOptions options;
  for (const double acceleration : {-3.0, 0.0, 3.0}) {
    for (const double spike : {-1.2, 1.2}) {
      sg::NativeSpeedKalmanState state;
      for (int i = 0; i <= 30; ++i) {
        const double t = .1 * i;
        sg::UpdateNativeSpeedKalman(20.0 + acceleration * t, 0.0, t,
                                    options, &state);
      }
      const auto response = sg::UpdateNativeSpeedKalman(
          20.0 + acceleration * 3.1 + spike, 0.0, 3.1, options, &state);
      Check(response.valid && std::abs(response.accel_mps2 - acceleration) < 1.1,
            "an isolated speed spike cannot erase braking or create a large acceleration");
      const auto before_duplicate = state;
      const auto duplicate = sg::UpdateNativeSpeedKalman(40.0, 0.0, 3.1,
                                                        options, &state);
      Check(!duplicate.new_sample &&
                state.innovation_streak == before_duplicate.innovation_streak,
            "duplicates do not confirm a real maneuver");
      Near(state.accel, before_duplicate.accel, 1e-12,
           "duplicates do not change the robust acceleration estimate");
      for (int i = 32; i <= 40; ++i) {
        const double t = .1 * i;
        sg::UpdateNativeSpeedKalman(20.0 + acceleration * t, 0.0, t,
                                    options, &state);
      }
      Near(state.accel, acceleration, .2, "the estimate recovers after a spike");
    }
  }
}

void TestRealManeuverResponse() {
  const sg::NativeSpeedKalmanOptions options;
  for (const double target : {-5.0, 2.0}) {
    sg::NativeSpeedKalmanState state;
    for (int i = 0; i <= 30; ++i) {
      sg::UpdateNativeSpeedKalman(20.0, 0.0, i * .1, options, &state);
    }
    for (int i = 1; i <= 10; ++i) {
      const double elapsed = i * .1;
      const auto response = sg::UpdateNativeSpeedKalman(
          20.0 + target * elapsed, 0.0, 3.0 + elapsed, options, &state);
      Check(response.valid, "real acceleration and braking stay valid");
      if (i == 6) Near(response.accel_mps2, target, .1 * std::abs(target),
                       "a real maneuver reaches 90 percent within 0.6 seconds");
    }
    const double released_speed = 20.0 + target;
    for (int i = 1; i <= 6; ++i) {
      sg::UpdateNativeSpeedKalman(released_speed, 0.0, 4.0 + i * .1,
                                  options, &state);
    }
    Near(state.accel, 0.0, .1 * std::abs(target),
         "real brake release and acceleration release are not latched");
  }
}

void TestNoisyConstantSpeed() {
  sg::NativeSpeedKalmanOptions options;
  auto previous_options = options;
  previous_options.jerk_std_mps3 = 6.0;
  previous_options.innovation_soft_gate_sigma = 1e6;
  sg::NativeSpeedKalmanState current, previous;
  std::mt19937 generator(42);
  std::normal_distribution<double> noise(0.0, .3);
  double current_squared_error = 0.0, previous_squared_error = 0.0;
  for (int i = 0; i <= 1000; ++i) {
    const double measurement = 15.0 + noise(generator);
    const auto now = sg::UpdateNativeSpeedKalman(
        measurement, 0.0, .1 * i, options, &current);
    const auto before = sg::UpdateNativeSpeedKalman(
        measurement, 0.0, .1 * i, previous_options, &previous);
    Check(current.p_vv >= 0.0 && current.p_aa >= 0.0 &&
              current.p_vv * current.p_aa - current.p_va * current.p_va >= -1e-9,
          "robust covariance stays positive semidefinite under noise");
    if (i >= 20) {
      Check(now.valid && before.valid, "normal speed noise stays usable");
      current_squared_error += now.accel_mps2 * now.accel_mps2;
      previous_squared_error += before.accel_mps2 * before.accel_mps2;
    }
  }
  Check(current_squared_error < .64 * previous_squared_error,
        "constant-speed acceleration RMSE improves by at least 20 percent");
}
}  // namespace

int main() {
  TestIsolatedSpeedSpikes();
  TestRealManeuverResponse();
  TestNoisyConstantSpeed();
  sg::NativeSpeedKalmanOptions options;
  sg::NativeSpeedKalmanState state;
  for (int i = 0; i <= 50; ++i) {
    const double heading = 0.1 * i;
    const auto r = sg::UpdateNativeSpeedKalman(12 * std::cos(heading),
        12 * std::sin(heading), 10 + 0.1 * i, options, &state);
    Near(r.accel_mps2, 0, 1e-8, "constant-speed turns do not create braking");
    if (i) Check(r.valid, "two accepted measurements establish acceleration");
    Check(state.p_vv >= 0 && state.p_aa >= 0 &&
          state.p_vv * state.p_aa - state.p_va * state.p_va >= -1e-9,
          "covariance stays positive semidefinite");
  }
  state = {};
  for (int i = 0; i <= 20; ++i) {
    const double t = 0.1 * i;
    const auto r = sg::UpdateNativeSpeedKalman(20 - 3 * t, 0, t, options, &state);
    if (i == 0) Check(!r.valid && r.status == "initialized", "initial zero acceleration is not evidence");
    if (i == 1) Check(r.accel_mps2 < -1, "first new braking measurement responds");
    if (i >= 5) Near(r.accel_mps2, -3, 0.15, "sustained braking converges");
  }
  const auto before = state;
  auto duplicate = sg::UpdateNativeSpeedKalman(1, 0, 2, options, &state);
  Check(!duplicate.new_sample && state.timestamp_sec == before.timestamp_sec,
        "duplicate measurement does not update filter or confirmation count");
  Near(state.accel, before.accel, 1e-12, "duplicate cannot change acceleration");
  auto reset = sg::UpdateNativeSpeedKalman(5, 0, 1, options, &state);
  Check(!reset.valid && reset.status == "time_rollback", "rollback reinitializes");
  reset = sg::UpdateNativeSpeedKalman(5, 0, 2, options, &state);
  Check(!reset.valid && reset.status == "sample_gap", "sample gap reinitializes");
  auto rejected = sg::UpdateNativeSpeedKalman(40, 0, 2.1, options, &state);
  Check(!rejected.valid && rejected.status == "innovation_rejected",
        "velocity spike is rejected without producing valid acceleration");
  auto recovered = sg::UpdateNativeSpeedKalman(5, 0, 2.2, options, &state);
  Check(recovered.valid, "valid observations recover after a spike");
  Near(recovered.accel_mps2, 0, 1e-9, "rejected spike does not bias recovery");
  auto invalid = sg::UpdateNativeSpeedKalman(5, 0,
      std::numeric_limits<double>::quiet_NaN(), options, &state);
  Check(!invalid.valid && !state.initialized, "invalid timestamp resets state");

  // Position history is deliberately inconsistent with native braking. The
  // longitudinal estimate must follow speed, regardless of ego motion/heading.
  for (const double heading : {0.0, 1.2, -1.4}) {
    sg::ObstacleAccelFilterState filter;
    sg::PredictionObstacleEnrichmentOptions enrichment;
    enrichment.direction_source = sg::ObstacleDirectionSource::kNative;
    sg::EgoState ego;
    ego.valid = true;
    ego.world_heading = heading;
    ego.speed_mps = 10;
    for (int i = 0; i <= 15; ++i) {
      const double t = i * 0.1;
      ego.world_x = 10 * t * std::cos(heading);
      ego.world_y = 10 * t * std::sin(heading);
      sg::WorldModelObstacle obstacle;
      obstacle.id = 1;
      obstacle.length = 4;
      obstacle.width = 2;
      obstacle.x = 25 + 2 * t * t;
      obstacle.vx = 15 - 3 * t;
      sg::EnrichPredictionObstacle(ego, 10, 10 + t, {}, nullptr, enrichment,
          &filter, nullptr, &obstacle, nullptr, nullptr, nullptr, 10 + t);
      Near(std::hypot(obstacle.vx, obstacle.vy), 15 - 3 * t, 1e-9,
           "production speed stays native");
      if (i >= 5) {
        Near(obstacle.speed_accel_filter.accel_mps2, -3, 0.15,
             "speed Kalman does not trust inconsistent position history");
        Near(obstacle.ax, -3, 0.15, "longitudinal vector uses native tangential acceleration");
      }
    }
  }
  options.measurement_std_mps = 0;
  Check(!sg::ValidateNativeSpeedKalmanOptions(options), "invalid noise configuration rejected");
  return failures ? 1 : 0;
}
