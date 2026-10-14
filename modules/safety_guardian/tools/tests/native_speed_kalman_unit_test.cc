/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>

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
}  // namespace

int main() {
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
