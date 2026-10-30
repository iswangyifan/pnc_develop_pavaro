/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "steering_actuator.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace {

using deepway::simulator::kDefaultSteeringT95Sec;
using deepway::simulator::SteeringActuatorState;
using deepway::simulator::UpdateSteeringActuator;
int failures = 0;

void Check(bool ok, const char* message) {
  if (!ok) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

SteeringActuatorState Run(double command, double dt, int steps,
                          SteeringActuatorState state = {}) {
  for (int i = 0; i < steps; ++i) {
    state = UpdateSteeringActuator(state.angle_deg, state.rate_degps, command,
                                   dt);
  }
  return state;
}

void TestStepReaches95PercentAtT95() {
  const auto state = Run(100.0, 0.01, 15);
  Check(std::fabs(state.angle_deg - 95.0) < 1e-6,
        "step reaches 95% at the default t95");
  const auto early = Run(100.0, 0.01, 14);
  Check(early.angle_deg < 95.0, "step is below 95% before t95");
}

void TestNoOvershootAndMonotonic() {
  SteeringActuatorState state;
  double previous = 0.0;
  for (int i = 0; i < 200; ++i) {
    state = UpdateSteeringActuator(state.angle_deg, state.rate_degps, 100.0,
                                   0.01);
    Check(state.angle_deg >= previous - 1e-12,
          "step response is monotonic");
    Check(state.angle_deg <= 100.0 + 1e-9, "step response does not overshoot");
    Check(state.rate_degps >= -1e-9, "rate stays non-negative on a step");
    previous = state.angle_deg;
  }
  Check(std::fabs(state.angle_deg - 100.0) < 1e-6, "step settles on command");
  Check(std::fabs(state.rate_degps) < 1e-6, "rate settles to zero");
}

void TestStepSizeIndependent() {
  const auto fine = Run(-60.0, 0.01, 30);
  const auto coarse = Run(-60.0, 0.1, 3);
  const auto whole = Run(-60.0, 0.3, 1);
  Check(std::fabs(fine.angle_deg - coarse.angle_deg) < 1e-9 &&
            std::fabs(fine.angle_deg - whole.angle_deg) < 1e-9,
        "angle is exact for any step size under a held command");
  Check(std::fabs(fine.rate_degps - coarse.rate_degps) < 1e-9 &&
            std::fabs(fine.rate_degps - whole.rate_degps) < 1e-9,
        "rate is exact for any step size under a held command");
}

void TestStartsFromCurrentAngleAndRate() {
  // Seeded from the replayed chassis: already at 30 deg turning at 50 deg/s.
  SteeringActuatorState seeded{30.0, 50.0};
  const auto next = UpdateSteeringActuator(seeded.angle_deg,
                                           seeded.rate_degps, 30.0, 0.01);
  Check(next.angle_deg > 30.0 && next.angle_deg < 30.5,
        "seeded rate carries the angle on instead of jumping");
  const auto settled = Run(30.0, 0.01, 100, seeded);
  Check(std::fabs(settled.angle_deg - 30.0) < 1e-3,
        "seeded state settles on the held command");
}

void TestDisabledAndInvalidInputs() {
  const auto instant = UpdateSteeringActuator(0.0, 10.0, 45.0, 0.01, 0.0);
  Check(instant.angle_deg == 45.0 && instant.rate_degps == 0.0,
        "t95 <= 0 applies the command immediately");
  const auto nan_t95 = UpdateSteeringActuator(
      0.0, 0.0, 100.0, kDefaultSteeringT95Sec,
      std::numeric_limits<double>::quiet_NaN());
  Check(std::fabs(nan_t95.angle_deg - 95.0) < 1e-9,
        "non-finite t95 falls back to the default");
  const auto hold = UpdateSteeringActuator(
      12.0, 3.0, std::numeric_limits<double>::quiet_NaN(), 0.01);
  Check(hold.angle_deg == 12.0 && hold.rate_degps == 3.0,
        "non-finite command holds the state");
  const auto zero_dt = UpdateSteeringActuator(12.0, 3.0, 50.0, 0.0);
  Check(zero_dt.angle_deg == 12.0 && zero_dt.rate_degps == 3.0,
        "zero dt holds the state");
}

}  // namespace

int main() {
  TestStepReaches95PercentAtT95();
  TestNoOvershootAndMonotonic();
  TestStepSizeIndependent();
  TestStartsFromCurrentAngleAndRate();
  TestDisabledAndInvalidInputs();
  if (failures != 0) {
    return 1;
  }
  std::cout << "steering actuator tests passed." << std::endl;
  return 0;
}
