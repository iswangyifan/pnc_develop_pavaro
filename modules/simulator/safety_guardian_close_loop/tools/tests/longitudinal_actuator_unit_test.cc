/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "longitudinal_actuator.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace {

using deepway::simulator::UpdateLongitudinalActuator;
using deepway::simulator::kDefaultLongitudinalTimeConstantSec;
int failures = 0;

void Check(bool ok, const char* message) {
  if (!ok) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

void TestStepAndRelease() {
  const double tau = kDefaultLongitudinalTimeConstantSec;
  double actual = 0.0;
  double delta_speed = 0.0;
  for (int i = 1; i <= 90; ++i) {
    const auto response = UpdateLongitudinalActuator(actual, -5.0, 0.01);
    Check(response.acceleration_mps2 <= actual &&
              response.acceleration_mps2 > -5.0,
          "braking responds monotonically without overshoot or an instantaneous jump");
    actual = response.acceleration_mps2;
    delta_speed += response.delta_speed_mps;
    if (i == 30 || i == 90) {
      const double t = i * 0.01;
      Check(std::fabs(actual - (-5.0 * (1.0 - std::exp(-t / tau)))) < 1e-10,
            "first-order step matches the configured time constant");
      Check(std::fabs(delta_speed - (-5.0 * (t - tau * (1.0 - std::exp(-t / tau))))) < 1e-10,
            "velocity integrates the delayed acceleration rather than the command");
    }
    if (i == 30) {
      Check(actual / -5.0 >= 0.9,
            "default braking reaches at least 90% within 0.3 seconds");
    }
  }
  const auto release = UpdateLongitudinalActuator(actual, 0.0, 0.3);
  Check(std::fabs(release.acceleration_mps2 - actual * std::exp(-0.3 / tau)) < 1e-10,
        "brake release follows the same first-order dynamics");
  Check(std::fabs(release.acceleration_mps2 / actual) <= 0.1,
        "default brake release completes at least 90% within 0.3 seconds");
  const auto acceleration = UpdateLongitudinalActuator(0.0, 2.0, 0.3);
  Check(std::fabs(acceleration.acceleration_mps2 - 2.0 * (1.0 - std::exp(-0.3 / tau))) < 1e-10,
        "positive longitudinal commands also have delayed response");
  Check(acceleration.acceleration_mps2 / 2.0 >= 0.9,
        "default positive acceleration reaches at least 90% within 0.3 seconds");
}

void TestVariableStepAndLimits() {
  const auto whole = UpdateLongitudinalActuator(-1.0, -5.0, 0.3);
  const auto first = UpdateLongitudinalActuator(-1.0, -5.0, 0.07);
  const auto second = UpdateLongitudinalActuator(first.acceleration_mps2, -5.0, 0.23);
  Check(std::fabs(whole.acceleration_mps2 - second.acceleration_mps2) < 1e-12 &&
            std::fabs(whole.delta_speed_mps - first.delta_speed_mps - second.delta_speed_mps) < 1e-12,
        "response and velocity are independent of simulation step partitioning");
  const auto limited = UpdateLongitudinalActuator(0.0, -20.0, 0.3);
  Check(limited.target_acceleration_mps2 == -8.0 &&
            std::fabs(limited.acceleration_mps2 -
                (-8.0 * (1.0 - std::exp(-0.3 / kDefaultLongitudinalTimeConstantSec)))) < 1e-12,
        "command is saturated before actuator dynamics");
  const auto custom_tau = UpdateLongitudinalActuator(0.0, -5.0, 0.3, 0.3);
  Check(std::fabs(custom_tau.acceleration_mps2 - (-5.0 * (1.0 - std::exp(-1.0)))) < 1e-12,
        "an explicit time constant still controls the response");
  const auto direct = UpdateLongitudinalActuator(-1.0, -5.0, 0.1, 0.0);
  Check(direct.acceleration_mps2 == -5.0 && direct.delta_speed_mps == -0.5,
        "tau=0 reproduces instantaneous response for comparison");
  const auto paused = UpdateLongitudinalActuator(-1.0, -5.0, 0.0);
  Check(paused.acceleration_mps2 == -1.0 && paused.delta_speed_mps == 0.0,
        "paused simulation does not advance actuator state");
  const auto fallback = UpdateLongitudinalActuator(-1.0, -5.0, 0.3,
      std::numeric_limits<double>::quiet_NaN());
  Check(std::fabs(fallback.acceleration_mps2 - whole.acceleration_mps2) < 1e-12,
        "invalid time constant falls back to the default");
}

void TestCommandDelayBuffer() {
  using deepway::simulator::LongitudinalCommandDelayBuffer;
  using deepway::simulator::kDefaultLongitudinalDelaySec;
  LongitudinalCommandDelayBuffer buf;
  buf.Reset(-0.3, 10.0);
  buf.Push(10.0, -5.0);
  // Before 0.4s dead time elapses, holds initial -0.3.
  Check(std::fabs(buf.Sample(10.2, kDefaultLongitudinalDelaySec) - (-0.3)) < 1e-12,
        "holds initial command before delay elapses");
  Check(std::fabs(buf.Sample(10.39, kDefaultLongitudinalDelaySec) - (-0.3)) < 1e-12,
        "still holds initial command just before 0.4s");
  // At t=10.4s, the -5.0 command pushed at t=10.0s arrives.
  Check(std::fabs(buf.Sample(10.4, kDefaultLongitudinalDelaySec) - (-5.0)) < 1e-12,
        "delivers delayed command at exactly 0.4s");
  // Zero delay passes through immediately.
  buf.Push(10.5, -2.0);
  Check(std::fabs(buf.Sample(10.5, 0.0) - (-2.0)) < 1e-12,
        "delay=0 passes through immediately");
}

}  // namespace

int main() {
  TestStepAndRelease();
  TestVariableStepAndLimits();
  TestCommandDelayBuffer();
  if (failures == 0) std::cout << "longitudinal actuator tests passed\n";
  return failures == 0 ? 0 : 1;
}
