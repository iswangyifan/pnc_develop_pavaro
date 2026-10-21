/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control_arbitration.h"

#include <iostream>
#include <limits>
#include <utility>

namespace {

int failures = 0;

void Check(bool ok, const char* message) {
  if (!ok) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

void TestStrongerBrakeWins() {
  for (const auto& values : {
           std::pair<double, double>{-4.0, -2.25}, {-2.25, -5.0},
           {-5.0, -5.0}, {1.0, -3.0}, {-4.0, 0.0}}) {
    control_msgs::msg::Control base;
    base.set_acceleration(values.first);
    base.set_decelerate(values.first);
    base.set_decelerate_isvalid(true);
    base.set_wheel_torque(1000.0);
    base.set_wheel_torque_isvalid(true);
    base.set_steering(12.0);
    auto output = base;
    const double expected = std::min(values.first, values.second);
    Check(deepway::simulator::ApplyStrongerLongitudinalBrake(
              base, values.second, &output) &&
              output.acceleration() == expected &&
              output.decelerate() == expected,
          "arbitration chooses the stronger signed braking request");
    Check(output.decelerate_isvalid() && output.emergency_brake_flag() &&
              !output.wheel_torque_isvalid() && output.wheel_torque() == 0.0 &&
              output.steering() == base.steering(),
          "selected braking has consistent actuator flags and preserves steering");
  }
}

void TestPrimaryAccelerationAndBrakeValidity() {
  control_msgs::msg::Control base;
  base.set_acceleration(-4.0);
  base.set_decelerate(-8.0);
  auto output = base;
  deepway::simulator::ApplyStrongerLongitudinalBrake(base, -2.25, &output);
  Check(output.decelerate() == -4.0,
        "primary acceleration remains effective while invalid deceleration is ignored");
  base.set_decelerate_isvalid(true);
  deepway::simulator::ApplyStrongerLongitudinalBrake(base, -2.25, &output);
  Check(output.decelerate() == -8.0,
        "a stronger valid primary deceleration is also considered");

  base.clear_acceleration();
  base.set_decelerate_isvalid(false);
  deepway::simulator::ApplyStrongerLongitudinalBrake(base, -2.25, &output);
  Check(output.decelerate() == -2.25,
        "Guardian can brake without a primary control command");
  base.set_acceleration(std::numeric_limits<double>::quiet_NaN());
  base.set_decelerate(std::numeric_limits<double>::infinity());
  base.set_decelerate_isvalid(true);
  deepway::simulator::ApplyStrongerLongitudinalBrake(base, -2.25, &output);
  Check(output.decelerate() == -2.25,
        "nonfinite primary values cannot contaminate a valid brake request");
}

void TestInvalidGuardianDoesNotOverride() {
  control_msgs::msg::Control base;
  base.set_acceleration(-4.0);
  for (double request : {1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    auto output = base;
    Check(!deepway::simulator::ApplyStrongerLongitudinalBrake(
              base, request, &output) && output.acceleration() == -4.0 &&
              !output.emergency_brake_flag(),
          "invalid Guardian deceleration leaves the primary command intact");
  }
}

}  // namespace

int main() {
  TestStrongerBrakeWins();
  TestPrimaryAccelerationAndBrakeValidity();
  TestInvalidGuardianDoesNotOverride();
  if (failures == 0) std::cout << "control arbitration tests passed\n";
  return failures == 0 ? 0 : 1;
}
