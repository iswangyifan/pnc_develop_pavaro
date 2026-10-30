/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_STEERING_ACTUATOR_H_
#define SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_STEERING_ACTUATOR_H_

#include <cmath>

namespace deepway {
namespace simulator {

// Reaches 95% of a step command within 0.15 seconds without overshoot.
constexpr double kDefaultSteeringT95Sec = 0.15;
// w*t at which the critically damped step response 1 - (1 + w*t) e^{-w*t}
// reaches 95%.
constexpr double kCriticalDampedT95Factor = 4.743864518390578;

struct SteeringActuatorState {
  double angle_deg = 0.0;
  double rate_degps = 0.0;
};

// Exact critically damped second-order response for a constant command over
// dt. t95 is the 95% step-response time; t95 <= 0 applies the command at once.
inline SteeringActuatorState UpdateSteeringActuator(
    double angle_deg, double rate_degps, double command_deg, double dt,
    double t95_sec = kDefaultSteeringT95Sec) {
  SteeringActuatorState result;
  result.angle_deg = std::isfinite(angle_deg) ? angle_deg : 0.0;
  result.rate_degps = std::isfinite(rate_degps) ? rate_degps : 0.0;
  if (!std::isfinite(command_deg) || !std::isfinite(dt) || dt <= 0.0) {
    return result;
  }
  if (!std::isfinite(t95_sec)) {
    t95_sec = kDefaultSteeringT95Sec;
  }
  if (t95_sec <= 0.0) {
    result.angle_deg = command_deg;
    result.rate_degps = 0.0;
    return result;
  }
  // e(t) = (e0 + (r0 + w*e0) t) e^{-w*t}, e = angle - command.
  const double w = kCriticalDampedT95Factor / t95_sec;
  const double e0 = result.angle_deg - command_deg;
  const double r0 = result.rate_degps;
  const double b = r0 + w * e0;
  const double decay = std::exp(-w * dt);
  result.angle_deg = command_deg + (e0 + b * dt) * decay;
  result.rate_degps = (r0 - w * b * dt) * decay;
  return result;
}

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_STEERING_ACTUATOR_H_
