/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_LONGITUDINAL_ACTUATOR_H_
#define SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_LONGITUDINAL_ACTUATOR_H_

#include <algorithm>
#include <cmath>
#include <deque>

namespace deepway {
namespace simulator {

// Reaches 90.05% of a step command within 0.3 seconds.
constexpr double kDefaultLongitudinalTimeConstantSec = 0.13;
// Pure transport/dead-time delay before the longitudinal actuator sees a cmd.
constexpr double kDefaultLongitudinalDelaySec = 0.4;

class LongitudinalCommandDelayBuffer {
 public:
  void Reset(double initial_command, double now_sec) {
    queue_.clear();
    held_command_ = std::isfinite(initial_command) ? initial_command : 0.0;
    last_push_time_sec_ = now_sec;
  }

  void Push(double now_sec, double command) {
    if (!std::isfinite(now_sec) || !std::isfinite(command)) {
      return;
    }
    if (now_sec < last_push_time_sec_ - 1.0e-3) {
      Reset(command, now_sec);
      return;
    }
    last_push_time_sec_ = now_sec;
    queue_.push_back({now_sec, command});
  }

  double Sample(double now_sec, double delay_sec) {
    if (!std::isfinite(delay_sec) || delay_sec <= 0.0) {
      if (!queue_.empty()) {
        held_command_ = queue_.back().command;
        queue_.clear();
      }
      return held_command_;
    }
    const double cutoff = now_sec - delay_sec;
    while (!queue_.empty() && queue_.front().time_sec <= cutoff + 1.0e-9) {
      held_command_ = queue_.front().command;
      queue_.pop_front();
    }
    return held_command_;
  }

 private:
  struct Entry {
    double time_sec = 0.0;
    double command = 0.0;
  };
  std::deque<Entry> queue_;
  double held_command_ = 0.0;
  double last_push_time_sec_ = -1.0;
};

struct LongitudinalActuatorResponse {
  double target_acceleration_mps2 = 0.0;
  double acceleration_mps2 = 0.0;
  double delta_speed_mps = 0.0;
};

// Exact first-order response and velocity integral for a constant command over
// dt. tau is a time constant (63.2% response at tau), not a pure dead time.
inline LongitudinalActuatorResponse UpdateLongitudinalActuator(
    double actual_acceleration, double command_acceleration, double dt,
    double tau = kDefaultLongitudinalTimeConstantSec) {
  LongitudinalActuatorResponse result;
  result.acceleration_mps2 = std::isfinite(actual_acceleration)
      ? std::clamp(actual_acceleration, -8.0, 3.0) : 0.0;
  result.target_acceleration_mps2 = std::isfinite(command_acceleration)
      ? std::clamp(command_acceleration, -8.0, 3.0) : 0.0;
  if (!std::isfinite(dt) || dt <= 0.0) return result;
  if (!std::isfinite(tau) || tau < 0.0) {
    tau = kDefaultLongitudinalTimeConstantSec;
  }
  const double target = result.target_acceleration_mps2;
  if (tau == 0.0) {
    result.acceleration_mps2 = target;
    result.delta_speed_mps = target * dt;
    return result;
  }
  const double previous = result.acceleration_mps2;
  const double alpha = -std::expm1(-dt / tau);
  result.acceleration_mps2 = previous + alpha * (target - previous);
  result.delta_speed_mps = target * dt + (previous - target) * tau * alpha;
  return result;
}

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_LONGITUDINAL_ACTUATOR_H_
