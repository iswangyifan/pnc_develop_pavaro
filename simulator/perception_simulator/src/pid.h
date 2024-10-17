#pragma once

namespace deepway {
namespace simulator {

class Pid {
 public:
  Pid() = default;

  Pid(const double kp, const double ki, 
      const double kd = 0.0, 
      const double saturation_high = 0.0,
      const double saturation_low = 0.0) 
      : kp_(kp), ki_(ki), kd_(kd_)
      , integrator_saturation_high_(saturation_high)
      , integrator_saturation_low_(saturation_low)
      , integral_(0.0) {}

  void Init(
      const double kp, const double ki, 
      const double kd = 0.0, 
      const double saturation_high = 0.0,
      const double saturation_low = 0.0) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    integrator_saturation_high_ = saturation_high;
    integrator_saturation_low_ = saturation_low;
    previous_error_ = 0.0;
    previous_output_ = 0.0;
    integral_ = 0.0;
  }

  void Reset() {
    previous_error_ = 0.0;
    previous_output_ = 0.0;
    integral_ = 0.0;
  }

  double Control(const double error, const double dt) {
    if (dt <= 0.0) {
      return previous_output_;
    }

    double diff = (error - previous_error_) / dt;

    integral_ += error * dt * ki_;
    if (integral_ > integrator_saturation_high_) {
      integral_ = integrator_saturation_high_;
    } else if (integral_ < integrator_saturation_low_) {
      integral_ = integrator_saturation_low_;
    }

    previous_error_ = error;
    double output = error * kp_ + integral_ + diff * kd_;
    previous_output_ = output;
    return output;
  }

 private:
  double kp_ = 0.0;
  double ki_ = 0.0;
  double kd_ = 0.0;
  
  double previous_error_ = 0.0;
  double previous_output_ = 0.0;
  double integral_ = 0.0;
  double integrator_saturation_high_ = 0.0;
  double integrator_saturation_low_ = 0.0;
};

} // namespace simulator
} // namespace deepway