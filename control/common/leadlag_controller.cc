/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/common/leadlag_controller.h"

#include <cmath>

#include "common/logger/logger.h"

namespace deepway {
namespace control {

double LeadlagController::Control(const double error, const double dt) {
  if (!transform_c2d_finished_) {
    TransformC2d(dt);
    if (!transform_c2d_finished_) {
      AWARN << "C2d transform failed; will work as a unity compensator, dt: "
            << dt;
      return error;
    }
  }

  if (dt <= 0.0) {
    AWARN << "dt <= 0, will use the last output, dt: " << dt;
    return previous_output_;
  }
  double output = 0.0;

  intermediate_state_ = (error - previous_intermediate_state_ * kd0_) / kd1_;
  if (intermediate_state_ > intermediate_state_saturation_high_) {
    intermediate_state_ = intermediate_state_saturation_high_;
    intermediate_state_saturation_status_ = 1;
  } else if (intermediate_state_ < intermediate_state_saturation_low_) {
    intermediate_state_ = intermediate_state_saturation_low_;
    intermediate_state_saturation_status_ = -1;
  } else {
    intermediate_state_saturation_status_ = 0;
  }

  output = intermediate_state_ * kn1_ + previous_intermediate_state_ * kn0_;
  previous_intermediate_state_ = intermediate_state_;
  previous_output_ = output;
  return output;
}

void LeadlagController::Reset() {
  previous_output_ = 0.0;
  previous_intermediate_state_ = 0.0;
  intermediate_state_ = 0.0;
  intermediate_state_saturation_status_ = 0;
}

void LeadlagController::Init(const LeadlagConfig& config, const double dt) {
  previous_output_ = 0.0;
  previous_intermediate_state_ = 0.0;
  intermediate_state_ = 0.0;
  intermediate_state_saturation_high_ =
      std::fabs(config.intermediate_state_saturation_level());
  intermediate_state_saturation_low_ =
      -std::fabs(config.intermediate_state_saturation_level());
  intermediate_state_saturation_status_ = 0;

  // SetLead lag parameters
  alpha_ = config.alpha();
  beta_ = config.beta();
  tau_ = config.tau();

  // transform to discrete-time domain
  TransformC2d(dt);
}

void LeadlagController::TransformC2d(const double dt) {
  if (dt <= 0.0) {
    AWARN << "dt <= 0, continuous-discrete transformation failed, dt: " << dt;
    transform_c2d_finished_ = false;
  } else {
    double a1 = alpha_ * tau_;
    double a0 = 1.00;
    double b1 = beta_ * tau_;
    double b0 = beta_;
    ts_ = dt;
    kn1_ = 2 * b1 + ts_ * b0;
    kn0_ = ts_ * b0 - 2 * b1;
    kd1_ = 2 * a1 + ts_ * a0;
    kd0_ = ts_ * a0 - 2 * a1;
    if (kd1_ <= 0.0) {
      AWARN << "kd1 <= 0, continuous-discrete transformation failed, kd1: "
            << kd1_;
      transform_c2d_finished_ = false;
    } else {
      transform_c2d_finished_ = true;
    }
  }
}

}  // namespace control
}  // namespace deepway
