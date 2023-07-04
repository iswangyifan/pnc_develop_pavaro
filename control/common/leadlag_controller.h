/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_LEADLAG_CONTROLLER_H_
#define CONTROL_COMMON_LEADLAG_CONTROLLER_H_

#include "leadlag_config.pb.h"

namespace deepway {
namespace control {

class LeadlagController {
 public:
  void Init(const LeadlagConfig& config, const double dt);

  void TransformC2d(const double dt);

  void Reset();

  virtual double Control(const double error, const double dt);

  int InnerStateSaturationStatus() const {
    return intermediate_state_saturation_status_;
  };

 protected:
  // continuous-time domain
  double alpha_ = 0.0;
  double beta_ = 0.0;
  double tau_ = 0.0;
  double ts_ = 0.01;
  // discrete-time domain
  double kn1_ = 0.0;
  double kn0_ = 0.0;
  double kd1_ = 0.0;
  double kd0_ = 0.0;
  // Inner (intermediate) state in discrete-time domain at Direct Form II
  double previous_output_ = 0.0;
  double previous_intermediate_state_ = 0.0;
  double intermediate_state_ = 0.0;
  double intermediate_state_saturation_high_ = 0.0;
  double intermediate_state_saturation_low_ = 0.0;
  int intermediate_state_saturation_status_ = 0;
  bool transform_c2d_finished_ = false;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_LEADLAG_CONTROLLER_H_