/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_PID_CONTROLLER_H_
#define CONTROL_COMMON_PID_CONTROLLER_H_

#include "pid_conf.pb.h"

namespace deepway {
namespace control {


class PIDController {
public:
    void Init(const PidConf &pid_conf);

    void SetPID(const PidConf &pid_conf);

    void SetPID(const PidConf &pid_conf, const double &kp_input);

    void Reset();

    virtual double Control(const double error, const double dt);

    int IntegratorSaturationStatus() const;

    bool IntegratorHold() const;

    void SetIntegratorHold(bool hold);

    void SetP(const double &kp) {
      kp_ = kp;
    }

protected:
    double kp_ = 0.0;
    double ki_ = 0.0;
    double kd_ = 0.0;
    double kaw_ = 0.0;
    double previous_error_ = 0.0;
    double previous_output_ = 0.0;
    double integral_ = 0.0;
    double integrator_saturation_high_ = 0.0;
    double integrator_saturation_low_ = 0.0;
    bool first_hit_ = false;
    bool integrator_enabled_ = false;
    bool integrator_hold_ = false;
    int integrator_saturation_status_ = 0;
    // Only used for pid_BC_controller and pid_IC_controller
    double output_saturation_high_ = 0.0;
    double output_saturation_low_ = 0.0;
    int output_saturation_status_ = 0;
    double integral_decay_ = 1.0;
};

} // namespace control
} // namespace deepway

#endif  // CONTROL_COMMON_MPC_XY_SOLVER_H_
