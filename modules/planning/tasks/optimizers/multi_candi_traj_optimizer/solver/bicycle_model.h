/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_BICYCLE_MODEL_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_BICYCLE_MODEL_H_

#include <cmath>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"

namespace deepway {
namespace planning {

class BicycleModel {
 public:
  // Roundoff tolerance for zero-speed boundary linearization.
  static constexpr double kVelocityFeasibilityTolerance = 1e-9;  // m/s

  BicycleModel() = default;
  ~BicycleModel() = default;

  void Init(double dt, double wheel_base) {
    dt_ = dt;
    L_ = wheel_base;
  }

  State Step(const State& x, const Control& u) const {
    // x: [x, y, phi, v]
    // u: [acc, delta]

    double phi = x(2);
    double v = x(3);
    double a = u(0);
    double delta = u(1);

    State x_dot;
    x_dot(0) = v * std::cos(phi);
    x_dot(1) = v * std::sin(phi);
    x_dot(2) = (v / L_) * std::tan(delta);
    x_dot(3) = a;

    // Forward Euler
    State x_next = x + dt_ * x_dot;
    // Velocity floor: the vehicle cannot move backward.
    // Clamp v >= 0 to prevent negative velocity from propagating through iLQR.
    x_next(3) = std::max(0.0, x_next(3));
    return x_next;
  }

  void GetLinearization(const State& x, const Control& u, MatrixA* const A,
                        MatrixB* const B) const {
    double phi = x(2);
    double v = x(3);
    double delta = u(1);

    double cos_phi = std::cos(phi);
    double sin_phi = std::sin(phi);
    double tan_delta = std::tan(delta);
    // sec^2(delta) = 1 + tan^2(delta)
    double sec2_delta = 1.0 + tan_delta * tan_delta;

    // Initialize A to Identity (since x_{k+1} = x_k + dt * f(x,u))
    A->setIdentity();

    // A(0, 2) = -dt * v * sin(phi)
    (*A)(0, 2) = -dt_ * v * sin_phi;
    // A(0, 3) = dt * cos(phi)
    (*A)(0, 3) = dt_ * cos_phi;

    // A(1, 2) = dt * v * cos(phi)
    (*A)(1, 2) = dt_ * v * cos_phi;
    // A(1, 3) = dt * sin(phi)
    (*A)(1, 3) = dt_ * sin_phi;

    // A(2, 3) = dt/L * tan(delta)
    (*A)(2, 3) = (dt_ / L_) * tan_delta;

    // B Matrix
    B->setZero();

    // B(2, 1) = dt * v / L * sec^2(delta) -> derivative w.r.t delta
    (*B)(2, 1) = (dt_ * v / L_) * sec2_delta;

    // B(3, 0) = dt -> derivative w.r.t acceleration
    (*B)(3, 0) = dt_;

    // Normal solver rollouts enforce a >= -v/dt. At their zero-speed boundary
    // use the feasible positive-side derivative, so an acceleration increase
    // can initiate motion. Retain the true zero derivative strictly inside
    // the clipped region; the tolerance only covers floating-point roundoff.
    if (v + dt_ * u(0) < -kVelocityFeasibilityTolerance) {
      (*A)(3, 3) = 0.0;  // override identity
      (*B)(3, 0) = 0.0;
    }
  }

 private:
  double dt_;
  double L_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_BICYCLE_MODEL_H_
