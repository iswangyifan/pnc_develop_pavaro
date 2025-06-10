/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/trajectory_optimizer/ilqr_solver.h"

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/math_utils.h"
#include "common/util/coordinate.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {

namespace {
  constexpr double kRegularizationRatio = 1.6;
  constexpr double kRegularizationMin = 1e-8;
  constexpr double kRegularizationMax = 1e11;
  constexpr double kGradientNormMin = 1e-6;
  constexpr double kBetaMin = 1e-4;
  constexpr double kBetaMax = 10.0;
} // namespace

void IlqrSolver::Init(
    const IlqrSolverConfig& config, 
    const int num_of_disc,
    const double dt,
    const double horizon,
    const bool handle_lane_constraints) {
  num_of_disc_ = num_of_disc;
  horizon_ = horizon;
  dt_ = dt;
  num_of_knots_ = static_cast<int>(std::floor(horizon_ / dt_ + 1));
  config_ = config;
  dynamic_constraint_ = config_.dynamic_constraint();
  dynamic_constraint_.set_delta_min(
      pnc::Deg2Rad(dynamic_constraint_.delta_min()));
  dynamic_constraint_.set_delta_max(
      pnc::Deg2Rad(dynamic_constraint_.delta_max()));
  dynamic_constraint_.set_omega_min(
      pnc::Deg2Rad(dynamic_constraint_.omega_min()));
  dynamic_constraint_.set_omega_max(
      pnc::Deg2Rad(dynamic_constraint_.omega_max()));
  handle_lane_constraints_ = handle_lane_constraints;
  
  std::vector<EnvelopeCircleInfo> temp(num_of_disc_);
  envelope_circles_.resize(num_of_knots_, temp);

  vehicle_model_.Init(dt);
  dynamic_barrier_.SetParam(config.dynamic_barrier_func());
  control_barrier_.SetParam(config.control_barrier_func());
  corridor_barrier_.SetParam(config.corridor_barrier_func());
  lane_boundary_barrier_.SetParam(config.lane_boundary_barrier_func());
  
  State goal = Eigen::MatrixXd::Zero(kStateNum, 1);
  goals_.resize(num_of_knots_, goal);

  As_.resize(num_of_knots_ - 1);
  Bs_.resize(num_of_knots_ - 1);

  cost_Jx_.resize(num_of_knots_);
  cost_Ju_.resize(num_of_knots_ - 1);
  cost_Hx_.resize(num_of_knots_);
  cost_Hu_.resize(num_of_knots_ - 1);

  states_.resize(num_of_knots_);
  controls_.resize(num_of_knots_ - 1);
  Ks_.resize(num_of_knots_ - 1);
  ks_.resize(num_of_knots_ - 1);

  truck_config_ = pnc::TruckConfigProvider::GetConfig();
}

void IlqrSolver::UpdateWeight(
    const TrajectoryWeight& lqr_weight,
    const TrajectoryWeight& ilqr_weight) {
  lqr_weight_ = lqr_weight;
  ilqr_weight_ = ilqr_weight;
  UpdateLqrAndIlqrMatrix();
}

void IlqrSolver::UpdateLqrAndIlqrMatrix() {
  // LQR
  lqr_Q_(0, 0) = lqr_weight_.x();
  lqr_Q_(1, 1) = lqr_weight_.y();
  lqr_Q_(2, 2) = lqr_weight_.theta();
  lqr_Q_(3, 3) = lqr_weight_.v();
  lqr_Q_(4, 4) = lqr_weight_.a();
  lqr_Q_(5, 5) = lqr_weight_.delta();

  lqr_R_(0, 0) = lqr_weight_.jerk();
  lqr_R_(1, 1) = lqr_weight_.omega();

  // ILQR
  ilqr_Q_(0, 0) = ilqr_weight_.x();
  ilqr_Q_(1, 1) = ilqr_weight_.y();
  ilqr_Q_(2, 2) = ilqr_weight_.theta();
  ilqr_Q_(3, 3) = ilqr_weight_.v();
  ilqr_Q_(4, 4) = ilqr_weight_.a();
  ilqr_Q_(5, 5) = ilqr_weight_.delta();

  ilqr_R_(0, 0) = ilqr_weight_.jerk();
  ilqr_R_(1, 1) = ilqr_weight_.omega();
}

void IlqrSolver::Nornalize(
    const StateSE2& origin,
    State* const state) {
  pnc::TransformLocalToVehicleCoord(
      origin.x, origin.y, origin.theta,
      &((*state)(0, 0)), &((*state)(1, 0)), &((*state)(2, 0)));
}

void IlqrSolver::DeNornalize(
    const StateSE2& origin,
    State* const state) {
  pnc::TransformVehicleToLocalCoord(
      origin.x, origin.y, origin.theta,
      &((*state)(0, 0)), &((*state)(1, 0)), &((*state)(2, 0)));
}

bool IlqrSolver::Optimize(
    const pnc::TrajectoryPoint& satrt_point,
    const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
    const CorridorConstraints& corridor,
    const LaneConstraints& left_lane_constraints,
    const LaneConstraints& right_lane_constraints,
    std::vector<pnc::TrajectoryPoint>* const opt_trajectory) {
  if (opt_trajectory == nullptr) {
    AERROR << "Input OptTraj ptr is nullptr.";
    return false;
  }

  if (!CheckConstraints(
           corridor, 
           left_lane_constraints, 
           right_lane_constraints)) {
    AERROR << "Input Constraints Error.";
    return false;
  }

  if (static_cast<int>(coarse_trajectory.size()) != num_of_knots_) {
    AERROR << "Input Coarse Trajectory Size Error.";
    return false;
  }
  
  origin_ = StateSE2(
      satrt_point.path_point().x(), 
      satrt_point.path_point().y(),
      satrt_point.path_point().theta());

  TransformToState(satrt_point, &start_state_);

  UpdateGoalsInfo(coarse_trajectory);

  CalNominalTrajectory(&states_, &controls_);

  bool status = IlqrIteration(
                    corridor, 
                    left_lane_constraints, 
                    right_lane_constraints, 
                    opt_trajectory);
  if (status) {
    AINFO << "Ilqr Solver Success.";
    return true;
  }
  return false;
}

bool IlqrSolver::IlqrIteration(
    const CorridorConstraints& corridor,
    const LaneConstraints& left_lane_constraints,
    const LaneConstraints& right_lane_constraints,
    std::vector<pnc::TrajectoryPoint>* const opt_trajectory) {
  CalculateEnvelopeCircleInfo(left_lane_constraints, 
                              right_lane_constraints);
  double cost = TotalCost(states_, controls_, corridor);
  AERROR << "cost: " << cost;

  bool is_forward_pass_updated = true;
  double dcost = 0.0;
  double lambda = 1.0;
  double dlambda = 1.0;
  double cost_new = 0.0;
  
  int iter = 0;
  double time_start = pnc::Time::NowInSeconds();
  for (; iter < config_.max_iter_num(); ++iter) {
    AERROR << "iter " << iter << " cost time: " << ((pnc::Time::NowInSeconds() - time_start) * 1000) << "ms.";
    time_start = pnc::Time::NowInSeconds();
    if (is_forward_pass_updated) {
      for (int i = 0; i < num_of_knots_ - 1; ++i) {
        vehicle_model_.DynamicsJacbian(
            states_[i], controls_[i], &(As_[i]), &(Bs_[i]));
        Jacbian(i, states_[i], controls_[i], corridor[i], 
                &(cost_Jx_[i]), &(cost_Ju_[i]));
        Hessian(i, states_[i], controls_[i], corridor[i], 
                &(cost_Hx_[i]), &(cost_Hu_[i]));
      }
      Eigen::Matrix<double, kControlNum, 1> 
          temp_Ju = Eigen::MatrixXd::Zero(kControlNum, 1);
      Eigen::Matrix<double, kControlNum, kControlNum> 
          temp_Hu = Eigen::MatrixXd::Zero(kControlNum, kControlNum);
      Jacbian(num_of_knots_ - 1, states_.back(), {0.0, 0.0}, corridor.back(), 
              &(cost_Jx_.back()), &(cost_Ju_.back()));
      Hessian(num_of_knots_ - 1, states_.back(), {0.0, 0.0}, corridor.back(), 
              &(cost_Hx_.back()), &(cost_Hu_.back()));
      is_forward_pass_updated = false;
    }

    bool is_backward_pass_done = false;
    while (!is_backward_pass_done) {
      bool is_diverge = Backward(lambda);
      if (is_diverge) {
        dlambda = std::fmax(dlambda * kRegularizationRatio, kRegularizationRatio);
        lambda = std::fmax(lambda * dlambda, kRegularizationMin);
        if (lambda > kRegularizationMax) {
          AERROR << "Ilqr Solver Fialed: lambda > kRegularizationMax";
          GetOptTrajectory(opt_trajectory);
          return false;
        } else {
          continue;
        }
      }
      is_backward_pass_done = true;
    }

    double gnorm = CalGradientNorm();
    if (gnorm < kGradientNormMin && lambda < 1e-5) {
      AINFO << "Ilqr Solver gradient is Zero.";
      GetOptTrajectory(opt_trajectory);
      return true;
    }

    bool is_forward_pass_done = false;
    double alpha = 0.0;
    if (is_backward_pass_done) {
      for (int i = 0; i < static_cast<int>(alpha_list_.size()); ++i) {
        std::vector<State> origin_state = states_;
        std::vector<Control> origin_controls = controls_;
        std::vector<std::vector<EnvelopeCircleInfo>> 
            origin_envelope_circles = envelope_circles_;
        alpha = alpha_list_[i];
        Forward(alpha);
        CalculateEnvelopeCircleInfo(left_lane_constraints, 
                                    right_lane_constraints);
        cost_new = TotalCost(states_, controls_, corridor);
        AERROR << "cost_new: " << cost_new;
        dcost = cost - cost_new;
        AERROR << "dcost = " << dcost;
        double expected = -alpha * (delta_V_[0] + alpha * delta_V_[1]);
        double z = dcost / expected;
        AERROR << "ilqr z : " << z;
        if ((z > kBetaMin && z < kBetaMax) && dcost > 0.0) {
          AERROR << "Ilqr Forwar Success.";
          is_forward_pass_done = true;
          break;
        }
        if (dcost < config_.abs_cost_tol() ||
            std::fabs(dcost) / cost < config_.rel_cost_tol()) {
          AERROR << "Ilqr Forwar Success.";
          is_forward_pass_done = true;
          break;
        }
        states_ = origin_state;
        controls_ = origin_controls;
        envelope_circles_ = origin_envelope_circles;
      }

      if (!is_forward_pass_done) {
        alpha = 0.0;
      }
    }

    if (is_forward_pass_done) {
      is_forward_pass_updated = true;
      dlambda = std::fmin(dlambda / kRegularizationRatio, 1.0 / kRegularizationRatio);
      lambda = lambda * dlambda * (lambda > kRegularizationMin);
      if (dcost < config_.abs_cost_tol() ||
          std::fabs(dcost) / cost < config_.rel_cost_tol()) {
        cost = cost_new;
        GetOptTrajectory(opt_trajectory);
        AERROR << "Ilqr Solver kSuccess!";
        return true;
      } 
      cost = cost_new;
    } else {
      dlambda = std::fmax(dlambda * kRegularizationRatio, kRegularizationRatio);
      lambda = std::fmax(lambda * dlambda, kRegularizationMin);
      if (lambda > kRegularizationMax) {
        AERROR << "Ilqr Solver Failed: lambda > kRegularizationMax";
        GetOptTrajectory(opt_trajectory);
        return false;
      }
    }
  }
  AERROR << "ILQR iter num : " << iter;
  if (iter >= config_.max_iter_num()) {
    AERROR << "Ilqr Solver Failed: Reach MaxIteration.";
  }
  GetOptTrajectory(opt_trajectory);
  return false;
}

bool IlqrSolver::Backward(const double lambda) {
  delta_V_[0] = 0.0; 
  delta_V_[1] = 0.0;
  Eigen::Matrix<double, kStateNum, 1> Vx = cost_Jx_.back();
  Eigen::Matrix<double, kStateNum, kStateNum> Vxx = cost_Hx_.back();

  for (int i = num_of_knots_ - 2; i >=0; --i) {
    auto Qx = cost_Jx_[i] + As_[i].transpose() * Vx;
    auto Qu = cost_Ju_[i] + Bs_[i].transpose() * Vx;

    auto Qxx = cost_Hx_[i] + As_[i].transpose() * Vxx * As_[i];
    auto Quu = cost_Hu_[i] + Bs_[i].transpose() * Vxx * Bs_[i];
    auto Qux = Bs_[i].transpose() * Vxx * As_[i];

    auto Quu_tem = Quu + lambda * Eigen::MatrixXd::Identity(kControlNum, kControlNum);
    auto Quu_inv = Quu_tem.inverse();

    Ks_[i] = -Quu_inv * Qux;
    ks_[i] = -Quu_inv * Qu;
    Vx = Qx + Ks_[i].transpose() * Quu * ks_[i] + 
        Ks_[i].transpose() * Qu + Qux.transpose() * ks_[i];
    Vxx = Qxx + Ks_[i].transpose() * Quu * Ks_[i] + 
        Ks_[i].transpose() * Qux + Qux.transpose() * Ks_[i];
    Vxx = 0.5 * (Vxx + Vxx.transpose());

    delta_V_[0] += ks_[i].transpose() * Qu; 
    delta_V_[1] += 0.5 * ks_[i].transpose() * Quu * ks_[i];
  }
  return false;
}

void IlqrSolver::Forward(const double alpha) {
  std::vector<State> update_states = states_;
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    controls_[i] = controls_[i] + 
        Ks_[i] * (update_states[i] - states_[i]) + alpha * ks_[i];
    controls_[i](1, 0) = pnc::NormalizeAngle(controls_[i](1, 0));
    vehicle_model_.Dynamics(update_states[i], controls_[i], &(update_states[i + 1]));
  }
  states_ = update_states;
}

double IlqrSolver::CalGradientNorm() {
  std::vector<double> vals(ks_.size());
  Eigen::VectorXd v;
  for (int i = 0; i < static_cast<int>(vals.size()); ++i) {
    v = ks_[i].cwiseAbs().array() / (controls_[i].cwiseAbs().array() + 1);
    vals[i] = v.maxCoeff();
  }
  return std::accumulate(vals.begin(), vals.end(), 0.0) 
             / static_cast<double>(vals.size());
}

bool IlqrSolver::CheckConstraints(
    const CorridorConstraints& corridor,
    const LaneConstraints& left_lane_constraints,
    const LaneConstraints& right_lane_constraints) {
  if (corridor.size() == 0) {
    AERROR << "Corridor Constraints size is Zero.";
    return false;
  }

  if (static_cast<int>(corridor.size()) != num_of_knots_) {
    AERROR << "Corridor Constraints size is Not equal to num_of_knots.";
    return false;
  }

  if (handle_lane_constraints_) {
    if (left_lane_constraints.size() == 0 ||
        right_lane_constraints.size() == 0) {
      AERROR << "Lane Boundary Constraints size is Zero.";
      return false;
    }
  }

  return true;
}

void IlqrSolver::TransformToState(
    const pnc::TrajectoryPoint& tp,
    State* const state) {
  double wheel_base = truck_config_.tractor_config().wheel_base();
  double delta = std::atan(tp.path_point().kappa() * wheel_base);

  *state << tp.path_point().x()
          , tp.path_point().y()
          , tp.path_point().theta()
          , tp.v()
          , tp.a()
          , pnc::NormalizeAngle(delta);
  Nornalize(origin_, state);
}

void IlqrSolver::GetOptTrajectory(
    std::vector<pnc::TrajectoryPoint>* const opt_trajectory) {
  opt_trajectory->clear();
  pnc::TrajectoryPoint tp;
  for (int i = 0; i < num_of_knots_; ++i) {
    tp.set_relative_time(dt_ * i);
    DeNornalize(origin_, &(states_[i]));
    TransformToTrajectoryPoint(states_[i], &tp);
    opt_trajectory->push_back(tp);
  }
  UpdateOptTrajectory(opt_trajectory);
}

void IlqrSolver::UpdateOptTrajectory(
    std::vector<pnc::TrajectoryPoint>* const opt_trajectory) {
  double s = 0;
  for (int i = 1; i < num_of_knots_; ++i) {
    s += std::hypot(opt_trajectory->at(i).path_point().x() - 
                        opt_trajectory->at(i - 1).path_point().x(), 
                    opt_trajectory->at(i).path_point().y() - 
                        opt_trajectory->at(i - 1).path_point().y());
    opt_trajectory->at(i).mutable_path_point()->set_s(s);
  }
}

void IlqrSolver::TransformToTrajectoryPoint(
    const State& state,
    pnc::TrajectoryPoint* const tp) {
  double wheel_base = truck_config_.tractor_config().wheel_base();
  double kappa = std::tan(state(5, 0)) / wheel_base;
  tp->mutable_path_point()->set_s(0.0);
  tp->mutable_path_point()->set_x(state(0, 0));
  tp->mutable_path_point()->set_y(state(1, 0));
  tp->mutable_path_point()->set_theta(state(2, 0));
  tp->mutable_path_point()->set_kappa(kappa);
  tp->set_v(state(3, 0));
  tp->set_a(state(4, 0));
}

void IlqrSolver::UpdateGoalsInfo(
    const std::vector<pnc::TrajectoryPoint>& coarse_trajectory) {
  for (int i = 0; i < num_of_knots_; ++i) {
    TransformToState(coarse_trajectory[i], &goals_[i]);
    // AERROR << "coarse_trajectory [" << i << "] = " << coarse_trajectory[i].ShortDebugString();
    // AERROR << "gaol [" << i << "] = " << goals_[i];
  }
}

void IlqrSolver::CalNominalTrajectory(
    std::vector<State>* const states,
    std::vector<Control>* const controls) {
  Eigen::Matrix<double, kStateNum, kStateNum> P = lqr_Q_;
  SystemMatrix A;
  InputMatrix B;
  Control control;

  // AERROR << "lqr_Q_: " << lqr_Q_;

  // Backward
  control << 0.0, 0.0;
  for (int i = num_of_knots_ - 2; i >= 0; --i) {
    vehicle_model_.DynamicsJacbian(goals_[i], control, &A, &B);
    Ks_[i] = (lqr_R_ + B.transpose() * P * B).inverse() * (B.transpose() * P * A);
    P = lqr_Q_ + A.transpose() * P * (A - B * Ks_[i]);
  }

  // Forward
  states->front() = start_state_;
  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    controls->at(i) = -Ks_[i] * (states->at(i) - goals_[i]);
    ClampControl(&(controls->at(i)));
    vehicle_model_.Dynamics(states->at(i), controls->at(i), &(states->at(i + 1)));
    // AERROR << "controls[" << i << "] = " << controls->at(i);
    // AERROR << "states[" << i << "] = " << states->at(i);
  }
}

void IlqrSolver::ClampControl(Control* const control) {
  (*control)(0, 0) = std::clamp((*control)(0, 0), 
      dynamic_constraint_.jerk_min(), dynamic_constraint_.jerk_max());
  (*control)(1, 0) = std::clamp((*control)(1, 0), 
      dynamic_constraint_.omega_min(), dynamic_constraint_.omega_max());
}

double IlqrSolver::TotalCost(
    const std::vector<State>& states,
    const std::vector<Control>& controls,
    const CorridorConstraints& corridor) {
    
  double objective_cost = ObjectiveCost(states, controls);
  double dynamics_cost = DynamicsCost(states, controls);
  double corridor_cost = CorridorCost(corridor);
  double cost = objective_cost + dynamics_cost + corridor_cost;
  AERROR << "cost, objective_cost , dynamics_cost, corridor_cost : "
         << cost  << " ," << objective_cost  << " ," << dynamics_cost  << " ," << corridor_cost;
  if (handle_lane_constraints_) {
    double lane_cost = LaneCost();
    cost += lane_cost;
  }
  return cost;
}

double IlqrSolver::ObjectiveCost(
    const std::vector<State>& states,
    const std::vector<Control>& controls) {
  double cost = 0.0;
  for (int i = 0; i < num_of_knots_; ++i) {
    State diff = states[i] - goals_[i];
    // AERROR << "state diff [" << i << "] = " << diff;
    cost += (diff.transpose() * ilqr_Q_ * diff)(0, 0);
  }

  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    cost += (controls[i].transpose() * ilqr_R_ * controls[i])(0, 0);
  }
  return cost;
}
    
double IlqrSolver::DynamicsCost(
    const std::vector<State>& states,
    const std::vector<Control>& controls) {
  double cost = 0.0;
  for (int i = 0; i < num_of_knots_; ++i) {
    // v
    cost += dynamic_barrier_.Value(-states[i](3, 0));
    cost += dynamic_barrier_.Value(states[i](3, 0) - dynamic_constraint_.v_max());
    // acc
    cost += dynamic_barrier_.Value(dynamic_constraint_.acc_min() - states[i](4, 0));
    cost += dynamic_barrier_.Value(states[i](4, 0) - dynamic_constraint_.acc_max());
    // Centripetal acceleration
    double radius = truck_config_.tractor_config().wheel_base() / std::tan(states[i](5, 0));
    double centri_acc = std::pow(states[i](3, 0), 2) / radius;
    cost += dynamic_barrier_.Value(-dynamic_constraint_.centripetal_acc_max() - centri_acc);
    cost += dynamic_barrier_.Value(centri_acc - dynamic_constraint_.centripetal_acc_max());
    // delta
    cost += dynamic_barrier_.Value(dynamic_constraint_.delta_min() - states[i](5, 0));
    cost += dynamic_barrier_.Value(states[i](5, 0) - dynamic_constraint_.delta_max());

    // AERROR << "1: " << dynamic_barrier_.Value(-states[i](3, 0));
    // AERROR << "2: " << dynamic_barrier_.Value(states[i](3, 0) - dynamic_constraint_.v_max());
    // AERROR << "3: " << dynamic_barrier_.Value(dynamic_constraint_.acc_min() - states[i](4, 0));
    // AERROR << "4: " << dynamic_barrier_.Value(states[i](4, 0) - dynamic_constraint_.acc_max());
    // AERROR << "5: " << dynamic_barrier_.Value(dynamic_constraint_.delta_min() - states[i](5, 0));
    // AERROR << "6: " << dynamic_barrier_.Value(states[i](5, 0) - dynamic_constraint_.delta_max());
  }

  for (int i = 0; i < num_of_knots_ - 1; ++i) {
    cost += control_barrier_.Value(dynamic_constraint_.jerk_min() - controls[i](0, 0));
    cost += control_barrier_.Value(controls[i](0, 0) - dynamic_constraint_.jerk_max());
    cost += control_barrier_.Value(dynamic_constraint_.omega_min() - controls[i](1, 0));
    cost += control_barrier_.Value(controls[i](1, 0) - dynamic_constraint_.omega_max());
    // AERROR << "7: " << control_barrier_.Value(dynamic_constraint_.jerk_min() - controls[i](0, 0));
    // AERROR << "8: " << control_barrier_.Value(controls[i](0, 0) - dynamic_constraint_.jerk_max());
    // AERROR << "9: " << control_barrier_.Value(dynamic_constraint_.omega_min() - controls[i](1, 0));
    // AERROR << "10: " << control_barrier_.Value(controls[i](1, 0) - dynamic_constraint_.omega_max());
  }

  return cost;
}

double IlqrSolver::CorridorCost(const CorridorConstraints& corridor) {
  double cost = 0.0;
  for (int i = 0; i < num_of_knots_; ++i) {
    for (int j = 0; j < num_of_disc_; ++j) {
      double x = envelope_circles_[i][j].x;
      double y = envelope_circles_[i][j].y;
      for (const auto& cons : corridor[i]) {
        // AERROR << "cons: " << cons;
        cost += corridor_barrier_.Value(cons[0] * x + cons[1] * y - cons[2]);
      }
    }
  }
  return cost;
}

double IlqrSolver::LaneCost() {
  double cost = 0.0;
  for (int i = 0; i < num_of_knots_; ++i) {
    for (int j = 0; j < num_of_disc_; ++j) {
      double x = envelope_circles_[i][j].x;
      double y = envelope_circles_[i][j].y;
      
      const Constraint& left_cons = envelope_circles_[i][j].left_lane_constraint;
      cost += lane_boundary_barrier_.Value(left_cons[0] * x + left_cons[1] * y - left_cons[2]);
      
      const Constraint& right_cons = envelope_circles_[i][j].right_lane_constraint;
      cost += lane_boundary_barrier_.Value(right_cons[0] * x + right_cons[1] * y - right_cons[2]);
    }
  }
  return cost;
}

void IlqrSolver::CalculateEnvelopeCircleInfo(
    const LaneConstraints& left_lane_constraints,
    const LaneConstraints& right_lane_constraints) {
  double length = truck_config_.tractor_config().length();
  double rear_hang = truck_config_.tractor_config().back_overhang_length();
  for (int i = 0; i < num_of_knots_; ++i) {
    for (int j = 0; j < num_of_disc_; ++j) {
      envelope_circles_[i][j].dx = 
          (length / num_of_disc_ * (j - 0.5) - rear_hang) * std::cos(states_[i](2, 0));
      envelope_circles_[i][j].dy = 
          (length / num_of_disc_* (j - 0.5) - rear_hang) * std::sin(states_[i](2, 0));
      envelope_circles_[i][j].x = 
          states_[i](0, 0) + envelope_circles_[i][j].dx;
      envelope_circles_[i][j].y = 
          states_[i](1, 0) + envelope_circles_[i][j].dy;
      if (handle_lane_constraints_) {
        envelope_circles_[i][j].left_lane_constraint = 
            FindNeastLaneSegmentConstraint(envelope_circles_[i][j].x, 
                                           envelope_circles_[i][j].y, 
                                           left_lane_constraints);      
        envelope_circles_[i][j].right_lane_constraint = 
            FindNeastLaneSegmentConstraint(envelope_circles_[i][j].x, 
                                           envelope_circles_[i][j].y, 
                                           right_lane_constraints);
      }
    }
  }
}

Constraint IlqrSolver::FindNeastLaneSegmentConstraint(
    const double x, 
    const double y, 
    const LaneConstraints& Lane_constraints) {
  double min_dis = std::numeric_limits<double>::max();
  int min_index = -1;
  int num_of_lane_seg = static_cast<int>(Lane_constraints.size());
  for (int i = 0; i < num_of_lane_seg; ++i) {
    double dis = Lane_constraints[i].second.DistanceTo(pnc::Vec2d(x, y));
    if (dis < min_dis) {
      min_dis = dis;
      min_index = i;
    }
  }
  return Lane_constraints[min_index].first;
}

void IlqrSolver::Jacbian(
    const int node_index,
    const State& state,
    const Control& control,
    const NodeConstraints& node_constraints,
    State* const jacbian_state, 
    Control* const jacbian_control) {
  *jacbian_state = Eigen::MatrixXd::Zero(kStateNum, 1);
  *jacbian_control = Eigen::MatrixXd::Zero(kControlNum, 1);

  ObjectiveJacbian(goals_[node_index], 
                   state, control, 
                   jacbian_state, jacbian_control);

  DynamicsJacbian(state, control, jacbian_state, jacbian_control);

  CorridorJacbian(node_index, node_constraints, jacbian_state);

  if (handle_lane_constraints_) {
    LaneJacbian(node_index, jacbian_state);
  }
}

void IlqrSolver::ObjectiveJacbian(
    const State& goal,
    const State& state,
    const Control& control,
    State* const jacbian_state, 
    Control* jacbian_control) {
  State diff = state - goal;
  *jacbian_state += 2.0 * ilqr_Q_ * diff;
  *jacbian_control += 2.0 * ilqr_R_ * control;
}

void IlqrSolver::DynamicsJacbian(
    const State& state,
    const Control& control,
    State* const jacbian_state, 
    Control* jacbian_control) {
  double wheel_base = truck_config_.tractor_config().wheel_base();
  double coe_v = 2.0 * std::tan(state(5, 0)) * state(3, 0) / wheel_base;
  double coe_delta = std::pow(state(3, 0), 2) / std::pow(std::cos(state(5, 0)), 2) / wheel_base;
  double centric_acc = std::pow(state(3, 0), 2) * std::tan(state(5, 0)) / wheel_base;

  *jacbian_state += dynamic_barrier_.Jacbian(0.0 - state(3, 0), {0.0, 0.0, 0.0, -1.0, 0.0, 0.0}) +
                    dynamic_barrier_.Jacbian(state(3, 0) - dynamic_constraint_.v_max(), {0.0, 0.0, 0.0, 1.0, 0.0, 0.0}) +
                
                    dynamic_barrier_.Jacbian(dynamic_constraint_.acc_min() - state(4, 0), {0.0, 0.0, 0.0, 0.0, -1.0, 0.0}) +
                    dynamic_barrier_.Jacbian(state(4, 0) - dynamic_constraint_.acc_max(), {0.0, 0.0, 0.0, 0.0, 1.0, 0.0}) +

                    dynamic_barrier_.Jacbian(-dynamic_constraint_.centripetal_acc_max() - centric_acc, {0.0, 0.0, 0.0, -coe_v, 0.0, -coe_delta}) +
                    dynamic_barrier_.Jacbian(centric_acc - dynamic_constraint_.centripetal_acc_max(), {0.0, 0.0, 0.0, coe_v, 0.0, coe_delta}) +
                    
                    dynamic_barrier_.Jacbian(dynamic_constraint_.delta_min() - state(5, 0), {0.0, 0.0, 0.0, 0.0, 0.0, -1.0}) +
                    dynamic_barrier_.Jacbian(state(5, 0) - dynamic_constraint_.delta_max(), {0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

  *jacbian_control += control_barrier_.Jacbian(dynamic_constraint_.jerk_min() - control(0, 0), {-1.0, 0.0}) +
                      control_barrier_.Jacbian(control(0, 0) - dynamic_constraint_.jerk_max(), {1.0, 0.0}) +
                      control_barrier_.Jacbian(dynamic_constraint_.omega_min() - control(1, 0), {0.0, -1.0}) +
                      control_barrier_.Jacbian(control(1, 0) - dynamic_constraint_.omega_max(), {0.0, 1.0});
}

void IlqrSolver::CorridorJacbian(
    const int node_index,
    const NodeConstraints& node_constraints,
    State* const jacbian_state) {
  for (int i = 0; i < num_of_disc_; ++i) {
    double dx = envelope_circles_[node_index][i].dx;
    double dy = envelope_circles_[node_index][i].dy;
    double x = envelope_circles_[node_index][i].x;
    double y = envelope_circles_[node_index][i].y;
    for (const auto& cons : node_constraints) {
      *jacbian_state += 
          corridor_barrier_.Jacbian(cons[0] * x + cons[1] * y - cons[2], 
                                    {cons[0], cons[1], -cons[0] * dy + cons[1] * dx, 0.0, 0.0, 0.0});
    }
  }
}

void IlqrSolver::LaneJacbian(
    const int node_index,
    State* const jacbian_state) {
  for (int i = 0; i < num_of_disc_; ++i) {
    double dx = envelope_circles_[node_index][i].dx;
    double dy = envelope_circles_[node_index][i].dy;
    double x = envelope_circles_[node_index][i].x;
    double y = envelope_circles_[node_index][i].y;

    const Constraint& left_cons = 
        envelope_circles_[node_index][i].left_lane_constraint;
    *jacbian_state += 
        lane_boundary_barrier_.Jacbian(left_cons[0] * x + left_cons[1] * y - left_cons[2], 
                                       {left_cons[0], left_cons[1], -left_cons[0] * dy + left_cons[1] * dx, 0.0, 0.0, 0.0});
      
    const Constraint& right_cons =
        envelope_circles_[node_index][i].right_lane_constraint;
    *jacbian_state += 
        lane_boundary_barrier_.Jacbian(right_cons[0] * x + right_cons[1] * y - right_cons[2], 
                                       {right_cons[0], right_cons[1], -right_cons[0] * dy + right_cons[1] * dx, 0.0, 0.0, 0.0});
  }
}

void IlqrSolver::Hessian(
    const int node_index,
    const State& state,
    const Control& control,
    const NodeConstraints& node_constraints,
    Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
    Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control) {
  *hessian_state = Eigen::MatrixXd::Zero(kStateNum, kStateNum);
  *hessian_control = Eigen::MatrixXd::Zero(kControlNum, kControlNum);

  ObjectiveHessian(state, control, hessian_state, hessian_control);
  DynamicsHessian(state, control, hessian_state, hessian_control);
  CorridorHessian(node_index, node_constraints, hessian_state);
  if (handle_lane_constraints_) {
    LaneHessian(node_index, hessian_state);
  } 
}

void IlqrSolver::ObjectiveHessian(
    const State& state,
    const Control& control,
    Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
    Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control) {
  (void)state;
  (void)control;
  *hessian_state += 2.0 * ilqr_Q_;
  *hessian_control += 2.0 * ilqr_R_;
}

void IlqrSolver::DynamicsHessian(
    const State& state,
    const Control& control,
    Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
    Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control) {
  double wheel_base = truck_config_.tractor_config().wheel_base();
  double coe_v = 2.0 * std::tan(state(5, 0)) * state(3, 0) / wheel_base;
  double coe_delta = std::pow(state(3, 0), 2) / std::pow(std::cos(state(5, 0)), 2) / wheel_base;
  double centric_acc = std::pow(state(3, 0), 2) * std::tan(state(5, 0)) / wheel_base;

  hessian_centric_acc_(3, 3) = 2.0 * std::tan(state(5, 0)) / wheel_base;
  hessian_centric_acc_(3, 5) = 2.0 * state(3, 0) / std::pow(std::cos(state(5, 0)), 2) / wheel_base;
  hessian_centric_acc_(5, 3) = hessian_centric_acc_(3, 5);
  hessian_centric_acc_(5, 5) = 2.0 * std::pow(state(3, 0), 2) * std::tan(state(5, 0)) / std::pow(std::cos(state(5, 0)), 2) / wheel_base;

  *hessian_state += dynamic_barrier_.Hessian(0.0 - state(3, 0), {0.0, 0.0, 0.0, -1.0, 0.0, 0.0}) +
                    dynamic_barrier_.Hessian(state(3, 0) - dynamic_constraint_.v_max(), {0.0, 0.0, 0.0, 1.0, 0.0, 0.0}) +
                
                    dynamic_barrier_.Hessian(dynamic_constraint_.acc_min() - state(4, 0), {0.0, 0.0, 0.0, 0.0, -1.0, 0.0}) +
                    dynamic_barrier_.Hessian(state(4, 0) - dynamic_constraint_.acc_max(), {0.0, 0.0, 0.0, 0.0, 1.0, 0.0}) +

                    dynamic_barrier_.Hessian(-dynamic_constraint_.centripetal_acc_max() - centric_acc, {0.0, 0.0, 0.0, -coe_v, 0.0, -coe_delta}, -hessian_centric_acc_) +
                    dynamic_barrier_.Hessian(centric_acc - dynamic_constraint_.centripetal_acc_max(), {0.0, 0.0, 0.0, coe_v, 0.0, coe_delta}, hessian_centric_acc_) +
                    
                    dynamic_barrier_.Hessian(dynamic_constraint_.delta_min() - state(5, 0), {0.0, 0.0, 0.0, 0.0, 0.0, -1.0}) +
                    dynamic_barrier_.Hessian(state(5, 0) - dynamic_constraint_.delta_max(), {0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

  *hessian_control += control_barrier_.Hessian(dynamic_constraint_.jerk_min() - control(0, 0), {-1.0, 0.0}) +
                      control_barrier_.Hessian(control(0, 0) - dynamic_constraint_.jerk_max(), {1.0, 0.0}) +
                      control_barrier_.Hessian(dynamic_constraint_.omega_min() - control(1, 0), {0.0, -1.0}) +
                      control_barrier_.Hessian(control(1, 0) - dynamic_constraint_.omega_max(), {0.0, 1.0});
}

void IlqrSolver::CorridorHessian(
    const int node_index,
    const NodeConstraints& node_constraints,
    Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state) {
  for (int i = 0; i < num_of_disc_; ++i) {
    double dx = envelope_circles_[node_index][i].dx;
    double dy = envelope_circles_[node_index][i].dy;
    double x = envelope_circles_[node_index][i].x;
    double y = envelope_circles_[node_index][i].y;

    for (const auto& cons : node_constraints) {
      ddx_(2, 2) = -cons[0] * dx - cons[1] * dy;
      *hessian_state += 
          corridor_barrier_.Hessian(cons[0] * x + cons[1] * y - cons[2], 
                                    {cons[0], cons[1], -cons[0] * dy + cons[1] * dx, 0.0, 0.0, 0.0}, 
                                    ddx_);
    }
  }
}

void IlqrSolver::LaneHessian(
    const int node_index,
    Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state) {
  for (int i = 0; i < num_of_disc_; ++i) {
    double dx = envelope_circles_[node_index][i].dx;
    double dy = envelope_circles_[node_index][i].dy;
    double x = envelope_circles_[node_index][i].x;
    double y = envelope_circles_[node_index][i].y;

    const Constraint& left_cons = 
        envelope_circles_[node_index][i].left_lane_constraint;
    ddx_(2, 2) = -left_cons[0] * dx - left_cons[1] * dy;
    *hessian_state += 
        lane_boundary_barrier_.Hessian(left_cons[0] * x + left_cons[1] * y - left_cons[2], 
                                       {left_cons[0], left_cons[1], -left_cons[0] * dy + left_cons[1] * dx, 0.0, 0.0, 0.0}, 
                                       ddx_);
      
    const Constraint& right_cons = 
        envelope_circles_[node_index][i].right_lane_constraint;
    ddx_(2, 2) = -right_cons[0] * dx - right_cons[1] * dy;
    *hessian_state += 
        lane_boundary_barrier_.Hessian(right_cons[0] * x + right_cons[1] * y - right_cons[2], 
                                       {right_cons[0], right_cons[1], -right_cons[0] * dy + right_cons[1] * dx, 0.0, 0.0, 0.0}, 
                                       ddx_);
  }
}

}  // namespace planning
}  // namespace deepway