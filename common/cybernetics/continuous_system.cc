#include "common/cybernetics/continuous_system.h"
#include "common/logger/logger.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wmisleading-indentation"
#include <boost/numeric/odeint.hpp>
#pragma GCC diagnostic pop

namespace deepway {
namespace pnc {

ContinuousTimeSystem::ContinuousTimeSystem() {}

void ContinuousTimeSystem::init_model(const ModelFunction &state_model,
                                      const ModelFunction &output_model) {
  SystemModel::init_model(state_model, output_model);
}

void ContinuousTimeSystem::init_model(const StateSpace &state_space) {
  SystemModel::init_model(state_space);
}

// continuous time siso lti, num[b_m, b_(m-1), ..., b_0]: b_m s^m + b_(m-1)
// s^(m-1) + ... + b_0,
//    den[a_n, a_(n-1), ... , a_0]: a_n s^n + a_(n-1) s^(n-1) + ... + a_0
void ContinuousTimeSystem::init_model(
    const TransferFunction &transfer_function) {
  VecType num = transfer_function.numerator;
  VecType den = transfer_function.denominator;
  if (!(num.size() > 0 && den.size() > 0)) {
    AERROR << "num den size less than zero !";
  };
  if (!(fabs(den(0)) > std::numeric_limits<double>::epsilon())) {
    AERROR << "den(0) less than zero !";
  };

  VecType numerator = num / den(0);
  VecType denominator = den / den(0);
  size_t dim_states = denominator.size() - 1;
  double direct_gain = 0.0;
  if (numerator.size() == denominator.size()) {
    direct_gain = numerator(0);
    VecType tmp = numerator - direct_gain * denominator;
    numerator = tmp.bottomRows(tmp.size() - 1);
  }

  ModelFunction state_model = nullptr;
  if (dim_states > 0) {
    state_model = std::bind(&ContinuousTimeSystem::tf_state_function,
                            std::placeholders::_1, std::placeholders::_2,
                            numerator, denominator);
  }
  ModelFunction output_model =
      std::bind(&ContinuousTimeSystem::tf_output_function,
                std::placeholders::_1, std::placeholders::_2, direct_gain);
  SystemModel::init_model(state_model, output_model);
  SystemModel::init_states(VecType::Zero(dim_states));
}

const VecType &ContinuousTimeSystem::update_states(const VecType &input,
                                                   double step) {
  typedef std::vector<double> StdVector;
  boost::numeric::odeint::runge_kutta4<StdVector> stepper;
  auto lmd = [&](const StdVector &state, StdVector &dxdt, double t) {
    (void)t;
    VecType eig_dxdt = _state_model(stdvec_2_eigvec(state), input);
    eig_dxdt = constrain_in_boundary(eig_dxdt, _boundary.lower_diff_states,
                                     _boundary.upper_diff_states);
    dxdt = eigvec_2_stdvec(eig_dxdt);
  };
  StdVector std_states = eigvec_2_stdvec(_states);
  stepper.do_step(lmd, std_states, 0.0, step);
  _states = stdvec_2_eigvec(std_states);
  _states = constrain_in_boundary(_states, _boundary.lower_states,
                                  _boundary.upper_states);
  return _states;
}

VecType ContinuousTimeSystem::tf_state_function(const VecType &states,
                                                const VecType &input,
                                                const VecType &numerator,
                                                const VecType &denominator) {
  size_t n = states.size();
  VecType derivatives_states = -states(0) * denominator.bottomRows(n);
  derivatives_states.bottomRows(numerator.size()) += input(0) * numerator;
  for (size_t i = 0; i < n - 1; ++i) {
    derivatives_states(i) += states(i + 1);
  }
  return derivatives_states;
}

VecType ContinuousTimeSystem::tf_output_function(const VecType &states,
                                                 const VecType &input,
                                                 double direct_gain) {
  VecType output = direct_gain * input;
  if (states.size() > 0) {
    output(0) += states(0);
  }
  return output;
}

}  // namespace pnc
}  // namespace deepway
