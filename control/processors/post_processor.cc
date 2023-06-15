/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/post_processor.h"

namespace deepway {
namespace control {

// void LpfCoefficients(const double ts, const double cutoff_freq,
//                      std::vector<double>* denominators,
//                      std::vector<double>* numerators) {
//   denominators->clear();
//   numerators->clear();
//   denominators->reserve(3);
//   numerators->reserve(3);

//   double wa = 2.0 * M_PI * cutoff_freq;  // Analog frequency in rad/s
//   double alpha = wa * ts / 2.0;          // tan(Wd/2), Wd is discrete
//   frequency double alpha_sqr = alpha * alpha; double tmp_term =
//   std::sqrt(2.0) * alpha + alpha_sqr; double gain = alpha_sqr / (1.0 +
//   tmp_term);

//   denominators->push_back(1.0);
//   denominators->push_back(2.0 * (alpha_sqr - 1.0) / (1.0 + tmp_term));
//   denominators->push_back((1.0 - std::sqrt(2.0) * alpha + alpha_sqr) /
//                           (1.0 + tmp_term));

//   numerators->push_back(gain);
//   numerators->push_back(2.0 * gain);
//   numerators->push_back(gain);
// }

bool PostProcessor::Init(const PostProcessorConfig& control_conf) {
  control_conf_ = control_conf;

  AINFO << "PostProcessor::Init Success.";
  return true;
}

bool PostProcessor::Init(const PostProcessorConfig& control_conf,
                         const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  return Init(control_conf);
  return true;
}

bool PostProcessor::Proc(ControlCommand* control_command) {
  if (injector_->estop()) {
    AERROR << "estop control command !";
    // // set Estop command
    // control_command->set_speed(0);
    // control_command->set_throttle(0);
    // control_command->set_brake(control_conf_.soft_estop_brake());
    // control_command->set_gear_location(Chassis::GEAR_DRIVE);
    // //
    // control_command.mutable_header()->mutable_status()->set_msg(injector_->estop_reason());
  }


  // // set headers...

  return true;
}


}  // namespace control
}  // namespace deepway