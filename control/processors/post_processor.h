/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef CONTROL_PROCESSORS_POST_PROCESSOR_H_
#define CONTROL_PROCESSORS_POST_PROCESSOR_H_

#include "control/common/local_view.h"
#include "control.pb.h"
#include "control_config.pb.h"
#include "control/common/dependency_injector.h"
#include "control/common/control_gflags.h"


namespace deepway {
namespace control {

class PostProcessor {
 public:
  bool Init(const ControlConfig& control_conf);
  bool Init(const ControlConfig& control_conf,
            const std::shared_ptr<DependencyInjector>& injector);
  bool Proc(ControlCommand* control_command);

 private:
  ControlConfig control_conf_;
  std::shared_ptr<DependencyInjector> injector_;

};

} // namespace control
} // namespace deepway

#endif // CONTROL_PROCESSORS_POST_PROCESSOR_H_