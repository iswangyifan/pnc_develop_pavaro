/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_PROCESSORS_PRE_PROCESSOR_H_
#define CONTROL_PROCESSORS_PRE_PROCESSOR_H_

#include "control/common/local_view.h"
#include "control/common/dependency_injector.h"
#include "control_config.pb.h"
#include "control/common/control_gflags.h"

namespace deepway {
namespace control {

class PreProcessor {
 public:
  PreProcessor() = default;
  ~PreProcessor() = default;
  bool Init(const ControlConfig& control_conf);
  bool Init(const ControlConfig& control_conf,
            const std::shared_ptr<DependencyInjector>& injector);
  void Proc(LocalView* local_view);
  
 private:
  bool CheckInput(LocalView* local_view);
  bool CheckTimestamp(const LocalView* local_view);

 public:
  bool estop_ = false;
  std::string estop_reason_;

 private:
  std::shared_ptr<DependencyInjector> injector_;
  ControlConfig control_conf_;
};

} // namespace control
} // namespace deepway

#endif // CONTROL_PROCESSORS_PRE_PROCESSOR_H_