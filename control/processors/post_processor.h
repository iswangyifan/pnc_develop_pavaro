/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef CONTROL_PROCESSORS_POST_PROCESSOR_H_
#define CONTROL_PROCESSORS_POST_PROCESSOR_H_

#include <memory>

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "control.pb.h"
#include "control/common/control_gflags.h"
#include "control/common/dependency_injector.h"
#include "control/common/local_view.h"
#include "control_config.pb.h"

namespace deepway {
namespace control {

class PostProcessor {
 public:
  bool Init(const PostProcessorConfig& control_conf);
  bool Init(const PostProcessorConfig& control_conf,
            const std::shared_ptr<DependencyInjector>& injector);
  bool Proc(const LocalView& local_view, ControlCommand* control_command);

  void ControlVisualization(ControlCommand* const control_command);

 private:
  PostProcessorConfig control_conf_;
  pnc::TruckConfig truck_param_;
  std::shared_ptr<DependencyInjector> injector_;

  double pre_steering_target_ = 0.0;
  bool first_frame_ = true;

  int32_t control_count_ = 0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_PROCESSORS_POST_PROCESSOR_H_