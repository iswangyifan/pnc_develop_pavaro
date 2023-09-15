/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_PROCESSORS_PRE_PROCESSOR_H_
#define CONTROL_PROCESSORS_PRE_PROCESSOR_H_

#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "control.pb.h"
#include "control/common/control_gflags.h"
#include "control/common/dependency_injector.h"
#include "control/common/local_view.h"
#include "control_config.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace control {

class PreProcessor {
 public:
  PreProcessor() = default;
  ~PreProcessor() = default;
  bool Init(const PreProcessorConfig& control_conf);
  bool Init(const PreProcessorConfig& control_conf,
            const std::shared_ptr<DependencyInjector>& injector);
  void Proc(LocalView* local_view, ControlCommand* const cmd);

 private:
  bool CheckTimestamp(const LocalView* local_view);

 private:
  std::shared_ptr<DependencyInjector> injector_;
  PreProcessorConfig control_conf_;
  pnc::LocalizePose last_localize_pose_;
  double last_timestamp_ = 0.0;

  int planning_sequence_num_ = -1;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_PROCESSORS_PRE_PROCESSOR_H_