/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MASS_IDENTIFICATION_H_
#define CONTROL_TASKS_MASS_IDENTIFICATION_H_

#include "common/filter/mean_filter.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {
class MassIdentification : public Task {
 public:
  MassIdentification(
      const pnc::TaskConfig& config,
      const std::shared_ptr<DependencyInjector>& injector);
  ~MassIdentification();
  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  MassIdentificationConfig config_;
  pnc::TruckConfig truck_param_;

  double tractor_mass_min_limit_ = 0.0;          // tractor min mass
  double tractor_mass_max_limit_ = 0.0;          // tractor max mass
  double tractor_trailer_mass_min_limit_ = 0.0;  // tractor + empty trailer
  double tractor_trailer_mass_max_limit_ = 0.0;  // tractor +  full trailer

  pnc::MeanFilter mass_mean_filter_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MASS_IDENTIFICATION_H_