/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mass_identification.h"

namespace deepway {
namespace control {

MassIdentification::MassIdentification(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

MassIdentification::~MassIdentification() {}

bool MassIdentification::Init(const pnc::TaskConfig& config) {
  config_ = config.mass_identification_config();
  // ADEBUG << "[MassIdentification] MassIdentificationConfig: "
  //        << config_.ShortDebugString();

  // ADEBUG << "[MassIdentification] load vehicle config.";
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  tractor_mass_min_limit_ = truck_param_.tractor_config()
                                .tractor_mass_min_limit();  // tractor min mass
  tractor_mass_max_limit_ = truck_param_.tractor_config()
                                .tractor_mass_max_limit();  // tractor max mass
  tractor_trailer_mass_min_limit_ =
      truck_param_.trailer_config()
          .tractor_trailer_mass_min_limit();  // tractor + empty trailer
  tractor_trailer_mass_max_limit_ =
      truck_param_.trailer_config().tractor_trailer_mass_max_limit();  //

  // mean filter
  if (config_.enable_mass_filter()) {
    mass_mean_filter_ = pnc::MeanFilter(config_.mass_filter_window_size());
  }

  // ADEBUG << "[MassIdentification] Init success";
  return true;
}

bool MassIdentification::Execute(const LocalView& local_view,
                                 ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();
  auto debug = cmd->mutable_debug()->mutable_mass_identification_debug();
  debug->Clear();

  double vehicle_mass =
      (tractor_mass_min_limit_ + tractor_mass_max_limit_) / 2.0;

  if (!config_.enable_mass_identification_task()) {
    ADEBUG << "[MassIdentification] skip mass identification task by config.";
    injector_->set_vehicle_mass(vehicle_mass);
    return true;
  }

  // add mass identification process...

  if (config_.enable_mass_filter()) {
    vehicle_mass = mass_mean_filter_.Update(vehicle_mass);
  }

  if (pnc::TruckStateProvider::is_trailer_jointed()) {
    vehicle_mass = pnc::Clamp(vehicle_mass, tractor_trailer_mass_min_limit_,
                              tractor_trailer_mass_max_limit_);
    // ADEBUG << "[MassIdentification] tractor and tailer. ";
  } else {
    vehicle_mass = pnc::Clamp(vehicle_mass, tractor_mass_min_limit_,
                              tractor_mass_max_limit_);
    // ADEBUG << "[MassIdentification] only tractor. ";
  }
  injector_->set_vehicle_mass(vehicle_mass);
  // ADEBUG << "[MassIdentification] vehicle_mass: " << vehicle_mass;

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void MassIdentification::Reset() {}

}  // namespace control

}  // namespace deepway