/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/truck_config/truck_config_provider.h"

#include "common/gflags/global_gflags.h"
#include "common/file/file.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

bool TruckConfigProvider::is_init_ = false;
TruckConfig TruckConfigProvider::truck_config_;

void TruckConfigProvider::Init() {
  bool status = File::GetProtoConfig<TruckConfig>(FLAGS_truck_config_file, &truck_config_);
  AINFO << "Truck Config file: " << FLAGS_truck_config_file;
  AINFO << truck_config_.DebugString();
  if (status) {
    is_init_ = true;
  } else {
    AERROR << "Truck Config File load failed!";
  }
}

const TruckConfig& TruckConfigProvider::GetConfig() {
  if (!is_init_) {
    Init();
  }
  return truck_config_;
}

} // namespace pnc
} // namespace deepway