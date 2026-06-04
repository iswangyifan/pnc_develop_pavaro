/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "eaes_controller.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

bool EaesController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "Enhanced Automatic Emergency Steering init error. ";
    return false;
  }
  AINFO << "eAES init success. ";
  return true;
}

bool EaesController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  ADEBUG << "sequence number: " << safety->header().sequence_num();
  AINFO << "eAES process. ";
  return true;
}

}  // namespace safety
}  // namespace deepway
