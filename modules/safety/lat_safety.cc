/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "lat_safety.h"

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

bool LatSafety::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat safety init error. ";
    return false;
  }
  return true;
}

bool LatSafety::Process(const LocalView& local_view,
                        pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  ADEBUG << safety->header().sequence_num();
  AINFO << "lat safety process. ";
  return true;
}

}  // namespace safety
}  // namespace deepway
