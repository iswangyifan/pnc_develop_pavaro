/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_

#include <string>

#include "common/config/safety_guardian_config.h"

namespace deepway {
namespace safety_guardian {

bool LoadSafetyGuardianConfig(const std::string& file_path,
                              SafetyGuardianConfig* config,
                              std::string* error_message);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_
