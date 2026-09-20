/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_

#include <string>

#include "common/config/safety_guardian_config.h"
#include "stanley_controller_conf.pb.h"
#include "virtual_scene.pb.h"

namespace deepway {
namespace safety_guardian {

bool LoadSafetyGuardianConfig(const std::string& file_path,
                              SafetyGuardianConfig* config,
                              std::string* error_message);

// Overwrite tractor/trailer body sizes from TruckConfigProvider
// (configs/common/truck_config.pb.txt). Conf values stay as fallback when the
// truck file is missing or a field is unset.
void ApplyTruckConfigGeometry(SafetyGuardianConfig* config);

// Load StanleyControllerConf from pb.txt. Relative `stanley_file` is resolved
// against the directory of `guardian_conf_path`.
bool LoadStanleyControllerConf(
    const std::string& guardian_conf_path, const std::string& stanley_file,
    deepway::control::StanleyControllerConf* conf, std::string* error_message);

bool LoadVirtualSceneLibrary(
    const std::string& guardian_conf_path, const std::string& library_file,
    VirtualSceneLibrary* library, std::string* error_message);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_LOADER_H_
