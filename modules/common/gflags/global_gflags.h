/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_GFLAGS_GLOBAL_GFLAGS_H_
#define COMMON_GFLAGS_GLOBAL_GFLAGS_H_

#include "gflags/gflags.h"

// namespace deepway {
// namespace pnc {

DECLARE_string(truck_config_file);

DECLARE_string(occ_config_file);

DECLARE_bool(enable_rviz_planning_debug);

DECLARE_string(hdmap_config_file);

DECLARE_bool(use_sim_time);

DECLARE_bool(use_utm_coordinate);

// }  // namespace pnc
// }  // namespace deepway

#endif  // COMMON_GFLAGS_GLOBAL_GFLAGS_H_
