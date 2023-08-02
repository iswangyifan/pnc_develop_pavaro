/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_GFLAGS_GLOBAL_GFLAGS_H_
#define COMMON_GFLAGS_GLOBAL_GFLAGS_H_

#include "gflags/gflags.h"

namespace deepway {
namespace pnc {

DECLARE_string(truck_config_file);

DECLARE_string(hdmap_config_file);

}  // namespace pnc
}  // namespace deepway

DECLARE_bool(use_sim_time);

#endif  // COMMON_GFLAGS_GLOBAL_GFLAGS_H_
