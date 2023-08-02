/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/gflags/global_gflags.h"

namespace deepway {
namespace pnc {

DEFINE_string(truck_config_file, "pnc/configs/common/truck_config.pb.txt", "truck config file.");

DEFINE_string(hdmap_config_file, "pnc/configs/pnc_map/hdmap/Town01.osm", "hdmap config file.");

}  // namespace pnc
}  // namespace deepway

DEFINE_bool(use_sim_time, true, "use sim time flag.");