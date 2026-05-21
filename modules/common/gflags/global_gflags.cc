/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/gflags/global_gflags.h"

// namespace deepway {
// namespace pnc {

DEFINE_string(truck_config_file, "pnc/configs/common/truck_config.pb.txt", "truck config file.");

DEFINE_string(occ_config_file, "pnc/configs/common/occ_config.pb.txt", "occ config file.");

DEFINE_bool(enable_rviz_planning_debug, false, "Enable rviz planning debug?");

DEFINE_string(hdmap_config_file, "pnc/configs/pnc_map/hdmap/Town01.osm", "hdmap config file.");

DEFINE_bool(use_sim_time, false, "use ros sim time.");

DEFINE_bool(use_utm_coordinate, false, "use utm coordinate.");

// }  // namespace pnc
// }  // namespace deepway