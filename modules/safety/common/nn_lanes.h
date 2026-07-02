/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_NN_LANES_H_
#define SAFETY_COMMON_NN_LANES_H_

#include <vector>

namespace deepway {
namespace safety {

struct NnLanePoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct NnLaneLine {
  int id = -1;
  int laneline_type = 0;
  double confidence = 0.0;
  std::vector<NnLanePoint> points;
  bool valid = false;
};

struct NnLanes {
  double timestamp_sec = 0.0;
  std::vector<NnLaneLine> lanelines;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_NN_LANES_H_
