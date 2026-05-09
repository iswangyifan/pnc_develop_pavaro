/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LON_SAFETY_H_
#define SAFETY_LON_SAFETY_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class LonSafety {
 public:
  LonSafety() = default;
  ~LonSafety() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

 private:
  bool CheckObsSafety(pnc::SafetyOutput* const safety);
  bool CheckOccSafety(pnc::SafetyOutput* const safety);

 private:
  SafetyConfig config_;
  LocalView local_view_;

  double occ_lon_distance_ = 1000.0;
  double occ_lat_distance_ = 10.0;

  uint32_t occ_warning_seq_ = 0;
  uint32_t occ_control_seq_ = 0;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LON_SAFETY_H_
