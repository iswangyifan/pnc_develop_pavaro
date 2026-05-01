/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LAT_SAFETY_H_
#define SAFETY_LAT_SAFETY_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class LatSafety {
 public:
  LatSafety() = default;
  ~LatSafety() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(
    const LocalView& local_view, 
    pnc::SafetyOutput* const safety);

 private:
  SafetyConfig config_;
  LocalView local_view_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LAT_SAFETY_H_
