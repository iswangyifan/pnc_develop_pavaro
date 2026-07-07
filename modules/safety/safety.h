/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_SAFETY_H_
#define SAFETY_SAFETY_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "eaes_controller.h"
#include "elk_controller.h"
#include "lat_safety.h"
#include "locp_controller.h"
#include "lon_safety.h"
#include "safety_arbitrator.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class Safety {
 public:
  Safety() = default;
  ~Safety() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

 private:
  bool CheckInput();
  void FillHeader(pnc::SafetyOutput* const safety);

  bool IsHNPStatusReady();

  void InformationStatistics(pnc::SafetyOutput* const safety);

 private:
  uint32_t sequence_num_ = 0;
  LocalView local_view_;

  LonSafety lon_safety_;
  // LatSafety lat_safety_;
  // ElkController elk_;

  LocpController locp_;
  EaesController eaes_;
  SafetyArbitrator safety_arbitrator_;

  pnc::SafetyOutput::RiskLevel last_risk_level_ = pnc::SafetyOutput::NO_RISK;
  // pnc::SafetyOutput::RiskType last_risk_type_ =
  // pnc::SafetyOutput::NO_RISK_TYPE;

  uint32_t lon_safety_warning_count_ = 0;
  uint32_t lon_safety_control_count_ = 0;

  uint32_t lat_safety_warning_count_ = 0;
  uint32_t lat_safety_control_count_ = 0;
  bool eAES_active_flg = false;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_SAFETY_H_