/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_REFERENCE_LINE_PROVIDER_H_
#define PNC_MAP_REFERENCE_LINE_PROVIDER_H_

#include <list>
#include <queue>

#include "pnc_map/reference_line.h"
#include "truck_state.pb.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc_map {

class ReferenceLineProvider {
 public:
  ReferenceLineProvider() = default;
  ~ReferenceLineProvider() = default;

  // void UpdateTruckState(const pnc::TruckState& truck_state);

  bool Start() {}

  void Stop() {}

  bool CreateReferenceLines(
      const pnc::TruckState& truck_state, 
      std::list<ReferenceLine>* reference_lines) {
    // for debug
    ReferenceLine ref_line;
    reference_lines->push_back(ref_line);
    return true;
  }

 private:
  pnc::TruckState truck_state_;
  std::list<ReferenceLine> reference_lines_;
  std::queue<std::list<ReferenceLine>> reference_lines_history_;
};

} // namespace pnc_map
} // namespace deepway

#endif // PNC_MAP_REFERENCE_LINE_PROVIDER_H_