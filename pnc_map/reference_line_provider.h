/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_REFERENCE_LINE_PROVIDER_H_
#define PNC_MAP_REFERENCE_LINE_PROVIDER_H_

#include <list>
#include <queue>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/QR>

#include "pnc_map/lane_process/lane_process.h"
#include "em_lane.pb.h"

namespace deepway {
namespace pnc_map {

class ReferenceLineProvider {
 public:
  ReferenceLineProvider() = default;
  ~ReferenceLineProvider() = default;

  bool Start() { return false; }

  void Stop() {}

  bool CreateReferenceLines(const std::shared_ptr<pnc::EmLanes>& em_lines,
                            const pnc::LocalizePose& pnc_loc,
                            std::list<ReferenceLine>* reference_lines);

  double time_delay_ms() {
    return time_delay_ms_;
  }

  void SetScenarioType(const pnc::ScenarioType& scenario_type) {
    lane_process_.SetScenarioType(scenario_type);
  }

 private:
  pnc::TruckState truck_state_;
  std::list<ReferenceLine> reference_lines_;
  std::queue<std::list<ReferenceLine>> reference_lines_history_;
  LaneProcess lane_process_;
  double time_delay_ms_;
};

}  // namespace pnc_map
}  // namespace deepway

#endif  // PNC_MAP_REFERENCE_LINE_PROVIDER_H_