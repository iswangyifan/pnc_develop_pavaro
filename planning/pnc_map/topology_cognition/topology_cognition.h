/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_TOPOLOGY_COGNITION_TOPOLOGY_COGNITION_H_
#define PNC_MAP_TOPOLOGY_COGNITION_TOPOLOGY_COGNITION_H_

#include <list>
#include <string>
#include <vector>

#include "pnc_map_config.pb.h"
#include "pnc_map/reference_line.h"

namespace deepway {
namespace planning {

class TopologyCognition {
 public:
  TopologyCognition() = default;

  bool Init(const TopologyCognitionConfig& config);

  bool Process(const std::list<ReferenceLine>& reference_lines);

 private:
  void SortReferencePoints(
      const std::list<ReferenceLine>& reference_lines);

  void CalculateOverlapArea(
    const std::list<ReferenceLine>& reference_lines,
    const int line_1, const double s_1,
    const int line_2, const double s_2);

  void CalculateXRange(
      double* const x_min, double* const x_max);

  bool IsXinRange(const int line_index, const double x);

 private:
  TopologyCognitionConfig config_;
  
  std::vector<std::string> ids_;
  std::vector<std::vector<pnc::PathPoint>> sorted_reference_lines_;
  int num_of_reference_lines_ = 0;

};

}  // namespace planning
}  // namespace deepway

#endif // PNC_MAP_TOPOLOGY_COGNITION_TOPOLOGY_COGNITION_H_