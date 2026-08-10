/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PLANNING_INTERNAL_STITCHING_FRENET_L_HISTORY_H_
#define PLANNING_COMMON_PLANNING_INTERNAL_STITCHING_FRENET_L_HISTORY_H_

#include <string>
#include <vector>

namespace deepway {
namespace planning {

class DiscretizedTrajectory;
class PathData;

// Owns the Frenet l samples of the latest successfully selected path. The
// samples are keyed by absolute planning time so the trajectory stitcher can
// recover the matching state without projecting the stitching point onto the
// current reference line again.
class StitchingFrenetLHistory {
 public:
  // Replaces the history with Frenet l samples extracted from the selected
  // trajectory. Returns false and clears the history if extraction fails.
  bool UpdateFromTrajectory(const std::string& reference_line_id,
                            double planning_timestamp,
                            const DiscretizedTrajectory& trajectory,
                            const PathData& path_data);

  bool Query(const std::string& reference_line_id,
             double absolute_time, double* l) const;

  void Clear();

  bool valid() const {
    return valid_;
  }

 private:
  struct Sample {
    double absolute_time = 0.0;
    double l = 0.0;
  };

  bool CommitSamples(const std::string& reference_line_id,
                     std::vector<Sample> samples);

  std::string reference_line_id_;
  std::vector<Sample> samples_;
  bool valid_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_COMMON_PLANNING_INTERNAL_STITCHING_FRENET_L_HISTORY_H_
