/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_FRENET_FIT_SHADOW_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_FRENET_FIT_SHADOW_H_

#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/debug/frenet_fit_debug.h"
#include "common/types/ego_state.h"
#include "common/world/frenet_lateral_decay.h"

namespace deepway {
namespace safety_guardian {

struct FrenetFitReference {
  struct Segment {
    double length = 0.0;
    double tx = 0.0;
    double ty = 0.0;
    double min_x = 0.0;
    double max_x = 0.0;
    double min_y = 0.0;
    double max_y = 0.0;
  };
  struct Block {
    std::size_t begin = 0;
    std::size_t end = 0;
    double min_x = 0.0;
    double max_x = 0.0;
    double min_y = 0.0;
    double max_y = 0.0;
  };
  std::string id;
  std::string type;
  double timestamp_sec = 0.0;
  std::vector<FrenetFitPoint> points;
  std::vector<Segment> segments;
  std::vector<Block> blocks;
  double crop_rear_m = std::numeric_limits<double>::infinity();
  double crop_front_m = std::numeric_limits<double>::infinity();
  double s_offset = 0.0;
  std::vector<FrenetFitPoint> full_points;
};

// Stateful reference/ROI/heading hysteresis. History supplies path geometry;
// native speed supplies the time parameterization of collision prediction.
// max_heading_diff_rad < 0 disables the heading gate. A misaligned target
// returns to Frenet after staying below heading_resume_rad for
// heading_resume_hold_sec (resume < 0: max minus 2 deg, no hold).
// max_history_age_sec bounds the latest observation age independently of
// inter-observation max_sample_gap; negative retains the legacy shared bound.
// Decay additionally requires the current obstacle front bumper to lie within
// [ego_rear_x, ego_front_x] in ego coordinates (not the expanded fit ROI).
// Missing/nonfinite body bounds keep the original, undecayed prediction.
class FrenetFitShadow {
 public:
  void Reset();
  void SelectReference(const std::vector<FrenetFitReference>& candidates,
                       const EgoState& ego, double now, double timeout,
                       double lane_width);
  FrenetFitDebug Calculate(unsigned id, double x, double y, double heading,
      double length, double width, const std::vector<FrenetFitPoint>& history,
      double rear, double front, double lane_width, double horizon,
      unsigned min_points, double min_span, double residual_gate,
      double max_sample_gap, double now, double native_speed_mps,
      bool bypass_roi = false, double max_heading_diff_rad = -1.0,
      double heading_resume_rad = -1.0, double heading_resume_hold_sec = 0.0,
      double max_history_age_sec = -1.0,
      const FrenetLateralDecayOptions& lateral_decay = {},
      double ego_rear_x = std::numeric_limits<double>::quiet_NaN(),
      double ego_front_x = std::numeric_limits<double>::quiet_NaN());

 private:
  FrenetFitReference selected_;
  bool has_reference_ = false;
  double last_time_ = 0.0;
  double origin_s_ = 0.0;
  std::string pending_id_;
  double pending_since_ = 0.0;
  std::string reason_ = "no_reference";
  struct RoiState {
    bool inside = false;
    bool heading_misaligned = false;
    bool heading_resuming = false;
    double heading_resume_since = 0.0;
    bool has_s = false;
    double last_s = 0.0;
    double last_seen = 0.0;
  };
  std::unordered_map<unsigned, RoiState> roi_;
};

}  // namespace safety_guardian
}  // namespace deepway
#endif
