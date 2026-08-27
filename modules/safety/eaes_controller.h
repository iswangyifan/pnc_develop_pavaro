/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// eaes_controller.h
#ifndef SAFETY_EAES_CONTROLLER_H_
#define SAFETY_EAES_CONTROLLER_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "eaes/AES_Context.h"
#include "eaes/Tools.h"
#include "eaes/eaes_algorithm.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class EaesController {
 public:
  EaesController() = default;
  ~EaesController() = default;

  bool Init(const std::string& proto_config_file_path);
  
  void Reset();

  bool Process(const LocalView& local_view, const pnc::SafetyOutput& lon_safety_output,
               pnc::SafetyOutput* const safety);

 private:
  void ConvertLocalViewToAESContext(const pnc::SafetyOutput& lon_safety_output);

  void Display();

  AES_TargetType MapTargetType(deepway::pnc::PerceptionObstacle_Type type,
                               deepway::pnc::PerceptionObstacle_SubType sub_type);

  AES_LineType MapLineType(deepway::pnc::LaneMarkingType proto_type);

  AES_LineColor MapLineColor(deepway::pnc::LaneMarkingColor proto_color);

  bool FitCubicFromPoints(const std::vector<deepway::pnc::Point2D>& pts,
                          float& a0, float& a1, float& a2, float& a3,
                          float& start, float& end);

  void FillLineFromMark(const deepway::pnc::LaneMark& mark,
                        AES_LineElement_T& line, bool set_valid = true);

  bool GetInhibitFlag(HostContext& host, const AES_Line_T& lanes,
                      AESStateMemory& state, float task_period_s);

  bool GetFaultFlag() const;

  int GetEAESSwitch() const;

  float LaneAngleDiffCalculator(float left_a1, float right_a1, bool left_valid,
                                bool right_valid, float next_left_a1,
                                float next_right_a1, bool next_left_valid,
                                bool next_right_valid);

  float LaneWidthCalculator(float left_a0, float right_a0, bool left_valid,
                            bool right_valid);

  float CurvatureEstimator(float left_a2, float right_a2, bool left_valid,
                           bool right_valid);

  float RoadSlopeCalculator(float lf_spd_kph, bool lf_valid, float lr_spd_kph,
                            bool lr_valid, float rf_spd_kph, bool rf_valid,
                            float rr_spd_kph, bool rr_valid,
                            float long_accel_mps2, float task_period_s);

  SafetyConfig config_;
  LocalView local_view_;
  HostContext host_;
  AES_Line_T lanes_;
  ObjectContext objects_;
  AESStateMemory state_;
  PlanningOutput plan_;
  EaesAlgorithm algorithm_;
  MathUtils math_utils_;
  AESOutput aes_output;

  float task_period_s_ = 0.1f;  // Algorithm execution period (s), default 10Hz
  float filtered_lane_angle_diff = 0.0f;  // Filtered lane heading deviation (rad)
  float filtered_lane_width_ = 3.5f;      // Filtered lane width (m), initialized to default
  float prev_long_accel_from_whl_spd_ = -1.0f;
  // inhibit & error
  int hand_torque_cnt = 0;

  // Lane line invalid frame counters & backups for hold logic.
  // Indices: [0:left, 1:right, 2:next_left, 3:next_right, 4:left_edge, 5:right_edge]
  // When a sanity check fails, the previous valid value is held for up to 2 frames
  // before being reset, to avoid flickering due to transient perception loss.
  uint8_t lane_line_invalid_cnt_[6] = {0};
  AES_LineElement_T lane_line_backup_[6];

  // fusion0 perception debug: once matched, keep tracking by perception id.
  // y_disp = perc.y + (fusion0.PosnY - perc.y); offset latched if fusion0 drops.
  int fusion0_tracked_perc_id_ = -1;
  bool fusion0_x_offset_valid_ = false;
  bool fusion0_y_offset_valid_ = false;
  float fusion0_x_offset_ = 0.0f;
  float fusion0_y_offset_ = 0.0f;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_CONTROLLER_H_