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
#include "eaes/MotionPlanner.h"
#include "eaes/ObjectsExtract.h"
#include "eaes/PID_SteerAng_Control.h"
#include "eaes/Tools.h"
#include "eaes/eaes_algorithm.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

// Responsible for receiving external input (LocalView), transforming data,
// invoking core algorithms, and outputting control commands.
class EaesController {
 public:
  EaesController() = default;
  ~EaesController() = default;

  // Initialize the controller, load configuration file (including calibration
  // parameters, eAES switch, etc.)
  bool Init(const std::string& proto_config_file_path);

  // Main processing function: called each cycle, input current environment
  // information, output safety control commands
  bool Process(const LocalView& local_view,
               const pnc::SafetyOutput& lon_safety_output,
               pnc::SafetyOutput* const safety);

 private:
  // Run the AES core algorithm (target extraction, enablement judgment, path
  // planning, state machine, control, arbitration)
  void RunAESAlgorithm(bool inhibit_flg, bool fault_flg,
                       const CalibrationParams& cal,
                       const pnc::SafetyOutput& lon_safety_output,
                       pnc::SafetyOutput* const safety, AESOutput& output);

  // Convert data from LocalView to AES internal context structure (host_,
  // lanes_, objects_)
  void ConvertLocalViewToAESContext();

  // Load calibration parameters from protobuf configuration (CalibrationParams)
  CalibrationParams LoadCalibrationFromConfig() const;

  AES_TargetType MapTargetType(
      deepway::pnc::PerceptionObstacle_Type type,
      deepway::pnc::PerceptionObstacle_SubType sub_type);

  AES_LineType MapLineType(deepway::pnc::LaneMarkingType proto_type);

  AES_LineColor MapLineColor(deepway::pnc::LaneMarkingColor proto_color);

  bool FitCubicFromPoints(const std::vector<deepway::pnc::Point2D>& pts,
                          float& a0, float& a1, float& a2, float& a3,
                          float& start, float& end);

  void FillLineFromMark(const deepway::pnc::LaneMark& mark,
                        AES_LineElement_T& line, bool set_valid = true);

  // Obtain inhibition flags (e.g., ESC intervention, driver override, etc.)
  bool GetInhibitFlag(HostContext& host, const AES_Line_T& lanes,
                      AESStateMemory& state, float task_period_s);

  // Obtain fault flags (system/sensor faults)
  bool GetFaultFlag() const;

  // Obtain eAES switch status (0=off, 1=on)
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

  SafetyConfig config_;  // Protobuf configuration (including eAES switch,
                         // calibration, etc.)
  LocalView local_view_;    // Environmental input of the current cycle (localization,
                      // chassis, lane lines, obstacles, etc.)
  HostContext host_;  // Host vehicle motion information (speed, acceleration,
                      // steering angle, dimensions, etc.)
  AES_Line_T lanes_;  // Lane line information (left/right lanes, adjacent
                      // lanes, road edges)
  ObjectContext objects_;  // Target list (fused raw targets + internal tracked
                           // targets + host target)
  AESStateMemory state_;  // State machine memory (modes, timers, history flags,
                          // filters, etc.)
  PlanningOutput plan_;   // Planning output (obstacle avoidance paths,
                          // directions, transition times, etc.)
  EaesAlgorithm algorithm_; // Core algorithm manager (invokes the above modules)

  MathUtils math_utils_;  // math utilities

  float task_period_s_ = 0.1f;  // Algorithm execution period (s), default 10Hz

  float prev_long_accel_from_whl_spd_ = -1.0f;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_CONTROLLER_H_