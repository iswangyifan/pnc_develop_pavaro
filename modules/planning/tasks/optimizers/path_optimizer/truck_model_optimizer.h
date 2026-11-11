/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TRUCK_MODEL_OCP_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TRUCK_MODEL_OCP_H_

#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/third_party/hpipm_cpp/hpipm_cpp.h"
#include "pnc_map/reference_line.h"
#include "common/path/path_boundary.h"
#include "common/path/path_data.h"
#include "task_config.pb.h"
#include "truck_config.pb.h"
#include "planning_status.pb.h"
#include "common/planning_internal/planning_internal.h"
#include "patterns/pattern_fsm.h"
#include "common/time/time.h"
#include "tasks/optimizers/path_optimizer/target_lane_convergence_decider.h"

namespace deepway {
namespace planning {

class TruckModelOptimizer {
 public:
  struct OcpDebugSnapshot {
    std::string boundary;
    PathOptimizerWeights weights;
    double init_l = 0.0;
    double init_theta = 0.0;
    double init_kappa = 0.0;
    double init_beta = 0.0;
    double l_rate = 1.0;
    double replan_scale = 1.0;
    double lane_change_scale = 1.0;
    double lane_follow_scale = 1.0;
    double target_gap_scale = 1.0;
    double ratio_com = 0.0;
    double pass_through_target_l = 0.0;
    double pass_through_target_theta = 0.0;
    int pass_through_target_index = -1;
    int constraint_mode = 0;
    int right_turn_index = -1;
    int target_lane_convergence_mode = 0;
    double target_lane_convergence_l = 0.0;
    double target_lane_convergence_theta = 0.0;
    double target_lane_convergence_kappa = 0.0;
    double target_lane_convergence_tlc = 0.0;
    bool lateral_shift_exit_recovery_active = false;
    bool lateral_shift_exit_recovery_allowed = false;
    bool start_point_stitching_l_used = false;
    bool valid = false;
    bool trailer = false;
    bool has_pass_through_target = false;
    bool switch_protection = false;
    bool path_boundary_clear = false;
    bool lane_change_right_turn = false;
  };

  struct Partial {
    double l;
    double theta;
    double beta;
    double kappa;
    double constant;
  };

  enum CornerType {
    FRONT_CORNER = 1,
    FRONT_AXLE = 2,
    REAR_AXLE = 3,
    REAR_CORNER = 4,
  };

  TruckModelOptimizer() = default;
  ~TruckModelOptimizer() = default;

  void Init(const Miscellaneous& miscellaneous);
  void set_weights(
      const PathOptimizerWeights& weights);

  void SetSpeedInfo(const double init_speed, const double target_speed);

  bool OptimizePath(
      const ReferenceLine& reference_line,
      const pnc::PathPoint& start_point,
      const PathBoundary* const boundary);

  bool GetOptimizePath(PathData* const path_data);

  double cost() const {
    return cost_;
  }

  bool status() const {
    return status_;
  }

  const std::string& boundary_label() const {
    return boundary_label_;
  }

  void SetPassThroughTarget(const double x, const double y, const double theta);

  void set_is_replan(
      const bool is_replan,
      const std::string& lane_id) {
    is_replan_ = is_replan;
    const bool force_reset = is_replan_ ||
        (internal_->planning_status().lane_change_status().status() 
             == LaneChangeStatus::LANE_FOLLOW &&
         lane_id != reference_line_.id());
    const bool force_reset_lane_change_prepare = (internal_->planning_status().lane_change_status().status() == LaneChangeStatus::LANE_CHANGE_PREPARE &&
                                                  lane_id != reference_line_.id());
    const bool force_reset_lane_change = (internal_->planning_status().lane_change_status().status() == LaneChangeStatus::LANE_CHANGE &&
                                                  lane_id != reference_line_.id());
    const bool reset_trigger = force_reset || force_reset_lane_change_prepare || force_reset_lane_change;
    const ReplanScaleStateMachine::Result result =
        replan_scale_state_machine_.Update(
            pnc::Time::NowInSeconds(), reset_trigger, lane_id,
            miscellaneous_.replan_delay_time(),
            miscellaneous_.replan_delay_scale());
    is_replan_delacy_ = result.is_delay_active;
    replan_delacy_scale_ = result.scale;
    ApplyTargetLaneConvergenceReplanScaleFloor();
  }

  void set_lane_change_status(const LaneChangeStatus& lane_change_status) {
    lane_change_status_ = lane_change_status;
  }

  void set_reference_line_switch_protection_active(const bool active) {
    reference_line_switch_protection_active_ = active;
  }

  void set_lane_cruise_to_lead_follow_switch_protection_active(
      const bool active) {
    lane_cruise_to_lead_follow_switch_protection_active_ = active;
  }

  void set_similar_reference_line_switch_active(const bool active) {
    similar_reference_line_switch_active_ = active;
  }

  void set_internal(const std::shared_ptr<PlanningInternal>& internal) {
    internal_ = internal;
  }

  void set_stitching_frenet_l(const bool valid, const double l) {
    has_stitching_frenet_l_ = valid;
    stitching_frenet_l_ = l;
  }

  void set_target_lane_convergence_result(
      const TargetLaneConvergenceDecider::Result& result) {
    target_lane_convergence_result_ = result;
    ApplyTargetLaneConvergenceReplanScaleFloor();
  }

  std::vector<std::pair<double, double>> smooth_kappas() const {
    return all_smooth_kappas_;
  } 

  std::vector<double> target_l() const {
    return target_l_;
  }

  const OcpDebugSnapshot& ocp_debug_snapshot() const {
    return ocp_debug_snapshot_;
  }

 private:
  bool IsSimilarReferenceLineSwitchAllowed() const;

  enum class TargetGapLRateMode {
    SMOOTHSTEP,
    LUT,
  };

  void DrawSLDebugInfo(const std::vector<pnc::PathPoint>& path_points);
  bool InitLocalVirables(
      const pnc::PathPoint& start_point,
      const PathBoundary* const boundary);

  void RsetTargetInfo();

  void CalculateTargetInfo(const ReferenceLine& reference_line);

  void CalculateStartPointConstraint(
      const pnc::PathPoint& start_point);

  void CalculateReferencePoints(
      const ReferenceLine& reference_line);

  bool Check();
  
  bool Optimize();

  bool OptimizeWithTrailer();

  bool OptimizeOnlyTractor();

  void CalculateTruckStateSpace(
      const double kappa, const double delta_s,
      Eigen::MatrixXd* const sys, Eigen::MatrixXd* const control, 
      Eigen::VectorXd* const dis);

  std::pair<double, double> CalculateBoundByS(
      const std::vector<std::pair<double, double>>& bounds,
      const double s);

  double CalculateTractorStationByInIndex(
      const size_t index, const double length);

  double CalculateTrailerStationByInIndex(
      const size_t index, const double length);

  Partial CalculateTractorEdgeLaterOffsetCoeff(
      const size_t index, const CornerType& type);
  
  Partial CalculateTrailerEdgeLaterOffsetCoeff(
      const size_t index, const CornerType& type);

  void GetTractorCornerParams(
      const CornerType& type,
      double* const l, double* const w, double* const d);

  void GetTrailerCornerParams(
      const CornerType& type,
      double* const l, double* const w, double* const d);

  void SetIpmSolverSettings(
      pnc::hpipm::OcpQpIpmSolverSettings* const solver_settings);

  void SetWarmStartValue();

  TruckModelOptimizer::Partial CalculateTrailerEdgeLaterOffsetCoeffTest(
      const CornerType& type, const double kappa);
  TruckModelOptimizer::Partial CalculateTractorEdgeLaterOffsetCoeffTest(
      const CornerType& type, const double kappa);

  double CalculateLateralConvergenceRate();

  void UpdateTollGateAvmWeightsState(const PathBoundary* const boundary);
  bool IsTollGateAvmWeightsActiveForCurrentBoundary() const;

  bool SmoothKappa(
      const std::vector<pnc::PathPoint>& path_points,
      std::vector<std::pair<double, double>>* const smooth_kappas);

  double FindSmoothKappa(
      const double s, 
      const std::vector<std::pair<double, double>>& smooth_kappas);

  bool IsInLargeCurveTurn(
      const std::vector<pnc::PathPoint>& path_points);

  bool IsRightTurnBeforeADC();

  bool IsRightTurnBeforeADC(const double thdis_thrr);

  int DistanceToRightTurn(const double kappa_thr=0.02);

  bool IsADCInRightTurn();

  void TrickLocalizeError();

  void CalculatePathBoundClear();

  bool IsLeadVehicleInTurn();

  bool IsTurnAround();

  bool IsTurnAround(const double s);

  bool UpdateTurnAroundState(const bool raw_is_turn_around);

  bool UpdateEmergencyStopRecenterLRateHoldState(
      const double l_convergence_rate);

  double CalculateCurrentKappaRate();

  double EstimateTurnAroundRecoveryTimeByKappaRate(
      const double current_abs_kappa, const double abs_kappa_rate) const;

  void CalculateLaneChangeLWeightScale();

  void CalculateLaneFollowLWeightScale();

  void CalculateTargetGapLWeightScale();

  double SmoothLConvergenceRateWithTargetGapScale(
      const double base_l_convergence_rate) const;

  bool IsLateralShiftActive() const;

  double GetCurrentLateralShiftTargetL() const;

  void ApplyTargetLaneConvergenceReplanScaleFloor();

  bool IsRapidTargetLaneConvergenceMode() const;

  double CalculateTurnAroundLConvergenceRate(
      const double original_l_convergence_rate) const;

  double CalculateTurnAroundDirectionalKappa() const;

  void CaptureOcpDebugSnapshot(
      const bool trailer, const double l_rate, const double ratio_com,
      const int constraint_mode, const bool lane_change_right_turn,
      const int right_turn_index);

 private:
  class ReplanScaleStateMachine {
   public:
    // Keep the scale profile as an internal extension point. The quadratic
    // profile is the default; configuration exposure is intentionally deferred.
    enum class ScaleProfile {
      LINEAR,
      QUADRATIC_TO_FIXED_SLOPE,
    };

    struct Result {
      bool is_delay_active = false;
      double scale = 1.0;
    };

    Result Update(const double now, const bool force_reset,
                  const std::string& lane_id, const double delay_time,
                  const double delay_scale) {
      const bool lane_id_changed =
          has_last_non_empty_lane_id_ && !lane_id.empty() &&
          lane_id != last_non_empty_lane_id_;
      const bool reset_for_lane_id_change =
          state_ == State::ACTIVE && lane_id_changed;
      if (force_reset || reset_for_lane_id_change) {
        state_ = State::ACTIVE;
        scale_start_time_ = now;
      }

      if (!lane_id.empty()) {
        last_non_empty_lane_id_ = lane_id;
        has_last_non_empty_lane_id_ = true;
      }

      Result result;
      if (state_ == State::IDLE || delay_time <= 0.0) {
        state_ = State::IDLE;
        result.scale = 1.0;
        return result;
      }

      const double elapsed_time = std::max(0.0, now - scale_start_time_);
      if (elapsed_time >= GetTotalDelayTime(delay_time)) {
        state_ = State::IDLE;
        result.scale = 1.0;
        return result;
      }

      result.is_delay_active = true;
      result.scale = CalculateScale(elapsed_time, delay_time, delay_scale);
      return result;
    }

   private:
    double GetTotalDelayTime(const double delay_time) const {
      if (scale_profile_ == ScaleProfile::LINEAR) {
        return delay_time;
      }

      return delay_time + GetQuadraticPhaseTime(delay_time) * 0.5;
    }

    double GetQuadraticPhaseTime(const double delay_time) const {
      // Ensure the quadratic section reaches no more than scale 1 even if a
      // non-default, short delay_time is configured.
      constexpr double kQuadraticPhaseTime = 1.5;
      return std::min(kQuadraticPhaseTime, 2.0 * delay_time);
    }

    double CalculateScale(const double elapsed_time, const double delay_time,
                          const double delay_scale) const {
      const double start_scale = std::max(0.0, std::min(1.0, delay_scale));
      const double linear_slope = (1.0 - start_scale) / delay_time;
      double scale = 1.0;
      if (scale_profile_ == ScaleProfile::LINEAR) {
        scale = start_scale + linear_slope * elapsed_time;
      } else {
        const double quadratic_phase_time = GetQuadraticPhaseTime(delay_time);
        const double scale_at_switch = start_scale +
            linear_slope * quadratic_phase_time * 0.5;
        if (elapsed_time < quadratic_phase_time) {
          scale = start_scale + linear_slope * elapsed_time * elapsed_time /
              (2.0 * quadratic_phase_time);
        } else {
          scale = scale_at_switch +
              linear_slope * (elapsed_time - quadratic_phase_time);
        }
      }
      return std::max(0.0, std::min(1.0, scale));
    }

    enum class State {
      IDLE,
      ACTIVE,
    };

    // Preserve the existing startup behavior: scale ramps for one recovery
    // window from optimizer construction even when no replan event has arrived.
    State state_ = State::ACTIVE;
    ScaleProfile scale_profile_ = ScaleProfile::QUADRATIC_TO_FIXED_SLOPE;
    double scale_start_time_ = pnc::Time::NowInSeconds();
    std::string last_non_empty_lane_id_;
    bool has_last_non_empty_lane_id_ = false;
  };

  class LateralShiftExitLRateRecovery {
   public:
    double UpdateAndApply(const double now, const bool lateral_shift_active,
                          const double lateral_shift_target_l,
                          const double current_gap,
                          const bool recovery_allowed,
                          const double original_l_convergence_rate);

    bool active() const {
      return recovery_active_;
    }

    bool allowed() const {
      return recovery_allowed_;
    }

   private:
    bool ShouldStartRecovery(const double last_shift_target_l) const;

    double CalculateRecoveryLRate(const double current_gap) const;

    bool was_lateral_shift_active_ = false;
    bool recovery_active_ = false;
    bool recovery_allowed_ = false;
    double recovery_start_time_ = 0.0;
    double last_active_lateral_shift_target_l_ = 0.0;
  };

  std::shared_ptr<PlanningInternal> internal_;
  bool is_replan_ = false;
  LaneChangeStatus lane_change_status_;
  // LaneChangeStatus last_lane_change_status_;
  double lane_change_l_weight_scale_ = 1.0;
  double lane_follow_l_weight_scale_ = 1.0;
  bool reference_line_switch_protection_active_{false};
  bool lane_cruise_to_lead_follow_switch_protection_active_{false};
  bool similar_reference_line_switch_active_{false};
  bool status_ = false;
  std::string boundary_label_;
  double cost_ = std::numeric_limits<double>::infinity();
  pnc::TruckConfig truck_config_;
  PathOptimizerWeights weights_;
  Miscellaneous miscellaneous_;
  ReplanScaleStateMachine replan_scale_state_machine_{};
  TargetLaneConvergenceDecider::Result target_lane_convergence_result_;
  double replan_delacy_scale_ = 1.0;
  bool is_replan_delacy_ = false;
  
  double shift_start_time_ = pnc::Time::NowInSeconds();
  double shift_end_time_ = pnc::Time::NowInSeconds();
  LateralShiftStatus::Type last_shift_type_ = LateralShiftStatus::NONE;
  double shift_delacy_scale_ = 1.0;
  bool is_shift_delacy_ = false;
  double target_gap_scale_ = 1.0;
  LateralShiftExitLRateRecovery lateral_shift_exit_l_rate_recovery_;

  double half_width_ = 1.25;
  double init_speed_ = 0.0;
  double cruise_speed_ = 0.0;

  bool is_path_boundary_clear_ = false;

  ReferenceLine reference_line_;
  double last_init_l_ = 0.0;
  bool has_stitching_frenet_l_ = false;
  double stitching_frenet_l_ = 0.0;
  bool start_point_stitching_l_used_ = false;

  int num_of_knots_;
  double kappa_limit_;
  double dkappa_limit_;
  double boundary_start_s_;
  double boundary_delta_s_;
  double boundary_end_s_;
  double planning_end_s_;
  bool turn_around_state_active_ = false;
  bool was_raw_turn_around_ = false;
  int continuous_raw_turn_around_frame_count_ = 0;
  double turn_around_keep_until_time_ = 0.0;
  double last_turn_around_kappa_ = 0.0;
  double last_turn_around_kappa_time_ = 0.0;
  bool emergency_stop_recenter_l_rate_hold_active_ = false;

  // target info
  bool has_pass_through_target_ = false;
  double pass_through_target_x_ = 0.0;
  double pass_through_target_y_ = 0.0;
  double pass_through_target_theta_ = 0.0;
  double pass_through_target_l_ = 0.0;
  double pass_through_target_theta_error_ = 0.0;
  int pass_through_target_index_ = std::numeric_limits<int>::max();
  // handle multiple scenario, such as LateralShift, PullOver/LaneChange happen together
  double target_lateral_shift_ = 0.0;
  std::vector<double> target_l_;
  
  std::vector<double> origin_kappas_;
  std::vector<double> smooth_kappas_;
  std::vector<std::pair<double, double>> all_smooth_kappas_;

  std::unordered_map<int, double> index_delta_s_map_;
  pnc::PathPoint planning_start_point_;
  std::vector<pnc::PathPoint> reference_points_;
  const PathBoundary* path_boundary_ = nullptr;

  std::vector<pnc::hpipm::OcpQpSolution> solution_;
  Eigen::VectorXd init_state_;
  OcpDebugSnapshot ocp_debug_snapshot_;
  // std::array<double, 4> scale_factor_ = {{1.0, 100.0, 100.0, 100.0}};
  std::vector<pnc::FrenetFramePoint> frenet_points_;
  // truck
  std::vector<pnc::hpipm::OcpQp> truck_ocp_qps_;

  PatternType last_pattern_type_ = PatternType::AUTONOMY;
  pnc::StageType last_stage_ = pnc::StageType::NO_STAGE;
  std::string last_lane_id_ = "";

  Eigen::MatrixXd truck_sys_ = Eigen::MatrixXd::Zero(4, 4);
  Eigen::MatrixXd truck_control_ = Eigen::MatrixXd::Zero(4, 1);
  Eigen::VectorXd truck_dis_ = Eigen::VectorXd::Zero(4);

  Eigen::MatrixXd truck_Q_ = Eigen::MatrixXd::Zero(4, 4);
  Eigen::MatrixXd truck_R_ = Eigen::MatrixXd::Zero(1, 1);
  Eigen::MatrixXd truck_S_ = Eigen::MatrixXd::Zero(1, 4);
  Eigen::VectorXd truck_q_ = Eigen::VectorXd::Zero(4);
  Eigen::VectorXd truck_r_ = Eigen::VectorXd::Zero(1);

  Eigen::MatrixXd truck_C_ = Eigen::MatrixXd::Zero(4, 4);
  Eigen::MatrixXd truck_D_ = Eigen::MatrixXd::Zero(4, 1);
  Eigen::VectorXd truck_lg_ = Eigen::VectorXd::Zero(4);
  Eigen::VectorXd truck_ug_ = Eigen::VectorXd::Zero(4);

  Eigen::MatrixXd truck_C_lane_ = Eigen::MatrixXd::Zero(2, 4);
  Eigen::MatrixXd truck_D_lane_ = Eigen::MatrixXd::Zero(2, 1);
  Eigen::VectorXd truck_lg_lane_ = Eigen::VectorXd::Zero(2);
  Eigen::VectorXd truck_ug_lane_ = Eigen::VectorXd::Zero(2);

  // tractor
  std::vector<pnc::hpipm::OcpQp> tractor_ocp_qps_;

  Eigen::MatrixXd tractor_sys_ = Eigen::MatrixXd::Zero(3, 3);
  Eigen::MatrixXd tractor_control_ = Eigen::MatrixXd::Zero(3, 1);
  Eigen::VectorXd tractor_dis_ = Eigen::VectorXd::Zero(3);

  Eigen::MatrixXd tractor_Q_ = Eigen::MatrixXd::Zero(3, 3);
  Eigen::MatrixXd tractor_R_ = Eigen::MatrixXd::Zero(1, 1);
  Eigen::MatrixXd tractor_S_ = Eigen::MatrixXd::Zero(1, 3);
  Eigen::VectorXd tractor_q_ = Eigen::VectorXd::Zero(3);
  Eigen::VectorXd tractor_r_ = Eigen::VectorXd::Zero(1);

  Eigen::MatrixXd tractor_C_ = Eigen::MatrixXd::Zero(3, 3);
  Eigen::MatrixXd tractor_D_ = Eigen::MatrixXd::Zero(3, 1);
  Eigen::VectorXd tractor_lg_ = Eigen::VectorXd::Zero(3);
  Eigen::VectorXd tractor_ug_ = Eigen::VectorXd::Zero(3);

  Eigen::MatrixXd tractor_C_lane_ = Eigen::MatrixXd::Zero(1, 3);
  Eigen::MatrixXd tractor_D_lane_ = Eigen::MatrixXd::Zero(1, 1);
  Eigen::VectorXd tractor_lg_lane_= Eigen::VectorXd::Zero(1);
  Eigen::VectorXd tractor_ug_lane_ = Eigen::VectorXd::Zero(1);

  Eigen::VectorXd negative_kl_ = Eigen::VectorXd::Zero(1);
  Eigen::VectorXd positive_kl_ = Eigen::VectorXd::Zero(1);

  // slack matrxi
  Eigen::MatrixXd Zl_ = Eigen::MatrixXd::Zero(2, 2);
  Eigen::MatrixXd Zu_ = Eigen::MatrixXd::Zero(2, 2);
  Eigen::VectorXd zl_ = Eigen::VectorXd::Zero(2);
  Eigen::VectorXd zu_ = Eigen::VectorXd::Zero(2);
  Eigen::VectorXd lls_ = Eigen::VectorXd::Zero(2);
  Eigen::VectorXd lus_ = Eigen::VectorXd::Zero(2);

  // slack matrxi
  Eigen::MatrixXd Zl_opl_ = Eigen::MatrixXd::Zero(1, 1);
  Eigen::MatrixXd Zu_opl_= Eigen::MatrixXd::Zero(1, 1);
  Eigen::VectorXd zl_opl_ = Eigen::VectorXd::Zero(1);
  Eigen::VectorXd zu_opl_ = Eigen::VectorXd::Zero(1);
  Eigen::VectorXd lls_opl_ = Eigen::VectorXd::Zero(1);
  Eigen::VectorXd lus_opl_ = Eigen::VectorXd::Zero(1);

  Eigen::MatrixXd tractor_Q_com_ = Eigen::MatrixXd::Zero(3, 3);
  double leave_toll_scenario_time_ = pnc::Time::NowInSeconds();
  bool toll_gate_avm_weights_active_ = false;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIZER_TRUCK_MODEL_OCP_H_
