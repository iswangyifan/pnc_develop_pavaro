/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_

#include "common/cybernetics/continuous_system.h"
#include "common/math/polynomial_x_order.h"
#include "object_decision.pb.h"
#include "common/filter/mean_filter.h"
#include "common/obstacle/obstacle.h"
#include "common/speed/st_boundary.h"
#include "tasks/task.h"
#include "planning_task_config.pb.h"


namespace deepway {
namespace planning {

class BufferTracker {
private:
    static constexpr size_t WINDOW_SIZE = 20;
    std::array<double, WINDOW_SIZE> buffer_;
    size_t write_index_ = 0;
    size_t count_ = 0;

public:
    void Update(double new_val) {
        buffer_[write_index_] = new_val;
        write_index_ = (write_index_ + 1) % WINDOW_SIZE;
        if (count_ < WINDOW_SIZE) ++count_;
    }

    double GetMax() const {
        if (count_ == 0) return 0.0;
        return *std::max_element(buffer_.begin(), buffer_.begin() + count_);
    }
};

class SpeedDecider : public Task {
  struct ProblemParams {
    int time_index = 0;
    int kDelta = 4;
    double unit_t = 0.1;
    int dimension_t = 80;
    double max_acceleration = 1.0;
    double max_deceleration = -3.0;
    double soft_deceleration = 2.0;
    double kDeltaDeceleration = 3.0;
    Obstacle* leading_vehicle = nullptr;
    double s_obs_t0 = 0.0;
    double s_ref_t0 = 0.0;

    double kPosition = 0.4;
    double kVelocity = 0.3;
    double speed_offset_lower = -4.0;
    double speed_offset_upper = 35.0;

    std::string obs_id = "";
    double thw = 1.5;
    double safe_distance = 10.0;
  };

 public:
  SpeedDecider(const pnc::TaskConfig& config,
               const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;

 private:
  enum STLocation {
    ABOVE = 1,
    BELOW = 2,
    CROSS = 3,
  };
  STLocation GetSTLocation(
      const STBoundary& st_boundary,
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);

  bool MakeObjectsDecision(
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);
  
  STLocation GetSTLocation(const STBoundary& st_boundary,
                           const SpeedData* speed_data);
  
  bool MakeObjectsDecision(const SpeedData* speed_data);

  bool ResampleSpeedData(SpeedData* const speed_data);

  bool GenerateLonPolynomial(
      std::shared_ptr<pnc::PolynomialXOrder> final_poly_ptr);

  bool IsFollowTooClose(const Obstacle& obstacle);

  bool UpdateSpeedData(
      const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr);
  
  bool FindTargetObstacle();

  // Nearest real obstacle ahead of ego, before the stop wall and behind the leader
  Obstacle* FindObstacleBeforeStopWall(
      const SLBoundary& stop_sl_boundary,
      const SLBoundary& leader_sl_boundary) const;

  struct FrontFrontVehicleInfo {
    bool is_valid = false;
    double s_obs = 300.0;
    double v_obs = 0.0;
    double a_obs = 0.0;
  };
  FrontFrontVehicleInfo FindFrontFrontVehicle(
      const Obstacle* leading_vehicle,
      const PathDecision* path_decision,
      const SLBoundary& ego_tractor_sl_boundary,
      double ego_end_s) const;

  void GetTargetObstacleAcc();

  double CalThwRatio(std::string obs_id);

  double GetObsTime(std::string obs_id);

  bool HasKmerge();

  double MinVelocity(const double t, const double init_v, const double init_a);

  double CalAccelerationWithIDM(double v, double v_obs, double s,
                                double s_desired, double a_obs, double v_ref,
                                const ProblemParams& params);

  double CalAccelerationWithPID(double v, double v_obs, double s,
                                double s_desired, double a_obs, double v_ref,
                                const ProblemParams& params);

  double CalAccelerationWithCACC(double v_ego, double v_obs, double s_ego,
                                 double s_obs, double s_desired, double a_obs,
                                 double v_ref, const ProblemParams& params);

  bool OnLaneForwardSimulation(SpeedData* const speed_data);

  ObjectFollow GenerateObjectFollowDecision(const STBoundary& st_boundary) const;

  void UpdateObjectStopDecision(
      const STBoundary& st_boundary, ObjectDecisionType* stop_decision) const;

  ObjectOvertake GenerateObjectOvertakeDecision(const STBoundary& st_boundary) const;

  ObjectStop GenerateObjectStopDecision(const STBoundary& st_boundary, const Obstacle& obstacle) const;

  void DrawDebugInfo();

 private:
  SpeedDeciderConfig speed_decider_config_;
  double left_lateral_buffer_ = 1.8;
  double right_lateral_buffer_ = 1.8;

  Obstacle* target_obstacle_ = nullptr;
  bool has_stop_obstacle_ = false;
  Obstacle* stop_obstacle_ = nullptr;
  // A closer obstacle before the stop wall stays the target (L4-47429)
  bool target_before_stop_wall_ = false;

  bool is_simulation_completed_ = false;

  std::string pre_obs_id_ = "";
  double obs_start_time_ = 0.0;

  std::shared_ptr<pnc::SystemModel> longitudinal_dynamics_model_;

  double pre_obs_v_ = 0.0;
  double target_obstacle_acceleration_ = 0.0;
  pnc::MeanFilter acc_mean_filter_ = pnc::MeanFilter(5);

  pnc::MeanFilter s_obs_mean_filter_ = pnc::MeanFilter(10);
  pnc::MeanFilter v_obs_mean_filter_ = pnc::MeanFilter(10);

  double pre_s_obs_ = 0.0;
  double pre_v_obs_ = 0.0;
  double pre_a_obs_ = 0.0;

  bool allow_cruising_without_deceleration_ = true;

  BufferTracker max_accel_tracker_;

  bool is_use_ego_position_ = false;

  // Speed profile right after DP search, for debug plotting.
  SpeedData dp_init_speed_data_;

  // ST boundaries of obstacles crossed by the speed profile; yield constraint applied on re-run.
  std::vector<const STBoundary*> cross_st_boundaries_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_SPEED_DECIDER_SPEED_DECIDER_H_
