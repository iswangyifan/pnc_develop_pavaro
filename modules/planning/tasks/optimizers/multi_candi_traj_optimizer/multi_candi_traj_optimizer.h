/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_

#include <unordered_map>
#include <unordered_set>

#include "tasks/task.h"
#include "truck_config.pb.h"
#include "eudm.pb.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/idm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/bicycle_model.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.h"

namespace deepway {
namespace planning {

class MultiCandiTrajOptimizer : public Task {
 public:
  MultiCandiTrajOptimizer(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;

 private:
  struct LocalControllers {
    IntelligentDriverModel idm;
    PurePursuitController pp;
    BicycleModel dynamics;
  };

  struct LaneTaskInfo {
    std::string lane_id;
    std::shared_ptr<ReferenceLineInfo> ref_line_info;
    bool is_target_lane;
    double idm_desired_speed_override;
  };

  struct PerLaneResult {
    std::vector<CandidateTrajectory> candidates;
    std::vector<std::vector<State>> optimized_states;
    std::vector<std::vector<Control>> optimized_controls;
    std::vector<uint8_t> solve_success;
  };

  void Prepare(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame);

  bool InitReferenceLineMap(
      std::shared_ptr<ReferenceLineInfo> const target_reference_line_info,
      Frame* const frame);

  void ComputeCurvatureSpeedLimit(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      double* const speed_limit) const;

  bool SimulateTrajectory(
      std::shared_ptr<ReferenceLineInfo> const ref_line_info,
      bool use_free_road,
      std::vector<State>* ref_traj,
      std::vector<Control>* ref_controls,
      IntelligentDriverModel& idm,
      PurePursuitController& pp,
      BicycleModel& dynamics,
      const ObstacleSLCache& obs_sl_cache);

  LocalControllers CreateLocalControllers(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      double desired_velocity_override = -1.0) const;

  std::vector<LaneTaskInfo> BuildLaneTasks(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool RunPerLaneTasks(
      Frame* const frame,
      const std::vector<LaneTaskInfo>& lane_tasks,
      std::vector<std::vector<State>>* all_optimized_states,
      std::vector<std::vector<Control>>* all_optimized_controls);

  bool EvaluateAndOutput(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<std::vector<State>>& all_optimized_states,
      const std::vector<std::vector<Control>>& all_optimized_controls);

  bool GetNearestFrontObstacles(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      int time_index, State ego_state,
      const ObstacleSLCache& obs_sl_cache,
      ObstacleInfo* const nearest_obstacle);

  ObstacleSLCache PrecomputeObstacleSLCache(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      double start_time, int horizon, double time_step,
      const std::unordered_map<std::string, TrackedObstacleState>&
          tracked_obstacles);

  void LimitLongitudinalControl(double dt, double last_acc,
                                double* const desired_acc);

  void LimitLateralControl(double dt, double velocity, double last_steer_angle,
                           double* const steer_angle);

  bool GetOptimizedTrajectory(
      const std::vector<State>& optimized_state,
      const std::vector<Control>& optimized_control,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool GenerateEmergencyStopTrajectory(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  void MakeStopDecision(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  void MakeStopDecisionForRightTurn(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool IsJaywalkingPedestrian(
      const Obstacle* obst_ptr,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  void UpdateObstacleTracking();

  void GenerateLaneCandidates(const LaneTaskInfo& task_info,
                               std::vector<CandidateTrajectory>* candidates);

  bool GenerateCandidatesByPathSpeedData(
      const LaneTaskInfo& task_info,
      std::vector<CandidateTrajectory>* candidates);

  // 把 EUDM 的 opt_future 转成本车道的候选初始解。只接收 target_lane_id 落在本
  // 车道的 future；本车道没有对应 future 时返回 false，由调用方回退。
  bool GenerateCandidatesByEudm(
      const LaneTaskInfo& task_info, Frame* const frame,
      std::vector<CandidateTrajectory>* candidates);

  // EUDM ego_trajectory(步长 sim_time_step) → MCTO 的 horizon+1 个 state 与
  // horizon 个 control(步长 time_step)。
  bool ResampleEudmTrajectory(
      const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>&
          ego_trajectory,
      std::vector<State>* ref_traj, std::vector<Control>* ref_controls) const;

  // 在 t 处线性插值 EUDM 轨迹；t 超出轨迹末端返回 false，由调用方外推。
  bool InterpolateEudmState(
      const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>& traj,
      double t, State* out) const;

  // EUDM 每个仿真步内控制量为常值，且第 k 个点携带的是把 k-1 推到 k 所用的控制，
  // 因此按零阶保持取样：找到入边覆盖 t_mid 的那个采样点。
  void SampleEudmControl(
      const google::protobuf::RepeatedPtrField<CandidateTrajectoryPoint>& traj,
      double t_mid, Control* out) const;

  // 动作序列签名，用于剔除会解出同一条轨迹的重复 future。
  static std::string ActionSequenceSignature(const ActionSequence& seq);

  MultiCandiTrajOptimizerConfig::InitialTrajSource ResolveInitialTrajSource()
      const;

 private:
  pnc::TruckConfig truck_config_;
  MultiCandiTrajOptimizerConfig task_config_;
  AdmmIlqrSolver admm_ilqr_solver_;
  TrajectoryEvaluator evaluator_;

  std::vector<CandidateTrajectory> candidates_;
  std::unordered_map<std::string, std::shared_ptr<ReferenceLineInfo>>
      reference_line_map_;
  pnc::TrajectoryPoint planning_start_point_;
  State init_state_;
  pnc::SLPoint truck_sl_;
  std::string last_best_lane_id_;
  std::unordered_map<std::string, TrackedObstacleState> tracked_obstacles_;
  double prev_frame_timestamp_ = -1.0;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_