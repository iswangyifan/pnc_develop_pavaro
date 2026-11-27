/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_

#include <deque>
#include <unordered_map>
#include <unordered_set>

#include "tasks/task.h"
#include "common/data_manager/data_manager.h"
#include "truck_config.pb.h"
#include "eudm.pb.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/bicycle_model.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_post_optimizer.h"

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
  bool ProcessPathSpeedPostOptimization(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      Frame* const frame);

  void DrawPathSpeedPostOptimizationDebugInfo(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  pnc::Chart* FindDebugChart(const std::string& title) const;

  pnc::Line* AddSctoDebugLine(pnc::Chart* const chart) const;

  void AddSctoPoint(pnc::Chart* const chart, pnc::Line* const line,
                    double x, double y) const;

  double GetSctoDebugReferenceS(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::PathPoint& path_point) const;

  void Prepare(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame);

  // 按自车车道方向统计持续向自车横移的车辆，写入 closing_speed_，并行求解前调用
  void UpdateClosingVehicles(Frame* const frame);
  using LatHistory =
      std::unordered_map<std::string, std::deque<std::pair<double, double>>>;
  // Appends (now, l) to key's history carried over from prev into cur, and
  // returns the l rate over the last ~1 s; NaN if it spans less than 0.5 s
  static double LatRate(const std::string& key, double now, double l,
                        LatHistory* prev, LatHistory* cur);

  // 按参考线统计持续向其横移的车辆，写入 approaching_speed_，供约束层确认切入；
  // 并行求解前调用。
  void UpdateApproachingVehicles(Frame* const frame);

  // 统计各障碍物连续出现的帧数，写入 track_ages_，并行求解前调用
  void UpdateTrackAges(Frame* const frame);

  // 遍历 opt_future 生成候选：定位目标车道的参考线、重采样初始解、剔除重复。
  std::vector<CandidateTrajectory> BuildCandidates(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool BuildCandidateFromFuture(
      Frame* const frame, const Future& future, const std::string& tag,
      std::shared_ptr<ReferenceLineInfo> const fallback,
      CandidateTrajectory* const candidate) const;

  // target_lane_id → 参考线。id 为空时回退自车道，仍找不到则用 fallback。
  std::shared_ptr<ReferenceLineInfo> ResolveReferenceLine(
      Frame* const frame, const std::string& lane_id,
      std::shared_ptr<ReferenceLineInfo> const fallback) const;

  // 逐候选并行求解 ADMM-iLQR，剔除失败的候选。
  bool SolveCandidates(
      Frame* const frame, std::vector<CandidateTrajectory>* candidates,
      std::vector<std::vector<State>>* all_optimized_states,
      std::vector<std::vector<Control>>* all_optimized_controls,
      std::vector<std::vector<ConstraintProjection::StepBoundInfo>>* all_step_bounds,
      std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>>* all_obstacle_bounds);

  bool EvaluateAndOutput(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<std::vector<State>>& all_optimized_states,
      const std::vector<std::vector<Control>>& all_optimized_controls,
      const std::vector<std::vector<ConstraintProjection::StepBoundInfo>>& all_step_bounds,
      const std::vector<std::vector<ConstraintProjection::ObstacleBoundInfo>>& all_obstacle_bounds);

  // EUDM 断供时用上一帧被采纳的轨迹向前平移一个周期顶上；连续断供超过阈值
  // 才降级到紧急停车。
  bool FallbackToLastTrajectory(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  // 候选全部被拒时输出制动最强的被拒候选；无完整解时返回 false
  bool OutputHardestBraking(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  // 过最低速点后不再加速，按最低速沿原路径行驶，避免兜底发布被拒候选时先刹后
  // 急加速（L4-42326）。
  void HoldLowestSpeed(std::vector<State>* states,
                       std::vector<Control>* controls) const;

  // 选定候选里因切入、挤压、无空间或近停在路径上而退让/刹停的目标，写给制动
  // 预充压判断。
  static void SummarizeBrakeRisk(
      const std::vector<ConstraintProjection::ObstacleBoundInfo>& bounds,
      double time_step, BrakeRiskInfo* risk);

  // 轨迹整段走过的路程
  static double PathLength(const std::vector<State>& states);

  // 紧急停车的减速度（正值）
  static double EmergencyStopDecel();

  // 加加速度与横向加加速度限幅，紧急停车轨迹生成用。
  void LimitLongitudinalControl(double dt, double last_acc,
                                double* const desired_acc);

  void LimitLateralControl(double dt, double velocity, double last_steer_angle,
                           double* const steer_angle);

  bool GetOptimizedTrajectory(
      const std::vector<State>& in_state,
      const std::vector<Control>& in_control,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  // 领航车后轴越过硬边界时锁住刹停，停稳且不再越过满 2 s 才松开（L4-44968）；
  // 只在自动驾驶中判；近 3 帧有越过就刹，近 5 帧有 3 帧越过才锁住（L4-46209）
  void UpdateLeaderCrossStop(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);
  // 路径不变，速度按紧急停车减速度刹到 0；原轨迹刹得更狠时照原轨迹
  void BrakeAlongPath(std::vector<State>* const states,
                      std::vector<Control>* const controls);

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

  // EUDM ego_trajectory(步长 sim_time_step) → MCTO 的 horizon+1 个 state 与
  // horizon 个 control(步长 time_step)。
  bool ResampleEudmTrajectory(
      const EudmTrajectory& ego_trajectory, std::vector<State>* ref_traj,
      std::vector<Control>* ref_controls) const;

  // 动作序列签名，用于剔除会解出同一条轨迹的重复 future。
  static std::string ActionSequenceSignature(const ActionSequence& seq);

 private:
  pnc::TruckConfig truck_config_;
  MultiCandiTrajOptimizerConfig task_config_;
  TrajectoryEvaluator evaluator_;
  PathSpeedPostOptimizer path_speed_post_optimizer_;

  std::vector<CandidateTrajectory> candidates_;
  pnc::TrajectoryPoint planning_start_point_;
  State init_state_;
  pnc::SLPoint truck_sl_;
  std::string last_best_lane_id_;

  // 上一帧被采纳的轨迹，EUDM 断供时向前平移一个周期顶上。
  std::vector<State> last_states_;
  std::vector<Control> last_controls_;
  // last_states_ 所在帧的定位，复用前据此换到当帧车体系
  pnc::LocalizePose last_pose_;
  int consecutive_fallback_count_ = 0;
  // 领航车越过硬边界的刹停、锁住标志，锁住后停稳且不再越过的起始时刻（未开始为
  // -1），近几帧是否越过（最低位为本帧）
  bool leader_cross_stop_ = false;
  bool leader_cross_latched_ = false;
  double leader_cross_clear_time_ = -1.0;
  unsigned int leader_cross_history_ = 0;

  // 本帧被拒候选中路程最短（制动最强）的一个，由 SolveCandidates 写入
  std::vector<State> hardest_states_;
  std::vector<Control> hardest_controls_;
  std::string hardest_lane_id_;
  std::string hardest_label_;

  // 各车连续向自车横移的帧数，及本帧达标车辆朝自车的横向速度
  std::unordered_map<std::string, int> closing_frames_;
  // Recent (time, l) per obstacle, for position-checked lateral speeds:
  // closing on the ego lane (reset when it changes), approach per reference
  LatHistory closing_l_hist_;
  LatHistory approach_l_hist_;
  std::string closing_lane_id_;
  ClosingVehicles closing_speed_;
  // 同上，按参考线量：键是 ConstraintProjection::ApproachKey。
  std::unordered_map<std::string, int> approaching_frames_;
  ApproachingVehicles approaching_speed_;
  TrackAges track_ages_;
  // 上一帧任一候选判守位超车的慢车，SolveCandidates 末尾刷新
  SlowOvertakers slow_overtakers_;

  // 当前帧最优候选的约束边界数据，用于可视化
  std::vector<ConstraintProjection::StepBoundInfo> last_step_bounds_;
  std::vector<ConstraintProjection::ObstacleBoundInfo> last_obstacle_bounds_;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_MULTI_CANDI_TRAJ_OPTIMIZER_H_
