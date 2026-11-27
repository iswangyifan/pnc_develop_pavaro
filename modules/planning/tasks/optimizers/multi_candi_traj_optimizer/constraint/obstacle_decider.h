/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_DECIDER_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_DECIDER_H_

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/step_walls.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

namespace deepway {
namespace planning {

// 判定一个候选如何处理每个障碍物：不管、绕、让、停。只给结论，不建墙。
class ObstacleDecider {
 public:
  // brake_jerk 为刹车时减速度爬升的 jerk（负值），max_decel 为最大减速度（正值）
  void Init(const MultiCandiTrajOptimizerConfig& config, double brake_jerk,
            double max_decel);

  // 持续向自车横移的车辆
  void SetClosingVehicles(const ClosingVehicles* closing) {
    closing_ = closing;
  }
  // 持续向各参考线横移的车辆
  void SetApproachingVehicles(const ApproachingVehicles* approaching) {
    approaching_ = approaching;
  }
  // 各障碍物连续出现的帧数
  void SetTrackAges(const TrackAges* ages) { track_ages_ = ages; }
  // 上一帧判 kSlowOvertake 的障碍物
  void SetSlowOvertakers(const SlowOvertakers* prev) {
    prev_slow_overtakers_ = prev;
  }

  // ApproachingVehicles 的键
  static std::string ApproachKey(const std::string& ref_id,
                                 const std::string& obs_id) {
    return ref_id + "|" + obs_id;
  }

  // 本次建约束用到的只读数据，DecideTreatment 前设置，仅本次有效
  struct Context {
    // 道路边界，判绕行侧用
    const RoadCorridor* road = nullptr;
    // 每步的墙，此时只有硬边界
    const std::vector<StepWalls>* walls = nullptr;
    // 逐步的自车轮廓（纯车身）
    const std::vector<std::vector<PolyPoint>>* ego_geo = nullptr;
    // X_ref 第 0 步在原始预测里的时刻
    double pred_t0 = 0.0;
  };
  void SetContext(const Context& ctx) { ctx_ = ctx; }

  // 自车从 (v0, a0) 按 jerk 制动到停的路程和车速，kLonDecelLimit 与最大减速度
  // 各一份，判断能否刹住用。
  void PrepareBrakeProfiles(double v0, double a0);

  // 判定本候选如何处理该障碍物，不改状态；取不到几何时给 kBlocked
  ObstacleTreatment DecideTreatment(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const;

 private:
  // 从 (v0, a0) 起刹车：加速度按 brake_jerk_ 降到 -decel 后保持，到停为止。
  // acc 是每步加速度（n 个），s、v 是每步起点的路程和车速（n+1 个）。
  void BrakeProfile(double v0, double a0, double decel, int n,
                    std::vector<double>* const acc, std::vector<double>* const s,
                    std::vector<double>* const v = nullptr) const;

  // 原始预测中目标边缘进入参考线半车宽以内的首步（entry）和侵入至少
  // kCutInMinDepth 的首步（deep），没有为 -1。
  void CutInSteps(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                  const ConstraintObstacle& obs, int* const entry,
                  int* const deep) const;

  // 种子从哪一步起和它车身重叠（死区内的也算），没有返回 -1。
  int SeedOverlapStep(const ConstraintObstacle& obs,
                      const std::vector<State>& X_ref) const;

  // 第 0 步与自车车身沿自车航向量的横向净距，负值为横向重叠
  double LateralGapAtStart(const ConstraintObstacle& obs,
                           const State& x0) const;

  // 冲突目标相对种子的运动量，DecideTreatment 中计算一次
  struct ObsKinematics {
    // 每步自车车头到其车尾的纵向车距，负值为纵向重叠，取不到自车轮廓为 -inf
    std::vector<double> lon_gap;
    // 当前纵向速度差，正值表示比自车快
    double dv = 0.0;
    // 当前横向净距，见 LateralGapAtStart
    double lat_gap = 0.0;
    // 跨帧确认的朝自车横向速度，未靠近为 0
    double closing_speed = 0.0;
    // 跨帧确认的朝本参考线横向速度，未靠近为 0
    double approach_speed = 0.0;
    // 纵向余量，按起点车速
    double lon_margin = 0.0;
  };
  ObsKinematics Kinematics(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref) const;

  // 预测可信时长：冲突晚于此时间出现的按远端处理，不绕行也不制动
  double TrustTime(Frame* const frame,
                   std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                   const ConstraintObstacle& obs,
                   const ObsKinematics& kin) const;

  // 种子在第 step 步前往 dir 侧（1 左 / -1 右）横移超过 kSeedTowardTol。
  // Measured as l change on the ego lane so a seed following a curve does not
  // count (L4-47472); without an ego lane, along the start heading normal.
  static bool SeedMovesToward(const std::vector<State>& X_ref, int step,
                              int dir, const ReferenceLine* lane);

  // 是否横穿参考线：运动中、原始预测进入参考线半车宽以内且与切向夹角足够大；
  // 是则返回进入的那一步，否则 -1。
  int CrossingStep(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                   const ConstraintObstacle& obs) const;

  // 原始预测第 step 步车身到参考线的横向距离（骑线为 0），并回传位姿和 s
  bool RawEdgeL(const ReferenceLine& ref_line, const ConstraintObstacle& obs,
                int step, pnc::PathPoint* const pose, double* const s,
                double* const edge_l) const;

  // 自车制动时、目标第 step 步进入参考线后两车的最小纵向车距，负值即刹不住。
  // full_brake 按最大减速度（停车求解），否则按 kLonDecelLimit（纵向墙退让）。
  double MinGapWhenBraking(const ObsKinematics& kin, int step,
                           bool full_brake) const;

  // 第 step 步自车车头到目标车尾的纵向车距，取不到自车轮廓时返回负无穷。
  double LonGapAt(const ConstraintObstacle& obs,
                  const std::vector<State>& X_ref, int step) const;

  // 车尾领先自车车头超过纵向余量、比自车快，且前 3 s 预测中保持
  bool StaysAhead(const ObsKinematics& kin) const;

  // 自车沿种子行驶时，其车尾在 kFasterPassTime 内领先车头一个纵向余量的首步，
  // 否则 -1。
  int PassAheadStep(const ObsKinematics& kin) const;

  // 挤压车是否将切入：持续向自车靠近、按当前横速 5 s 内贴上，且贴上前无需自车
  // 制动就已完全到车头前方。contact_step 返回贴上的那一步。
  bool IsClosingCutIn(const ConstraintObstacle& obs, const ObsKinematics& kin,
                      int* const contact_step) const;

  // 近乎停住、车身横跨种子路径、种子停住时车头还没过它中部的前方目标
  bool IsStoppedInPath(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref,
      const ObsKinematics& kin, const SLBoundary& obs_sl, int step) const;

  // 并排超车：速度差不小于 kSlowOvertakeMinDv（自车超慢车，或 5 s 内超不完的
  // 快车超自车）、没往自车或参考线靠、当前横向净距不小于最低净距（上一帧已守位
  // 或快车先行则门槛降一档）。余量让不开时守住横向位置，不退到其后方。
  bool IsSlowOvertake(const ConstraintObstacle& obs, const ObsKinematics& kin,
                      int entry_step) const;

  // 从 side 侧绕行时其朝自车的横向速度，未靠近返回 0
  static double SideClosingSpeed(const ConstraintObstacle& obs,
                                 const ObsKinematics& kin, const State& x0,
                                 int side);

  // 参考轨迹侵入碰撞多边形最深的一步，没有则 -1，并回传冲突起始步和累计步数。
  // with_clearance 为 false 只量车身。第 0 步为固定初始状态，不参与判定。
  int WorstConflictStep(const ConstraintObstacle& obs, bool with_clearance,
                        const std::vector<State>& X_ref,
                        double* const worst_penetration,
                        const std::vector<char>* const skip = nullptr,
                        int* const first_step = nullptr,
                        int* const conflict_steps = nullptr) const;

  // 刚出现不到 kNewTrackFrames 帧的运动目标，速度常不准
  bool IsNewTrack(const ConstraintObstacle& obs) const;

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  int horizon_ = 0;
  double dt_ = 0.0;
  double brake_jerk_ = -std::numeric_limits<double>::infinity();
  double max_decel_ = 0.0;
  // 自车从起点按 jerk 限制制动至停车的路程和车速，kLonDecelLimit 与最大减速度
  // 各一份。
  std::vector<double> brake_s_;
  std::vector<double> brake_v_;
  std::vector<double> brake_s_full_;
  std::vector<double> brake_v_full_;

  const ClosingVehicles* closing_ = nullptr;
  const ApproachingVehicles* approaching_ = nullptr;
  const TrackAges* track_ages_ = nullptr;
  const SlowOvertakers* prev_slow_overtakers_ = nullptr;

  Context ctx_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_OBSTACLE_DECIDER_H_
