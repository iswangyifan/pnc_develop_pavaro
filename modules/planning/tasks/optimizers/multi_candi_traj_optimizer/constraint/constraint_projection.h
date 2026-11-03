/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

#include <limits>

namespace deepway {
namespace planning {

class ConstraintProjection {
 public:
  ConstraintProjection() = default;
  ~ConstraintProjection() = default;

  void Init(const MultiCandiTrajOptimizerConfig& config);

  // 本候选的 EUDM 决策，CollectObstacles 之前调用。allow_cross_lane 为 false
  // 时参考点不得越出车道线。
  void SetEudmDecision(const EudmScenario* scenario, bool allow_cross_lane) {
    selector_.SetEudmScenario(scenario);
    has_eudm_decision_ = scenario != nullptr;
    eudm_allow_cross_lane_ = allow_cross_lane;
  }

  // 持续往自车这边横移的车，BuildStepConstraints 之前调用。
  void SetClosingVehicles(const ClosingVehicles* closing) {
    closing_ = closing;
  }

  // 持续往各参考线横移的车，BuildStepConstraints 之前调用。
  void SetApproachingVehicles(const ApproachingVehicles* approaching) {
    approaching_ = approaching;
  }

  // ApproachingVehicles 的键
  static std::string ApproachKey(const std::string& ref_id,
                                 const std::string& obs_id) {
    return ref_id + "|" + obs_id;
  }

  // 挑出本候选需要建约束的障碍物，并采样它们的逐步预测。
  bool CollectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 建本候选的空间约束：碰撞多边形，以及由它们和路沿导出的半平面。半平面
  // ADMM 内不变——迭代中改绕行侧别或线性化点会产生极限环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 按 X 的位姿重建硬边界半平面：牵引车四角对真实边界折线逐点线性化。路沿只
  // 和位置有关，车减速、横移后约束要跟着车走，所以求解器会按当前轨迹再调几次。
  void UpdateHardBoundaryPlanes(const std::vector<State>& X);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  // 一步控制的上下限：幅值、a >= -v/dt，以及相对上一步的转角速率。
  // v 是这一步起点的车速；静止制动保持不是负运动学加速度。
  void ControlBounds(const Control& u_prev, double v, Control* const lo,
                     Control* const hi) const;

  bool ProjectState(const std::vector<State>& X_traj,
                    const std::vector<State>& X_ref,
                    AdmmData* const admm_data);

  // X 对按 X_ref 航向缓存的碰撞多边形的最大穿透（米），ADMM 迭代诊断用。剪枝
  // 按 X_ref 判、这里查的是 X_，够得着的步会补建多边形，免得闸门被剪枝漏掉。
  double MaxPenetration(const std::vector<State>& X);

  // 把种子投到挤压车的墙内和硬边界内，速度不动、航向按新位置重算。种子往它
  // 身上走、或压着路沿走时，ADMM 从种子拉不了这么远，跟踪代价还一直往外拽，
  // 得先让种子守住。BuildStepConstraints 之后调用；种子都没压返回 false、不改动。
  bool ShapeReference(std::vector<State>* X_ref) const;

  // X 越过障碍物墙（含退让后的）的最大量，米。墙才是投影真正执行的要求：墙按
  // 可达量封顶、不可行时还会退让，拿含完整余量的多边形量穿透降不到 0，判不了
  // 收敛。
  // step_viol 非空时回传每步的越界量。
  double MaxWallViolation(const std::vector<State>& X,
                          std::vector<double>* const step_viol = nullptr) const;

  // 出口验收：按输出航向和速度重建自车轮廓后的穿透量。full 含安全余量，body
  // 只算物理车身；body 压过硬间距即 rejected。数据不合法时两者置 inf 并拒。
  // 自车已停住的步不查：那时的穿透是对方走上来的。
  struct PenetrationCheck {
    double full = 0.0;
    double body = 0.0;
    // 停车让行目标的含余量穿透，停车让行按它留余量。
    double stop_full = 0.0;
    bool rejected = false;
  };
  PenetrationCheck CheckOutputPenetration(const std::vector<State>& X) const;

  // 出口验收：输出位置对两层横向边界的越界量（米）。lane 含车道钳位，只是偏
  // 好，越界只报不拒。road 是路沿；判拒看的是 excess——输出比种子多越出去的
  // 量，因为种子越界到硬间距以内是允许的，输出不能连这点都不给。
  struct RoadCheck {
    double road = 0.0;
    double excess = 0.0;
    double lane = 0.0;
    // 超出避让上限的量，只报不拒。
    double avoid = 0.0;
    // 车身四角离真实硬边界（路沿/护栏/自然边界/沟）不足 0.5 m 间距的量，不扣
    // 种子；前 3 s 越过边界本身的才算进 excess 拒掉。
    double hard = 0.0;
    // 车身按输出航向摆放还会多伸出多少。约束按种子航向线性化，只报不判。
    double heading_extra = 0.0;
    bool rejected = false;
    bool lane_exceeded = false;
    // 越界最深那一步的现场，用来分辨"走廊太窄"和"走廊放错位置"。
    int worst_step = -1;
    double worst_width = 0.0;  // 路沿区间宽度
    double worst_seed = 0.0;   // 建约束用的种子在这一步的越界量
    double worst_psi = 0.0;    // 输出航向与道路的夹角，rad
  };
  // 没有有效边界时三个量都置 inf 并拒。exact_hard 为 false 时硬边界按当前半平
  // 面量，迭代中判收敛用；出口验收要传 true，按真实折线量。
  RoadCheck CheckRoadViolation(const std::vector<State>& X,
                               bool exact_hard = false) const;

  // 上一次 z-update 中半平面交集为空的步数。
  int infeasible_steps() const { return infeasible_steps_; }
  // 本次建约束里路窄到放不下车身、被折成一条线的步数。
  int road_too_narrow_steps() const { return road_too_narrow_steps_; }
  // 种子出界、边界从第几步起被停用；没停用返回 -1。
  int lane_dropped_step() const { return lane_dropped_step_; }
  int road_dropped_step() const { return road_dropped_step_; }
  // 取不到可信边界（如掉头时参考线与车道近乎正交）而没建约束的步数。
  int bound_missing_steps() const { return bound_missing_steps_; }
  double worst_infeasibility() const { return worst_infeasibility_; }
  // 本候选里要停到它后面的目标（横穿、绕不过去），非空时求解器不进 ADMM。
  const std::vector<std::string>& stop_ids() const { return stop_ids_; }
  // 加速度下限，即最大减速度（负值）。
  double acc_min() const { return u_min_(0); }
  // 刹车时减速度爬升的 jerk（负值，-inf 表示瞬间到位）。
  double brake_jerk() const { return brake_jerk_; }

  // 每步横向边界数据，用于可视化
  struct StepBoundInfo {
    Position n = Position::Zero();  // 参考线左法向
    Position proj_point = Position::Zero();  // 参考线上的投影点
    double lo = 0.0;                // n·x 的下界（含车道钳位）
    double hi = 0.0;                // n·x 的上界（含车道钳位）
    double road_lo = 0.0;           // 硬路沿下界
    double road_hi = 0.0;           // 硬路沿上界
    bool has_bound = false;         // 这一步是否建了约束
    bool road_hard = false;         // road_lo/road_hi 是否来自地图
  };
  std::vector<StepBoundInfo> GetStepBounds() const;

  // 障碍物边界数据，用于可视化
  struct ObstacleBoundInfo {
    std::string obstacle_id;                 // 障碍物 ID
    std::vector<std::vector<Position>> polygons_per_step;  // 每步的碰撞多边形顶点
  };
  std::vector<ObstacleBoundInfo> GetObstacleBounds() const;

 private:
  // 起点左右越界量的剩余恢复余量，顺序为下界 / 上界。
  Position RoadRecovery(int step) const;
  // 起点越界量在第 step 步还剩的比例。
  double RecoveryDecay(int step) const;

  // 从 (v0, a0) 起刹车：加速度按 brake_jerk_ 降到 -decel 后保持，到停为止。
  // acc 是每步加速度（n 个），s、v 是每步起点的路程和车速（n+1 个）。
  void BrakeProfile(double v0, double a0, double decel, int n,
                    std::vector<double>* const acc, std::vector<double>* const s,
                    std::vector<double>* const v = nullptr) const;

  // 每步的 Minkowski 碰撞多边形，自车轮廓按 X_ref 的航向摆放。
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 按 obs.treatment 的 lon、lat 在冲突窗口内产生安全半平面。纵向墙退得到它
  // 后面的步不再建横向墙，lat.hold 的除外。
  void AppendObstacleHalfPlanes(const ConstraintObstacle& obs,
                                const std::vector<State>& X_ref);

  // 侧护栏：种子整个在它一侧、余量也够的步，加一道不许比种子更近的墙。种子本
  // 身满足它，只拦被别的障碍物推过来的横移。建了返回 true。
  bool AppendGuardPlane(int step, const ConvexCollisionPoly& full,
                        const ConvexCollisionPoly& geo, const Position& p_ref,
                        const Position& n_ego);

  // 某步交集为空时，把障碍物半平面从"含舒适余量"逐级退向"车身 + 硬间距"。
  void RelaxInfeasibleSteps(const std::vector<State>& X_ref);

  // 路沿左右两条半平面，在 X_ref[i] 的参考线投影点处线性化。
  void AppendRoadHalfPlanes(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 把 z_x 的 xy 分量投到每步半平面的交集上
  void ProjectXyHalfPlanes(AdmmData* const admm_data);

  // 沿法向最多只要求离开种子 reach。
  HalfPlane ReachableHalfPlane(const Position& n, double b_full,
                               const Position& p_ref, double reach) const {
    return {n, std::min(b_full, n.dot(p_ref) + reach)};
  }

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  // 本候选怎么处理这个障碍物，不改任何状态。读不到几何信息时给 kBlocked，
  // 不能一条都不加。
  ObstacleTreatment DecideTreatment(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const;

  // 原始预测里目标边缘压进参考线半个自车宽以内的第一步（entry），和压进至少
  // kCutInMinDepth 的第一步（deep），没有为 -1。
  void CutInSteps(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                  const ConstraintObstacle& obs, int* const entry,
                  int* const deep) const;

  // 种子从哪一步起和它车身重叠（死区内的也算），没有返回 -1。
  int SeedOverlapStep(const ConstraintObstacle& obs,
                      const std::vector<State>& X_ref) const;

  // 第 0 步它和自车车身按自车航向量的横向净距，负值是横向有重叠。
  double LateralGapAtStart(const ConstraintObstacle& obs,
                           const State& x0) const;

  // 冲突目标相对种子的运动量，DecideTreatment 里算一次，判让不让都读它。
  struct ObsKinematics {
    // 每步自车车头到它车尾的纵向车距，负值是纵向重叠；取不到自车轮廓为 -inf
    std::vector<double> lon_gap;
    // 此刻的纵向速度差，正值是它比自车快
    double dv = 0.0;
    // 此刻的横向净距，见 LateralGapAtStart
    double lat_gap = 0.0;
    // 跨帧确认过的往自车靠的横速，没在靠为 0
    double closing_speed = 0.0;
    // 跨帧确认过的往本参考线横移的横速，没在靠为 0
    double approach_speed = 0.0;
    // 纵向余量，按起点车速
    double lon_margin = 0.0;
  };
  ObsKinematics Kinematics(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref) const;

  // 它的预测信到第几秒：冲突晚于这个时间才出现的，按远端处理不绕也不刹。
  double TrustTime(Frame* const frame,
                   std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                   const ConstraintObstacle& obs,
                   const ObsKinematics& kin) const;

  // 种子在第 step 步之前按起点航向往 dir 一侧（1 左 / -1 右）横移超过
  // kSeedTowardTol。按自车量不按路量：评估里比的是谁离它更近。
  static bool SeedMovesToward(const std::vector<State>& X_ref, int step,
                              int dir);

  // 是否横穿参考线：在动，按原始预测压进参考线半个车宽以内，且与切向夹角够大。
  // 是则返回压进来的那一步，否则 -1。
  int CrossingStep(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                   const ConstraintObstacle& obs) const;

  // 原始预测第 step 步的车身离参考线的横向距离（骑线为 0），并回传位姿和 s。
  // 失败返回 false。
  bool RawEdgeL(const ReferenceLine& ref_line, const ConstraintObstacle& obs,
                int step, pnc::PathPoint* const pose, double* const s,
                double* const edge_l) const;

  // 自车刹车、目标第 step 步压进参考线后两车的最小纵向车距，负值即刹不住。
  // full_brake 按最大减速度（停车求解的能力），否则按 kLonDecelLimit（纵向
  // 墙的退让能力）。
  double MinGapWhenBraking(const ObsKinematics& kin, int step,
                           bool full_brake) const;

  // 第 step 步自车车头到目标车尾的纵向车距，取不到自车轮廓时返回负无穷。
  double LonGapAt(const ConstraintObstacle& obs,
                  const std::vector<State>& X_ref, int step) const;

  // 车尾领先自车车头超过纵向余量、比自车快，且前 3 s 预测里一直如此。
  bool StaysAhead(const ObsKinematics& kin) const;

  // 自车按种子走，它的车尾在 kFasterPassTime 内领先车头一个纵向余量的第一
  // 步，到不了返回 -1。
  int PassAheadStep(const ObsKinematics& kin) const;

  // 挤压车是不是要切进来：持续往自车这边靠、按现在的横速 5 s 内会贴上，且
  // 贴上之前不靠自车刹车它就整个到了车头前面。contact_step 返回贴上那一步。
  bool IsClosingCutIn(const ConstraintObstacle& obs, const ObsKinematics& kin,
                      int* const contact_step) const;

  // 从 side 这一侧绕开时，它往自车靠的横速，没在靠返回 0。
  static double SideClosingSpeed(const ConstraintObstacle& obs,
                                 const ObsKinematics& kin, const State& x0,
                                 int side);

  // 参考轨迹陷进 polys 最深的那一步，没有则 -1。同时回传冲突起始步和累计步
  // 数，让调用方判来不来得及躲。i=0 是固定初始状态，不参与判定。
  int WorstConflictStep(const std::vector<ConvexCollisionPoly>& polys,
                        const std::vector<State>& X_ref,
                        double* const worst_penetration,
                        const std::vector<char>* const skip = nullptr,
                        int* const first_step = nullptr,
                        int* const conflict_steps = nullptr) const;

  // 离 xy_point 最近的车道中心线参考线；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point) const;

  // 横向可行区间，都是本参考线上的绝对 l。road 是路沿，motion 再收进车道线。
  struct LateralBounds {
    double road_min = 0.0;
    double road_max = 0.0;
    // 地图路沿在硬间距外两侧再多留的量，只收求解走廊，冲突时可退。
    double road_extra = 0.0;
    double motion_min = 0.0;
    double motion_max = 0.0;
    // 避让上限：车身外缘最多出车道线 0.5m；本参考线的车身已出车道或没有车道
    // 时，两侧各取车道与虚拟车道外扩后更宽的那个。不比查询点更紧。
    double avoid_min = 0.0;
    double avoid_max = 0.0;
    // 查询点在两侧上限外的距离（在里面为 0），判种子出界用。
    double avoid_out_min = 0.0;
    double avoid_out_max = 0.0;
    // 查询点的 l 及其投影脚点、左法向，省掉调用方再投影一次。
    double ref_l = 0.0;
    Position proj_point = Position::Zero();
    Position proj_normal = Position::Zero();
    // 路宽是不是来自地图车道。编队虚拟线的路宽是拍出来的，不算硬安全边界。
    bool road_from_map = false;
  };

  // 以 xy_point 为后轴中心、ego_heading 为航向解出两组边界。地图路沿由四个车
  // 身角点各自 s 处的路宽共同收缩，虚拟线只扣硬间距；step 用于车道线恢复。
  bool ComputeLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double ego_heading, int step,
      LateralBounds* const bounds) const;

  // 第 step 步的横向边界，路沿、车道、避让上限都放出起点恢复余量。判侧别和建
  // 路沿半平面共用。
  LateralBounds RecoveredBounds(int step) const;
  // 真实硬边界在第 step 步允许参考点横向到达的区间（本参考线上的绝对 l），
  // 由硬边界半平面换算。p_ref 是这一步的种子位置，b 给出它的 l 和法向。
  void HardLateralRange(int step, const Position& p_ref,
                        const LateralBounds& b, double* const lo,
                        double* const hi) const;
  // 路沿多留那层的左右边，b 须来自 RecoveredBounds。
  void ExtraEdges(int step, const LateralBounds& b, double* const lo,
                  double* const hi) const;

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  // 打满方向时的曲率
  double kappa_max_ = 0.0;
  double brake_jerk_ = -std::numeric_limits<double>::infinity();
  // 本候选自车从起点按 jerk 刹车的路程和车速，kLonDecelLimit 和最大减速度
  // 各一份，刹到停为止。
  std::vector<double> brake_s_;
  std::vector<double> brake_v_;
  std::vector<double> brake_s_full_;
  std::vector<double> brake_v_full_;
  int horizon_;
  double dt_;

  ObstacleSelector selector_;
  bool has_eudm_decision_ = false;
  bool eudm_allow_cross_lane_ = true;
  const ClosingVehicles* closing_ = nullptr;
  const ApproachingVehicles* approaching_ = nullptr;
  // 自车在本候选参考线上的横向位置，BuildStepConstraints 入口处刷新。
  double ego_l_ = 0.0;
  Position initial_road_violation_ = Position::Zero();
  // 起点在硬间距和多留那层之间的部分，单独恢复。
  Position initial_extra_violation_ = Position::Zero();
  // 种子逐步走过的路程和收回起点越界要走的路程；为空时按时间收回。
  std::vector<double> recovery_s_;
  double recovery_dist_ = 0.0;
  // 本帧硬边界间距，按起点车速取。
  double hard_buffer_ = 0.5;
  int road_too_narrow_steps_ = 0;
  int bound_missing_steps_ = 0;
  int lane_dropped_step_ = -1;
  int road_dropped_step_ = -1;
  // 种子出避让上限的第一步（两侧各一个），-1 表示没出。
  int avoid_dropped_min_step_ = -1;
  int avoid_dropped_max_step_ = -1;
  // 每步边界只算一次（已按上面停用避让上限），判绕行侧别和路沿半平面共用；
  // ok 为 0 表示这步取不到。
  std::vector<LateralBounds> step_bounds_;
  std::vector<char> step_bounds_ok_;
  std::vector<std::string> stop_ids_;

  // 每步的横向边界，出口验收核对它。lo/hi 是实际写进 step_half_planes_ 的那
  // 对（含车道钳位），road_lo/road_hi 是里面那层硬路沿。
  struct StepRoadBound {
    Position n = Position::Zero();  // 参考线左法向
    Position proj_point = Position::Zero();  // 参考线上的投影点
    double lo = 0.0;                // n·x 的下界
    double hi = 0.0;                // n·x 的上界
    double road_lo = 0.0;
    double road_hi = 0.0;
    double avoid_lo = 0.0;
    double avoid_hi = 0.0;
    // 这一步到底建没建横向边界。种子已经出界的步会整个停用。
    bool has_bound = false;
    // road_lo/road_hi 来自地图才是硬边界，出口验收只认这种。
    bool road_hard = false;
    // 建约束时种子在这一步的法向投影，排查越界时用来对比输出。
    double seed_proj = 0.0;
    // 建约束时车身相对道路的左右伸出，用来估算输出航向下会多出多少。
    double reach_left = 0.0;
    double reach_right = 0.0;
    double theta_road = 0.0;
    bool valid = false;
  };
  std::vector<StepRoadBound> step_road_;

  // 余量类别，决定自车轮廓按多少外扩。
  enum MarginClass { kVehicle = 0, kOcc, kSmall, kVulnerable, kMarginClasses };
  // with_small 为 false 时静止小目标按车辆算，出口验收一直是这个口径。
  static MarginClass ClassOf(const ConstraintObstacle& obs,
                             bool with_small = true);
  // 各类余量的逐步自车轮廓和外接距离，用到哪类才建。
  struct FootprintSet {
    EgoFootprints fp[kMarginClasses];
    double reach[kMarginClasses] = {};
  };
  // 按 X 的航向建 c 类轮廓，余量按 X[0] 的车速取；已建过就跳过。
  void EnsureFootprint(MarginClass c, const std::vector<State>& X,
                       FootprintSet* const set) const;

  // 建一步的碰撞多边形。BuildCollisionPolygons 与 MaxPenetration 的补建共用。
  void BuildPolyAt(ConstraintObstacle* const obs, int i,
                   const EgoFootprints& fp, std::vector<PolyPoint>* const body);
  // 让行时换回原始预测并重建碰撞多边形。EUDM 推演假设对方给自车让路，自车
  // 真让了，这个前提就不成立。
  void UseRawPrediction(ConstraintObstacle* const obs);
  // 找出挤压车：有车道线、和自车车身纵向重叠、净距不到横向余量。它贴在旁边，
  // 不能指望它按 EUDM 推演让开，换原始预测、取满时域。
  void MarkSqueezing(Frame* const frame, const std::vector<State>& X_ref);
  // 静止的路障、指示牌、杆子这类小目标，横向余量比车辆少一截
  static bool IsStaticSmall(const ConstraintObstacle& obs);
  // 预测全程几乎不动
  static bool IsStationary(const ConstraintObstacle& obs);
  // 路沿、护栏、自然边界、沟是硬边界，领航车出过也不能跟。
  static bool IsHardRoadBoundary(const pnc::RoadBoundaryPointType type);

  // 一侧真实边界折线里本候选够得着的一段。road_on_right 表示顺着点序走路在
  // 右手边。
  struct HardBoundarySide {
    std::vector<Position> points;
    std::vector<pnc::RoadBoundaryPointType> types;
    bool road_on_right = true;
    // 起点车身已越过硬间距的量，按道路恢复的节奏放开。
    double initial_violation = 0.0;
  };
  // 取本帧边界折线、定方向、算起点越界量，BuildStepConstraints 里调。
  void PrepareHardBoundary(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);
  // 点 c 到一侧边界的有向距离（路内为正）和把它推回路内的单位法向。最近点
  // 不是硬类型时返回 false。
  static bool HardBoundaryDistance(const HardBoundarySide& side,
                                   const Position& c, double* const dist,
                                   Position* const n);
  // 同上，不分类型，type 是最近点所在段的类型（两端都硬才是硬类型）。
  static bool BoundaryDistance(const HardBoundarySide& side, const Position& c,
                               double* const dist, Position* const n,
                               pnc::RoadBoundaryPointType* const type);
  // 牵引车四角相对后轴的偏移，按航向 theta 摆好。
  void TractorCornerOffsets(double theta,
                            std::vector<Position>* const offsets) const;
  // 第 step 步允许多越的量（起点就越界时）。
  double HardAllowance(const HardBoundarySide& side, int step) const {
    return side.initial_violation * RecoveryDecay(step);
  }
  std::vector<HardBoundarySide> hard_sides_;
  // 每步的硬边界半平面，投影时和 step_half_planes_ 一起解。
  std::vector<std::vector<HalfPlane>> step_hard_planes_;
  // 投影时拼两组半平面用，免得每轮分配。
  std::vector<HalfPlane> plane_buffer_;

  std::vector<ConstraintObstacle> obstacles_;

  // BuildCollisionPolygons 留下的逐步自车轮廓与外接距离，供补建复用。
  FootprintSet footprints_;

  // 每步的安全半平面 n·x >= b。BuildStepConstraints 建一次，ADMM 内只读。
  std::vector<std::vector<HalfPlane>> step_half_planes_;
  // 与 step_half_planes_ 对应的退让下界：障碍物取车身 + 硬间距，路沿等于原值。
  std::vector<std::vector<double>> step_relaxed_b_;
  // step_half_planes_[i] 里前多少条是障碍物的墙，其余是路沿。
  std::vector<int> step_obstacle_planes_;
  // step_half_planes_[i] 里属于挤压车的墙的下标。
  std::vector<std::vector<int>> step_squeeze_planes_;
  // 这一步旁边有正在退让的挤压车，路沿不多留。
  std::vector<char> step_squeeze_yield_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
