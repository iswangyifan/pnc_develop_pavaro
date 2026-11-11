/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/eudm_adapter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/step_walls.h"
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

  // 持续向自车横移的车辆，BuildStepConstraints 前调用
  void SetClosingVehicles(const ClosingVehicles* closing) {
    closing_ = closing;
  }

  // 持续向各参考线横移的车辆，BuildStepConstraints 前调用
  void SetApproachingVehicles(const ApproachingVehicles* approaching) {
    approaching_ = approaching;
  }

  // 各障碍物连续出现的帧数，BuildStepConstraints 前调用
  void SetTrackAges(const TrackAges* ages) { track_ages_ = ages; }

  // 上一帧判 kSlowOvertake 的障碍物，BuildStepConstraints 前调用
  void SetSlowOvertakers(const SlowOvertakers* prev) {
    prev_slow_overtakers_ = prev;
  }

  // 本次 BuildStepConstraints 判 kSlowOvertake 的障碍物
  const std::vector<std::string>& slow_overtakers() const {
    return slow_overtakers_;
  }

  // ApproachingVehicles 的键
  static std::string ApproachKey(const std::string& ref_id,
                                 const std::string& obs_id) {
    return ref_id + "|" + obs_id;
  }

  // 选出本候选需建约束的障碍物并采样逐步预测
  bool CollectObstacles(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 建本候选的碰撞多边形及障碍物、路沿半平面。半平面在 ADMM 内不变，迭代中改变
  // 绕行侧或线性化点会产生极限环。
  void BuildStepConstraints(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);

  // 按 X 的位姿重建硬边界半平面：牵引车四角对真实边界折线逐点线性化，求解器
  // 前几轮按当前轨迹调用。
  void UpdateHardBoundaryPlanes(const std::vector<State>& X);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  // 一步控制的上下限：幅值、a >= -v/dt 及相对上一步的转角速率；v 为该步起点车速
  void ControlBounds(const Control& u_prev, double v, Control* const lo,
                     Control* const hi) const;

  bool ProjectState(const std::vector<State>& X_traj,
                    const std::vector<State>& X_ref,
                    AdmmData* const admm_data);

  // X 对碰撞多边形（按 X_ref 航向缓存）的最大穿透（m），供迭代诊断；被剪枝但 X
  // 可能触及的步会补建多边形。
  double MaxPenetration(const std::vector<State>& X);

  // 将种子投影到挤压车墙内和硬边界内，速度不变、航向按新位置重算：种子偏离过远
  // 时 ADMM 拉不回来。BuildStepConstraints 后调用，无需整形时返回 false。
  bool ShapeReference(std::vector<State>* X_ref) const;

  // X 越过障碍物墙（含退让后）的最大量（m），用于判收敛：墙会封顶、退让，按完整
  // 多边形量的穿透降不到 0。step_viol 非空时回传每步越界量。
  double MaxWallViolation(const std::vector<State>& X,
                          std::vector<double>* const step_viol = nullptr) const;

  // 出口验收：按输出航向和速度重建自车轮廓后的穿透量。full 含安全余量，body 仅
  // 车身，body 超过硬间距即拒；数据非法时置 inf 并拒。自车已停住的步不查。
  struct PenetrationCheck {
    double full = 0.0;
    double body = 0.0;
    // 停车让行目标的含余量穿透
    double stop_full = 0.0;
    bool rejected = false;
  };
  PenetrationCheck CheckOutputPenetration(const std::vector<State>& X) const;

  // 出口验收：输出对横向边界的越界量（m）。lane 含车道限制，只报不拒；road 为
  // 路沿，判拒看 excess，即输出比种子多越出的量。
  struct RoadCheck {
    double road = 0.0;
    double excess = 0.0;
    double lane = 0.0;
    // 超出避让上限的量，只报不拒。
    double avoid = 0.0;
    // 车身四角离真实硬边界不足硬间距的量，不扣种子；前 3 s 越过边界本身的计入
    // excess 判拒。
    double hard = 0.0;
    // 车身按输出航向摆放的额外伸出量（约束按种子航向线性化），只报不拒
    double heading_extra = 0.0;
    bool rejected = false;
    bool lane_exceeded = false;
    // 越界最深一步的信息，用于区分走廊过窄和走廊错位
    int worst_step = -1;
    double worst_width = 0.0;  // 路沿区间宽度
    double worst_seed = 0.0;   // 建约束用的种子在这一步的越界量
    double worst_psi = 0.0;    // 输出航向与道路的夹角，rad
  };
  // 无有效边界时置 inf 并拒。exact_hard 为 false 时硬边界按当前半平面量（判收敛），
  // 出口验收传 true，按真实折线量。
  RoadCheck CheckRoadViolation(const std::vector<State>& X,
                               bool exact_hard = false) const;

  // 上一次 z-update 中半平面交集为空的步数。
  int infeasible_steps() const { return infeasible_steps_; }
  // 路宽不足车身、边界退化为一条线的步数
  int road_too_narrow_steps() const { return road_too_narrow_steps_; }
  // 种子出界、边界从第几步起被停用；没停用返回 -1。
  int lane_dropped_step() const { return dropped_.lane; }
  int road_dropped_step() const { return dropped_.road; }
  // 取不到可信边界（如掉头时参考线与车道近乎正交）而没建约束的步数。
  int bound_missing_steps() const { return bound_missing_steps_; }
  double worst_infeasibility() const { return worst_infeasibility_; }
  // 需停在其后方的目标（横穿、绕不过去），非空时求解器不进 ADMM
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

  // 每步的 Minkowski 碰撞多边形（纯车身），自车轮廓按 X_ref 的航向摆放；余量
  // 记在 obs.clearance。
  void BuildCollisionPolygons(const std::vector<State>& X_ref);

  // 按 obs.treatment 在冲突窗口内建安全半平面；纵向墙能退到其后方的步不再建横向
  // 墙（lat.hold 除外）。
  void AppendObstacleHalfPlanes(const ConstraintObstacle& obs,
                                const std::vector<State>& X_ref);

  // 侧向护栏：种子完全在其一侧且余量足够的步，加一道净距不小于种子的墙，只限制
  // 被其他障碍物推过来的横移。建了返回 true。
  bool AppendGuardPlane(int step, const InflatedPoly& full,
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

  // 一条障碍物墙。量都沿法向 n（n·x）：full 含余量的位置，hard 车身 + 硬间距的
  // 位置，seed 种子位置，reach 种子沿法向最多能挪多远。
  static Wall ObstacleWall(const Position& n, double full, double hard,
                           double seed, double reach);

  // 并排守位墙的附加限制，均为沿墙法向的位置，不用的保持默认值
  struct HoldLimits {
    // 不比当前净距更近
    double floor = -std::numeric_limits<double>::infinity();
    // 按其横速外推后的位置
    double pushed = -std::numeric_limits<double>::infinity();
    // 至多保持自车当前横向位置
    double cap = std::numeric_limits<double>::infinity();
  };
  // 依次按 floor、pushed 抬高，再按 cap 封顶
  static void ApplyHoldLimits(const HoldLimits& lim, Wall* const wall);

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  // 判定本候选如何处理该障碍物，不改状态；取不到几何时给 kBlocked
  ObstacleTreatment DecideTreatment(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ConstraintObstacle& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref) const;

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

  // 种子在第 step 步前相对起点航向往 dir 侧（1 左 / -1 右）横移超过
  // kSeedTowardTol，按自车系而非道路量。
  static bool SeedMovesToward(const std::vector<State>& X_ref, int step,
                              int dir);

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

  // 正被超的慢车：比自车慢、没往自车或参考线靠、当前横向净距不小于最低净距
  // （上一帧已判则门槛降一档）。余量让不开时守住横向位置超过去，不退到其后方。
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

  // xy_point 所在的车道中心线参考线：点要在车道边线外 margin 以内，自车当前车道
  // 优先，否则取横向最近的；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point, double margin) const;

  // 横向可行区间，均为本参考线上的绝对 l。road 为路沿，motion 再收到车道线内
  struct LateralBounds {
    double road_min = 0.0;
    double road_max = 0.0;
    // 地图路沿在硬间距外再多留的量，只收窄求解走廊，冲突时可退让
    double road_extra = 0.0;
    double motion_min = 0.0;
    double motion_max = 0.0;
    // 避让上限：车身外缘最多出车道线 0.5 m；车身已出车道或无车道时两侧各取车道
    // 与虚拟车道外扩后较宽者。不比查询点更紧。
    double avoid_min = 0.0;
    double avoid_max = 0.0;
    // 查询点在两侧上限外的距离（在里面为 0），判种子出界用。
    double avoid_out_min = 0.0;
    double avoid_out_max = 0.0;
    // 查询点的 l 及其投影点、左法向
    double ref_l = 0.0;
    Position proj_point = Position::Zero();
    Position proj_normal = Position::Zero();
    // 路宽是否来自地图车道；编队虚拟线的路宽是设定值，不作为硬边界
    bool road_from_map = false;
  };

  // 以 xy_point 为后轴、ego_heading 为航向求两组边界。地图路沿按四个车身角点各自
  // s 处的路宽收缩，虚拟线只扣硬间距；step 用于车道线恢复。
  bool ComputeLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double ego_heading, int step,
      LateralBounds* const bounds) const;

  // 第 step 步的横向边界，路沿、车道、避让上限均放出起点恢复余量
  LateralBounds RecoveredBounds(int step) const;
  // 第 step 步真实硬边界允许参考点到达的横向区间（绝对 l），由硬边界半平面换算；
  // p_ref 为该步种子位置，b 提供其 l 和法向。
  void HardLateralRange(int step, const Position& p_ref,
                        const LateralBounds& b, double* const lo,
                        double* const hi) const;
  // 路沿多留那层的左右边，b 须来自 RecoveredBounds。
  void ExtraEdges(int step, const LateralBounds& b, double* const lo,
                  double* const hi) const;
  // 判绕行侧用：第 step 步参考点可到的横向区间（绝对 l），p_ref 为该步种子位置
  void SideRange(int step, bool squeeze, const Position& p_ref,
                 double* const lo, double* const hi) const;
  // 横速外推的墙在 side 侧最多推到的横向位置（绝对 l）
  double PushCap(int step, int side) const;

  // 牵引车轮廓相对后轴沿道路法向的最大伸出，psi 为车身与道路的夹角
  static void TractorLateralReach(const pnc::TruckConfig& truck, double psi,
                                  double* const left, double* const right);
  // 角点在 line 上的 (s, l)，以及把该处横向量换成参考点沿 n_ref 平移量的系数。
  // 投不上或两条线在此处近乎正交返回 false。
  static bool ProjectCorner(const ReferenceLine& line, const PolyPoint& corner,
                            const Position& n_ref, pnc::SLPoint* const sl,
                            double* const scale);
  // 角点在 corner_l、横向可在 [right_l, left_l] 内时，参考点的平移区间
  static void ShiftRange(double right_l, double left_l, double corner_l,
                         double scale, double* const lo, double* const hi);

 private:
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  // 打满方向时的曲率
  double kappa_max_ = 0.0;
  double brake_jerk_ = -std::numeric_limits<double>::infinity();
  // 自车从起点按 jerk 限制制动至停车的路程和车速，kLonDecelLimit 与最大减速度
  // 各一份。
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
  const TrackAges* track_ages_ = nullptr;
  const SlowOvertakers* prev_slow_overtakers_ = nullptr;
  std::vector<std::string> slow_overtakers_;
  // 自车在本候选参考线上的横向位置，BuildStepConstraints 入口处刷新。
  double ego_l_ = 0.0;
  // 起点已越界时的恢复量，按种子路程收回
  struct Recovery {
    // 起点越出路沿的量，顺序为下界 / 上界
    Position road = Position::Zero();
    // 其中位于硬间距与多留层之间的部分，单独恢复
    Position extra = Position::Zero();
    // 种子逐步走过的路程；为空时按时间收回
    std::vector<double> s;
    // 收回要走的路程
    double dist = 0.0;
  };
  Recovery recovery_;
  // 本帧硬边界间距，按起点车速取。
  double hard_buffer_ = 0.5;
  int road_too_narrow_steps_ = 0;
  int bound_missing_steps_ = 0;
  // 种子出界后各层边界从第几步起停用，-1 为没停用
  struct Dropped {
    int lane = -1;
    int road = -1;
    // 避让上限两侧各一
    int avoid_min = -1;
    int avoid_max = -1;
  };
  Dropped dropped_;
  std::vector<std::string> stop_ids_;

  // 建成路沿墙后的每步边界，供出口验收。基类部分同时用于可视化：lo/hi 为建成
  // 路沿墙的边界（含车道限制），road_lo/road_hi 为硬路沿，种子已出界的步
  // has_bound 为 false，出口验收只认 road_hard 的路沿。
  struct StepRoadBound : public StepBoundInfo {
    double avoid_lo = 0.0;
    double avoid_hi = 0.0;
    // 建约束时种子在该步的法向投影，排查越界时与输出对比
    double seed_proj = 0.0;
    // 建约束时车身相对道路的左右伸出，用于估算输出航向下的额外伸出
    double reach_left = 0.0;
    double reach_right = 0.0;
    double theta_road = 0.0;
    bool valid = false;
  };

  // 一步的道路数据
  struct StepRoad {
    // 取到了可信边界
    bool ok = false;
    // 各层横向区间（已按种子停用避让上限），判绕行侧与建路沿墙共用
    LateralBounds bounds;
    StepRoadBound built;
  };
  std::vector<StepRoad> road_;

  // 对该障碍物要留的余量，按起点车速 v0 取。with_small 为 false 时静止小目标按
  // 车辆计（出口验收口径）。
  Clearance ClearanceOf(const ConstraintObstacle& obs, double v0,
                        bool with_small = true) const;
  // 参考点到含余量自车轮廓最远角点的距离，剪枝用
  double ClearanceReach(const Clearance& clr) const {
    return EgoCollisionReach(truck_config_, clr.front, clr.lat);
  }

  // 建一步的碰撞多边形。BuildCollisionPolygons 与 MaxPenetration 的补建共用。
  void BuildPolyAt(ConstraintObstacle* const obs, int i,
                   std::vector<PolyPoint>* const body);
  // 含余量多边形的顶点，可视化用
  static std::vector<PolyPoint> InflatedVertices(const InflatedPoly& poly);
  // 让行时换回原始预测并重建碰撞多边形：EUDM 推演假设对方让自车，自车让行时
  // 该前提不成立。
  void UseRawPrediction(ConstraintObstacle* const obs);
  // 标记挤压车：有车道线、与自车车身纵向重叠、净距小于横向余量；改用原始预测、
  // 取满时域。
  void MarkSqueezing(Frame* const frame, const std::vector<State>& X_ref);
  // 静止的路障、指示牌、杆子等小目标，横向余量比车辆小
  static bool IsStaticSmall(const ConstraintObstacle& obs);
  // 预测全程几乎不动
  static bool IsStationary(const ConstraintObstacle& obs);
  // 刚出现不到 kNewTrackFrames 帧的运动目标，速度常不准
  bool IsNewTrack(const ConstraintObstacle& obs) const;
  // 路沿、护栏、自然边界、沟为硬边界，领航车越过也不跟随
  static bool IsHardRoadBoundary(const pnc::RoadBoundaryPointType type);

  // 一侧真实边界折线中本候选可达的一段；road_on_right 表示沿点序方向道路在右侧
  struct HardBoundarySide {
    std::vector<Position> points;
    std::vector<pnc::RoadBoundaryPointType> types;
    bool road_on_right = true;
    // 起点车身已越过硬间距的量，按道路恢复曲线放开
    double initial_violation = 0.0;
    // 种子后轴从这一侧非硬段（如掉头豁口）穿出的那一步，此后不再用这一侧；-1 为
    // 没穿出（L4-43993）。
    int exit_step = -1;
    bool active(const int step) const {
      return exit_step < 0 || step < exit_step;
    }
  };
  // 种子后轴首次穿过这一侧边界的那一步：穿的是非硬段才返回，穿路沿或没穿返回 -1
  static int SeedExitStep(const HardBoundarySide& side,
                          const std::vector<State>& X_ref);
  // 取本帧边界折线、确定方向、计算起点越界量
  void PrepareHardBoundary(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref);
  // 点 c 到一侧边界的有向距离（路内为正）和指向路内的单位法向；最近点非硬类型
  // 时返回 false。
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

  std::vector<ConstraintObstacle> obstacles_;

  // BuildCollisionPolygons 留下的逐步自车轮廓（纯车身）和切向，供补建复用。
  std::vector<std::vector<PolyPoint>> ego_geo_;
  std::vector<Position> ego_axis_;

  // 每步的墙。障碍物墙的退让下界取车身 + 硬间距，路沿和硬边界不退。
  std::vector<StepWalls> steps_;
  int infeasible_steps_ = 0;
  double worst_infeasibility_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
