/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ROAD_CORRIDOR_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ROAD_CORRIDOR_H_

#include <memory>
#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/step_walls.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

namespace deepway {
namespace planning {

// 一个候选的道路约束：每步的横向边界（路沿、路沿多留、车道保持、避让上限）、
// 真实硬边界折线、路沿墙和边界验收。
class RoadCorridor {
 public:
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

  void Init(const MultiCandiTrajOptimizerConfig& config);

  // 本候选的 EUDM 决策。allow_cross_lane 为 false 时参考点不得越出车道线。
  void SetEudmDecision(bool has_decision, bool allow_cross_lane) {
    has_eudm_decision_ = has_decision;
    eudm_allow_cross_lane_ = allow_cross_lane;
  }

  // 清空上一次的结果
  void Reset();

  // 按种子算每步横向边界和起点越界的恢复量，取硬边界折线并建硬边界墙。判绕行侧
  // 要用，须在障碍物决策前调用。
  void Build(Frame* const frame,
             std::shared_ptr<ReferenceLineInfo> const reference_line_info,
             const std::vector<State>& X_ref,
             std::vector<StepWalls>* const walls);

  // 路沿左右两条墙，在 X_ref[i] 的参考线投影点处线性化；追加在障碍物墙之后。
  void AppendRoadHalfPlanes(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref, std::vector<StepWalls>* const walls);

  // 按 X 的位姿重建硬边界墙：牵引车四角对真实边界折线逐点线性化
  void UpdateHardBoundaryPlanes(const std::vector<State>& X,
                                std::vector<StepWalls>* const walls) const;

  // 无有效边界时置 inf 并拒。exact_hard 为 false 时硬边界按当前的墙量（判收敛），
  // 出口验收传 true，按真实折线量。
  RoadCheck CheckRoadViolation(const std::vector<State>& X, bool exact_hard,
                               const std::vector<StepWalls>& walls) const;

  // 第 step 步是否取到了可信边界
  bool ok(const int step) const {
    return step >= 0 && step < static_cast<int>(steps_.size()) &&
           steps_[step].ok;
  }
  // 第 step 步各层横向区间（已按种子停用避让上限）
  const LateralBounds& bounds(const int step) const {
    return steps_[step].bounds;
  }
  // 自车在本候选参考线上的横向位置
  double ego_l() const { return ego_l_; }

  // 判绕行侧用：第 step 步参考点可到的横向区间（绝对 l），p_ref 为该步种子位置
  void SideRange(int step, bool squeeze, const Position& p_ref,
                 const std::vector<StepWalls>& walls, double* const lo,
                 double* const hi) const;
  // 横速外推的墙在 side 侧最多推到的横向位置（绝对 l）
  double PushCap(int step, int side) const;

  // 路宽不足车身、边界退化为一条线的步数
  int road_too_narrow_steps() const { return road_too_narrow_steps_; }
  // 种子出界、边界从第几步起被停用；没停用返回 -1。
  int lane_dropped_step() const { return dropped_.lane; }
  int road_dropped_step() const { return dropped_.road; }
  // 取不到可信边界（如掉头时参考线与车道近乎正交）而没建约束的步数。
  int bound_missing_steps() const { return bound_missing_steps_; }

  std::vector<StepBoundInfo> GetStepBounds() const;

  // 领航车后轴（leader_path 末点）在某侧硬边界外超过 margin，且 leader_path（自车
  // 到领航车走过的路）是从路沿段穿出去的，返回 true，outside 为在外多少米。最近点
  // 落在折线两端不算，那是边界没铺到领航车处。
  static bool LeaderOutsideHardBoundary(
      const RoadBoundaryGeometry& geometry,
      const std::vector<Position>& leader_path, double margin,
      double* const outside, bool* const left);

 private:
  // 起点左右越界量的剩余恢复余量，顺序为下界 / 上界。
  Position RoadRecovery(int step) const;
  // 起点越界量在第 step 步还剩的比例。
  double RecoveryDecay(int step) const;

  // xy_point 所在的车道中心线参考线：点要在车道边线外 margin 以内，自车当前车道
  // 优先，否则取横向最近的；一条都没有时返回 nullptr。
  std::shared_ptr<ReferenceLineInfo> FindLaneCenterReferenceLine(
      Frame* const frame, const pnc::Vec2d& xy_point, double margin) const;

  // 以 xy_point 为后轴、ego_heading 为航向求两组边界。地图路沿按四个车身角点各自
  // s 处的路宽收缩，虚拟线只扣硬间距；step 用于车道线恢复。
  bool ComputeLateralBounds(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const pnc::Vec2d& xy_point, double ego_heading, int step,
      LateralBounds* const bounds) const;

  // 第 step 步的横向边界，路沿、车道、避让上限均放出起点恢复余量
  LateralBounds RecoveredBounds(int step) const;
  // 第 step 步真实硬边界允许参考点到达的横向区间（绝对 l），由硬边界墙换算；
  // p_ref 为该步种子位置，b 提供其 l 和法向。
  void HardLateralRange(int step, const Position& p_ref,
                        const LateralBounds& b,
                        const std::vector<StepWalls>& walls, double* const lo,
                        double* const hi) const;
  // 路沿多留那层的左右边，b 须来自 RecoveredBounds。
  void ExtraEdges(int step, const LateralBounds& b, double* const lo,
                  double* const hi) const;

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
  // path 首次穿过这一侧边界的那段终点下标，hard 为穿的是不是路沿段；没穿返回 -1
  static int FirstCrossing(const HardBoundarySide& side,
                           const std::vector<Position>& path, bool* const hard);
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

 private:
  pnc::TruckConfig truck_config_;
  int horizon_ = 0;
  double dt_ = 0.0;

  bool has_eudm_decision_ = false;
  bool eudm_allow_cross_lane_ = true;
  // 自车在本候选参考线上的横向位置，Build 入口处刷新。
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
  std::vector<StepRoad> steps_;

  std::vector<HardBoundarySide> hard_sides_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_ROAD_CORRIDOR_H_
