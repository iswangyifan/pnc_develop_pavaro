/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_

#include <Eigen/Dense>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>
#include <memory>
#include "common/obstacle/obstacle.h"
#include "common/reference_line_info/reference_line_info.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

namespace deepway {
namespace planning {

// EUDM 前向仿真的一个 realized scenario。候选轨迹只持有指针，需要读内容的
// 编译单元包含 eudm_adapter.h。
class EudmScenario;

// Define dimensions for compile-time optimization
constexpr int DIM_X = 4; // x, y, theta, v
constexpr int DIM_U = 2; // acc, steering_rate (or steering_angle depending on model)

// Eigen Type Definitions
using State = Eigen::Matrix<double, DIM_X, 1>;
using Control = Eigen::Matrix<double, DIM_U, 1>;
using Position = Eigen::Matrix<double, 2, 1>;  // x, y

// Jacobian Types
using MatrixA = Eigen::Matrix<double, DIM_X, DIM_X>;
using MatrixB = Eigen::Matrix<double, DIM_X, DIM_U>;

// Cost Derivative Types
using GradientX = Eigen::Matrix<double, DIM_X, 1>;
using GradientU = Eigen::Matrix<double, DIM_U, 1>;
using HessianXX = Eigen::Matrix<double, DIM_X, DIM_X>;
using HessianUU = Eigen::Matrix<double, DIM_U, DIM_U>;
using HessianUX = Eigen::Matrix<double, DIM_U, DIM_X>;

// Gain Types
using MatrixK = Eigen::Matrix<double, DIM_U, DIM_X>;
using VectorD = Eigen::Matrix<double, DIM_U, 1>;

struct AdmmData {
  double sigma;                   // Penalty parameter
  std::vector<State> z_x;         // Consensus variable for states
  std::vector<Control> z_u;       // Consensus variable for controls
  std::vector<State> lambda_x;    // Dual variable for states
  std::vector<Control> lambda_u;  // Dual variable for controls
};

struct StepAdmmData {
  double sigma;
  State z_x;
  Control z_u;
  State lambda_x;
  Control lambda_u;

  StepAdmmData() = default;

  StepAdmmData(double _sigma, const State& _zx, const Control& _zu,
               const State& _lambda_x, const Control& _lambda_u)
      : sigma(_sigma),
        z_x(_zx),
        z_u(_zu),
        lambda_x(_lambda_x),
        lambda_u(_lambda_u) {}
};

// 帧间一致性：某一步在上一帧轨迹上的投影。罚法向距离（不管纵向快慢）和转角差，
// 控制看的是近处曲率，光贴位置压不住它。ratio 是相对 y 跟踪权重、转角权重的
// 倍数，0 表示这一步不管。
struct LateralAnchor {
  double x = 0.0;   // 线段上一点
  double y = 0.0;
  double nx = 0.0;  // 单位法向
  double ny = 0.0;
  double steer = 0.0;  // 上一帧在投影点的转角
  double ratio = 0.0;
};

// 约束层对一个障碍物的处理结论。DecideTreatment 只写它；建墙按 action 定建哪几
// 道墙，按 lon、lat 定墙的细节，不认是哪条规则定的。
struct ObstacleTreatment {
  enum class Action {
    kGuard,    // 不冲突：只加侧向护栏
    kPass,     // 从 side 一侧绕过
    kYield,    // 守在 side 一侧，纵向退到它后面
    kStop,     // 横穿或绕不过去：纵向墙，求解器改为刹停
    kBlocked,  // 取不到几何：只加纵向墙
  };
  // 哪条规则定的，只进日志
  enum class Reason {
    kClear,              // 车身和余量都不冲突
    kBriefCrowding,      // 余量冲突不足 kMinConflictSteps 步
    kLanelessOvertaker,  // 无车道线时它从后面超上来
    kFarConflict,        // 冲突 2.5 s 后才出现，它眼下不在自车路径上
    kBodyConflict,
    kMarginConflict,
    kCutIn,
    kClosingSqueeze,  // 挤压车正往自车这边靠，要切进来
    kAheadFaster,  // 领先车头超过纵向余量、比自车快，前 3 s 不会被追上
    kNoRoom,  // 避让上限内留不出余量
    kFasterPass,  // 比自车快、余量让不开：让它先走，到前面再跟
    kCrossing,
    kNoGeometry,
  };
  // 纵向墙：退得到就压在它车尾，退不到就别再往前扎。
  struct Lon {
    // 从这一步起建，之前它还没挡过来，不用刹。
    int from_step = 1;
    // 退不到的步也按 kNoRoomRetreatDecel 先退，不等远端墙压上来再刹满
    // （L4-40387）
    bool early = false;
    // 不看它横向挡没挡着种子：要切进来的挤压车从贴上那步起按已并进来算
    bool any_side = false;
    // 车尾再往后留的跟车距离，差多少减多少（L4-39551）
    double extra_gap = 0.0;
  };
  // 横向墙：从 side 一侧留够余量
  struct Lat {
    // 法向只取纯横向。它斜着切进来时几何法向后倾，横向让不开就变成往后退、
    // 刹到底（L4-39846）
    bool pure = false;
    // 贴在旁边：不比此刻更近，退到它后面也保留，种子先投进墙内
    bool hold = false;
    // 按它往自车靠的横速外推。预测不带横向趋势，只补当前缺口躲不开
    // （L4-42350）
    double push_speed = 0.0;
    // 最多守住自车此刻的横向位置，不补余量往另一侧躲（L4-39285）
    bool stay = false;
  };

  // 只建侧护栏：种子从侧面经过的步，不许比种子更近
  bool guard() const { return action == Action::kGuard; }
  bool lateral_wall() const {
    return action == Action::kPass || action == Action::kYield;
  }
  bool lon_wall_at(const int step) const {
    return (action == Action::kYield || action == Action::kStop ||
            action == Action::kBlocked) &&
           step >= lon.from_step;
  }

  Action action = Action::kGuard;
  Reason reason = Reason::kClear;
  int side = 0;  // 1 左 / -1 右 / 0 不分侧
  // 有车道线时贴着自车车身、净距已不到横向余量的车，MarkSqueezing 标：换原始
  // 预测、取满时域，建墙时 lat.hold。
  bool squeeze = false;
  Lon lon;
  Lat lat;
  // 不让的后方超车和远端冲突：种子从这一步起已和它车身重叠（预测里它并进来
  // 了），出口检查从这步起不再拿它判拒
  int seed_overlap_step = -1;
  // 以下只进日志
  bool faster = false;
  int first_step = -1;
  int worst_step = -1;
  int conflict_steps = 0;
  double depth = 0.0;
  double dv = 0.0;
  double need_l = 0.0;
  double side_min = 0.0;
  double side_max = 0.0;

  static const char* Name(const Action a) {
    switch (a) {
      case Action::kGuard: return "guard";
      case Action::kPass: return "pass";
      case Action::kYield: return "yield";
      case Action::kStop: return "stop";
      case Action::kBlocked: return "blocked";
    }
    return "?";
  }
  static const char* Name(const Reason r) {
    switch (r) {
      case Reason::kClear: return "clear";
      case Reason::kBriefCrowding: return "brief_crowding";
      case Reason::kLanelessOvertaker: return "laneless_overtaker";
      case Reason::kFarConflict: return "far_conflict";
      case Reason::kBodyConflict: return "body_conflict";
      case Reason::kMarginConflict: return "margin_conflict";
      case Reason::kCutIn: return "cut_in";
      case Reason::kClosingSqueeze: return "closing_squeeze";
      case Reason::kAheadFaster: return "ahead_faster";
      case Reason::kNoRoom: return "no_room";
      case Reason::kFasterPass: return "faster_pass";
      case Reason::kCrossing: return "crossing";
      case Reason::kNoGeometry: return "no_geometry";
    }
    return "?";
  }
};

// 持续往自车这边横移的车：id → 朝自车的横向速度（m/s）。MCTO 跨帧去抖后
// 给约束层。
using ClosingVehicles = std::unordered_map<std::string, double>;

// 持续往某条参考线横移的车："参考线 id|障碍物 id" → 朝它的横向速度（m/s）。
// 跟领航车换道时参考线自己会扫进别的车道，所以按参考线量，不按自车位置量。
using ApproachingVehicles = std::unordered_map<std::string, double>;

// 障碍物在约束层的表示：本体轮廓 + 逐步预测 + 逐步碰撞多边形。
// 约束层只认凸多边形：感知给多边形的直接用，给盒子的在 ObstacleSelector
// 里转成四个角，往下不再区分。
struct ConstraintObstacle {
  const Obstacle* obstacle_ptr;
  // 本体轮廓，障碍物自身坐标系，逆时针。按 prediction[i] 摆出去就是该步的世界系轮廓。
  std::vector<PolyPoint> body_local;
  // body_local 的外接半径，预筛用
  double circumradius = 0.0;
  std::vector<State> prediction;  // 逐步预测位姿，size == horizon + 1
  // 预测只用到这一步，之后当它不存在
  int last_step = std::numeric_limits<int>::max();
  // 该步 EUDM 是否把它当自车前车（纵向已被它接管），size 同 prediction。
  std::vector<char> is_lead;
  ObstacleTreatment treatment;
  // 每步的 Minkowski 碰撞多边形（障碍物 (+) 自车轮廓反射），含安全余量。
  std::vector<ConvexCollisionPoly> collision_polys;
  // 同上，但只含车身尺寸。读绕行法向和量实际重叠只应看物理量。
  std::vector<ConvexCollisionPoly> geo_polys;

  // 行人、骑车人（含摩托、三轮），横向余量比车辆多留
  bool vulnerable() const {
    if (obstacle_ptr == nullptr) {
      return false;
    }
    const auto type = obstacle_ptr->perception_obstacle().type();
    return type == pnc::PerceptionObstacle::PEDESTRIAN ||
           type == pnc::PerceptionObstacle::BICYCLE;
  }
};

// 一个候选 = EUDM 的一条 future 重采样后的初始解 + 求解它所需的全部上下文。
// 车道只是 future 的一个属性（用来定位参考线），不是任务的划分维度。
struct CandidateTrajectory {
  std::string lane_id;
  std::string label;
  std::vector<Control> controls;
  std::vector<State> reference;
  // ADMM 的约束全部建在参考线的 Frenet 系上（路沿、障碍物横向投影、权重调度），
  // EUDM 只给状态和控制，所以参考线仍是必需的。
  std::shared_ptr<ReferenceLineInfo> ref_line_info;
  // 该候选对应的 EUDM 推演，指向 frame->eudm_data()，仅本帧有效。
  const EudmScenario* eudm_scenario = nullptr;
  // 决策层是否允许本候选整车跨出车道（LANE_KEEPING / PLATOON_FOLLOWING 为
  // false）。不跑 EUDM 的场景保持 true：没有决策信息就不额外限制。
  bool eudm_allow_cross_lane = true;
  double eudm_cost = 0.0;
};

struct EvaluatorCandidate {
  std::string lane_id;
  std::string label;  // "follow", "cruise", or empty for default
  std::vector<State> states;   // [x, y, theta, v]
  std::vector<Control> controls; // [acc, steer]
  std::vector<State> reference;
  const EudmScenario* eudm_scenario = nullptr;  // 同 CandidateTrajectory
  double eudm_cost = 0.0;                       // 同 CandidateTrajectory
  double cost;
};

} // namespace planning
} // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
