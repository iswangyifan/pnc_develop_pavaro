/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <memory>
#include "common/obstacle/obstacle.h"
#include "common/reference_line_info/reference_line_info.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

namespace deepway {
namespace planning {

// EUDM 前向仿真的一个 realized scenario，定义见 eudm_adapter.h。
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

// 帧间一致性：某步在上一帧轨迹上的投影。惩罚法向距离和转角差（仅约束位置
// 无法抑制近处曲率变化）；ratio 为相对跟踪权重的倍数，0 表示该步不约束。
struct LateralAnchor {
  double x = 0.0;   // 线段上一点
  double y = 0.0;
  double nx = 0.0;  // 单位法向
  double ny = 0.0;
  double steer = 0.0;  // 上一帧在投影点的转角
  double ratio = 0.0;
};

// 障碍物处理结论：action 决定建哪些墙，lon、lat 决定墙的细节。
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
    kSlowOvertake,  // 并排超车、余量让不开但净距够：守住横向位置超过去或让它超过去
    kCrossing,
    kNoGeometry,
    kNewTrack,  // 刚出现的目标，远端冲突先观察
    kStoppedInPath,  // 近停在种子路径上，种子停下前越不过它：停到其后方
  };
  // 纵向墙：能退到其车尾后则压在车尾，退不到则不再前进
  struct Lon {
    // 起始步，此前它尚未进入自车路径
    int from_step = 1;
    // 退不到的步也按 kNoRoomRetreatDecel 提前减速，不等远端墙才制动（L4-40387）
    bool early = false;
    // 不判断横向是否挡住种子：将切入的挤压车从贴近那步起按已并入处理
    bool any_side = false;
    // 车尾后额外保留的跟车距离（L4-39551）
    double extra_gap = 0.0;
  };
  // 横向墙：在 side 一侧保持横向余量
  struct Lat {
    // 法向只取纯横向：斜向切入时几何法向后倾，横向避让会退化为纵向制动
    // （L4-39846）
    bool pure = false;
    // 并排贴近：净距不小于当前值，退到其后方仍保留，种子先投影到墙内
    bool hold = false;
    // 按其朝自车的横向速度外推墙，弥补预测缺少横向趋势（L4-42350）
    double push_speed = 0.0;
    // 至多保持自车当前横向位置，不为补足余量向另一侧避让（L4-39285）
    bool stay = false;
    // 墙所在的步路沿不多留：自车已在多留带内时，多留层会把车推向它（L4-43359）
    bool no_edge_extra = false;
  };

  // 仅建侧向护栏：种子从侧面经过的步，净距不小于种子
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
  // 挤压车：有车道线时贴近车身、净距小于横向余量，用原始预测、满时域建墙
  bool squeeze = false;
  Lon lon;
  Lat lat;
  // 不让行的后方超车和远端冲突：种子从该步起已与其车身重叠，出口检查从该步
  // 起不再据此判拒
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
      case Reason::kSlowOvertake: return "slow_overtake";
      case Reason::kCrossing: return "crossing";
      case Reason::kNoGeometry: return "no_geometry";
      case Reason::kNewTrack: return "new_track";
      case Reason::kStoppedInPath: return "stopped_in_path";
    }
    return "?";
  }
};

// 持续向自车横移的车辆：id → 朝自车的横向速度（m/s），已跨帧去抖
using ClosingVehicles = std::unordered_map<std::string, double>;

// 持续向某条参考线横移的车辆："参考线 id|障碍物 id" → 横向速度（m/s）。
// 按参考线而非自车计算：跟领航车换道时参考线会扫过其他车道。
using ApproachingVehicles = std::unordered_map<std::string, double>;

// 障碍物 id → 连续出现的帧数（含本帧）
using TrackAges = std::unordered_map<std::string, int>;

// 上一帧判 kSlowOvertake / kFasterPass 的障碍物 id，用于守位净距门槛滞回
using SlowOvertakers = std::unordered_set<std::string>;

// 自车车身外要留的距离
struct Clearance {
  double front = 0.0;  // 车头前，即跟车距离
  double rear = 0.0;   // 车尾后
  double lat = 0.0;    // 两侧

  // 沿单位法向 n 要留的距离；t_ego、n_ego 为自车的切向和左法向
  double Along(const Position& n, const Position& t_ego,
               const Position& n_ego) const {
    const double lon = n.dot(t_ego);
    return (lon > 0.0 ? lon * rear : -lon * front) +
           std::abs(n.dot(n_ego)) * lat;
  }
};

// 约束层的障碍物表示：本体凸轮廓 + 逐步预测 + 逐步碰撞多边形。感知给出的
// 盒子已在 ObstacleSelector 中转为四个角点。
struct ConstraintObstacle {
  const Obstacle* obstacle_ptr;
  // 本体轮廓，障碍物自身坐标系，逆时针
  std::vector<PolyPoint> body_local;
  // body_local 的外接半径，预筛用
  double circumradius = 0.0;
  std::vector<State> prediction;  // 逐步预测位姿，size == horizon + 1
  // 预测只用到这一步，之后当它不存在
  int last_step = std::numeric_limits<int>::max();
  // 每步 EUDM 是否将其作为自车前车
  std::vector<char> is_lead;
  ObstacleTreatment treatment;
  // 每步的 Minkowski 碰撞多边形（障碍物 (+) 自车轮廓反射），仅含车身尺寸
  std::vector<ConvexCollisionPoly> geo_polys;
  // 建 geo_polys[i] 时的自车切向。静止障碍物会复用前面某步的多边形，不一定是
  // 第 i 步的航向。
  std::vector<Position> poly_axis;
  // 含余量的碰撞多边形 = geo_polys 按它外扩
  Clearance clearance;

  // 行人、骑车人（含摩托、三轮），横向余量比车辆多留
  bool vulnerable() const {
    if (obstacle_ptr == nullptr) {
      return false;
    }
    const auto type = obstacle_ptr->perception_obstacle().type();
    return type == pnc::PerceptionObstacle::PEDESTRIAN ||
           type == pnc::PerceptionObstacle::BICYCLE;
  }

  // 货车、挂车、大巴等大车，横向余量比普通车辆多留；分类错时按车长兜底
  bool large() const {
    constexpr double kLargeVehicleLength = 8.0;  // m
    if (obstacle_ptr == nullptr) {
      return false;
    }
    const auto& po = obstacle_ptr->perception_obstacle();
    if (po.type() != pnc::PerceptionObstacle::VEHICLE) {
      return false;
    }
    switch (po.sub_type()) {
      case pnc::PerceptionObstacle::ST_TOW_TRUCK:
      case pnc::PerceptionObstacle::ST_TRAILER:
      case pnc::PerceptionObstacle::ST_FREIGHT_HAULER:
      case pnc::PerceptionObstacle::ST_ENGINEERING_TRUCK:
      case pnc::PerceptionObstacle::ST_BUS:
      case pnc::PerceptionObstacle::ST_FIRE_ENGINE:
        return true;
      default:
        return po.length() >= kLargeVehicleLength;
    }
  }
};

// 含余量的碰撞多边形：车身多边形按余量外扩。两者边法向相同，每条边只是外移
// clr.Along(法向)，不用另建顶点。
struct InflatedPoly {
  InflatedPoly(const ConvexCollisionPoly& geo_poly, const Clearance& clearance,
               const Position& axis)
      : geo(geo_poly),
        clr(clearance),
        t_ego(axis),
        n_ego(-axis(1), axis(0)) {}
  // 第 i 步的含余量多边形
  InflatedPoly(const ConstraintObstacle& obs, const int i)
      : InflatedPoly(obs.geo_polys[i], obs.clearance, obs.poly_axis[i]) {}

  bool valid() const { return geo.valid; }
  // 沿法向 n 的支撑值，n·x >= 支撑值即留足余量
  double Support(const Position& n) const {
    return SupportValue(geo, n) + clr.Along(n, t_ego, n_ego);
  }
  // 有符号距离，内部为负的穿透深度
  double SignedDistance(const Position& p) const {
    if (!geo.valid) {
      return std::numeric_limits<double>::infinity();
    }
    double d = -std::numeric_limits<double>::infinity();
    for (size_t j = 0; j < geo.normals.size(); ++j) {
      d = std::max(d, geo.normals[j].dot(p) - geo.offsets[j] -
                          clr.Along(geo.normals[j], t_ego, n_ego));
    }
    return d;
  }

  const ConvexCollisionPoly& geo;
  const Clearance& clr;
  // 建 geo 时的自车切向和左法向
  Position t_ego;
  Position n_ego;
};

// 一个候选：EUDM 一条 future 重采样后的初始解 + 求解所需的上下文
struct CandidateTrajectory {
  std::string lane_id;
  std::string label;
  std::vector<Control> controls;
  std::vector<State> reference;
  // 约束和权重调度均建在参考线 Frenet 系上
  std::shared_ptr<ReferenceLineInfo> ref_line_info;
  // 该候选对应的 EUDM 推演，指向 frame->eudm_data()，仅本帧有效。
  const EudmScenario* eudm_scenario = nullptr;
  // 决策层是否允许整车跨出车道（LANE_KEEPING / PLATOON_FOLLOWING 为 false），
  // 不跑 EUDM 时为 true
  bool eudm_allow_cross_lane = true;
  double eudm_cost = 0.0;
  // 对应 EUDM future 的主纵向动作为 BORROW（借道绕行）
  bool is_borrow = false;
};

struct EvaluatorCandidate {
  std::string lane_id;
  std::string label;  // "follow", "cruise", or empty for default
  std::vector<State> states;   // [x, y, theta, v]
  std::vector<Control> controls; // [acc, steer]
  std::vector<State> reference;
  const EudmScenario* eudm_scenario = nullptr;  // 同 CandidateTrajectory
  double eudm_cost = 0.0;                       // 同 CandidateTrajectory
  bool is_borrow = false;                       // 同 CandidateTrajectory
  double cost;
};

} // namespace planning
} // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
