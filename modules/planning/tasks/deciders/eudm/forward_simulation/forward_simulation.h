/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_
#define PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_

#include <cmath>
#include <memory>
#include <limits>
#include <string>
#include <unordered_map>
#include <Eigen/Dense>

#include "common/frame/frame.h"
#include "common/data_manager/data_manager.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"
#include "tasks/deciders/eudm/safety_checker/safety_checker.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace planning {
// Min distance from box1's front corners, along box1's heading, to box2's edges (ray-cast);
// +inf if no intersection.
double FrontDistanceAlongHeading(const pnc::Box2d& box1, const pnc::Box2d& box2);

// Whether box2 lies directly ahead of box1 along box1's heading (lateral and longitudinal overlap within
// tolerance).
bool IsObstacleInFront(const pnc::Box2d& box1, const pnc::Box2d& box2, double tolerance = 0.0);

// Same lateral test as IsObstacleInFront, but box2 only needs to reach ahead of box1's centre instead of its
// front edge: any part of box2 beyond the centre line counts as front.
bool IsObstacleInFrontOfCenter(const pnc::Box2d& box1, const pnc::Box2d& box2, double tolerance = 0.0);

// Whether any part of box2 is longitudinally ahead of box1's front edge along box1's heading, ignoring lateral
// position.
bool IsObstacleAhead(const pnc::Box2d& box1, const pnc::Box2d& box2);

// Whether any corner of obst_init_box projects at least min_dist ahead of the ego's rear edge along the ego's
// heading.
bool IsObstacleAheadOfEgoRear(const pnc::Box2d& obst_init_box, const pnc::Box2d& ego_init_box, double min_dist = 2.0);

// 两 box 相交多边形（Sutherland-Hodgman：a 的角点多边形被 b 的四条边
// 半平面逐次裁剪，输出顶点序列）。退化（顶点 <3，即无有效交叠）返回 false。
bool BoxOverlapPolygon(const pnc::Box2d& a, const pnc::Box2d& b, std::vector<pnc::Vec2d>* out_poly);

// 将点投影到路径折线（PathPoint 序列，s 沿折线累计）上，输出投影点的弧长 s、
// 带符号横向距离 l（左正右负）与该段航向。点落在端点外时钳到最近端点；
// 路径少于 2 个点返回 false。
bool ProjectPointOnPath(const std::vector<pnc::PathPoint>& path, const pnc::Vec2d& xy, double* s, double* l,
                        double* heading);

// box 沿路径折线的 SL 边界：四角分别投影后取 s、l 的 min/max。
bool BoxSLBoundaryOnPath(const std::vector<pnc::PathPoint>& path, const pnc::Box2d& box,
                         SLBoundary* sl_boundary);

// 路径折线上 s 所在段的航向（速度投影到路径切向用）。
double PathHeadingAtS(const std::vector<pnc::PathPoint>& path, double s);

class ForwardSimulation {
 public:
  // Longitudinal state vector: [rear_bumper_s, v, a]
  using LonState = Eigen::Vector3d;
  // Vehicle model state vector: [x, y, theta, v]
  using State = Eigen::Vector4d;
  // Vehicle model control vector: [a, delta]
  using Control = Eigen::Vector2d;

  struct ObstacleInfo {
    std::string obst_id;
    SLBoundary sl_boundary;
    SLBoundary init_sl_boundary;
    pnc::Box2d init_box;
    pnc::Box2d bounding_box;
    bool is_ego;
    bool is_lead_vehicle = false;
    int sub_type = 0;
    bool is_truck_trailer_pair = false;
    std::string truck_trailer_leading_id;
    bool is_static = false;
    double length;
    double width;
    double wheel_base;
    CandidateTrajectoryPoint pt;
    // Obstacle speed at simulation start, kept unchanged during the forward sim.
    double init_v = 0.0;
    std::vector<CandidateTrajectoryPoint> prediction_traj;
    // prediction_traj pre-converted to path points to avoid re-looping per step.
    std::vector<pnc::PathPoint> cached_path;
    // Predicted path length (m); simulated motion beyond it is extrapolated.
    double pred_path_length = 0.0;
    // Platoon leader only: articulated trailer box; bounding_box is one rigid box along the tractor heading.
    bool has_trailer = false;
    pnc::Box2d trailer_box;
    ObstacleInfo() = default;
    ObstacleInfo(const std::string& _obst_id, const SLBoundary& _sl_boundary, pnc::Box2d& _bounding_box, bool _is_ego, double _length, double _width,
                 double _wheel_base, CandidateTrajectoryPoint _pt, bool _is_lead_vehicle = false,
                 const std::vector<CandidateTrajectoryPoint>& _prediction_traj = {}, int _sub_type = 0)
        : obst_id(_obst_id), sl_boundary(_sl_boundary), bounding_box(_bounding_box), is_ego(_is_ego), is_lead_vehicle(_is_lead_vehicle),
          sub_type(_sub_type), length(_length), width(_width), wheel_base(_wheel_base), pt(_pt), init_v(_pt.v()),
          prediction_traj(_prediction_traj) {
      cached_path.reserve(prediction_traj.size());
      for (const auto& tp : prediction_traj) {
        if (!cached_path.empty()) {
          pred_path_length += std::hypot(tp.path_point().x() - cached_path.back().x(), tp.path_point().y() - cached_path.back().y());
        }
        cached_path.push_back(tp.path_point());
      }
    }
  };

  // A collision recorded while forward-simulating the platoon-moderate action sequence;
  // reused as an ego-only virtual obstacle for the conservative sim.
  struct PlatoonCollisionRecord {
    bool valid = false;
    std::string obst_id;
    int collision_idx = -1;  // trajectory index of the collision
    double t_collision = 0.0;  // simulation time of the collision
    double x = 0.0;  // obstacle pose at the collision
    double y = 0.0;
    double theta = 0.0;
    double length = 0.0;
    double width = 0.0;
    double v = 0.0;  // obstacle speed at the collision
    double a = 0.0;  // obstacle accel at the collision
    std::vector<CandidateTrajectoryPoint> obs_traj;  // simulated obst traj
  };

  // Virtual obstacle from the collision record;
  // keeps the recorded speed (not static), active only for t < t_active_until and only for the ego.
  struct VirtualObstacle {
    bool valid = false;
    std::string obst_id;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double length = 0.0;
    double width = 0.0;
    double v = 0.0;
    double a = 0.0;
    double t_active_until = 0.0;
  };

  ForwardSimulation(const ForwardSimulationConfig& config, const std::shared_ptr<PlanningInternal>& internal);
  ~ForwardSimulation() = default;

  bool ClosedLoopSimulate(Frame* const frame);

 public:
  bool ConstructFutures(Frame* const frame);

  bool SimulateOneFuture(Frame* const frame, Future* const future);

 private:
  // ===== BORROW（借道）序列支持 =====
  // 借道侧向：kLeft/kRight 由 DetermineBorrowSide 选出；kDirectlyBehind 表示自车基本
  // 正对目标车后方（借道轨迹终点投影源点取目标车尾中点）。
  enum class BorrowSide {
    kLeft,            // 向左 borrow
    kRight,           // 向右 borrow
    kDirectlyBehind,  // 基本正对目标后方（投影源点取车尾中点）
  };

  // 确认待 borrow 目标车：以本帧规划起点自车 box 遍历 obstacle_groups_，IsObstacleInFront
  // 过滤 + 横向重叠率>=10% + FrontDistanceAlongHeading 取最近者；输出目标车指针。
  bool ConfirmBorrowTargetVehicle(Frame* const frame, const ObstacleInfo** borrow_target) const;
  // 选出要 borrow 的道路 id：borrow_lane_mod_==1 返回领航车所在车道；==2 在左右参考线中
  // 取目标车离其更远的一侧（空间大）；其余返回空串（无法 borrow）。
  static std::string DetermineBorrowSide(const pnc::Box2d& target_box, Frame* const frame);
  // 按借道侧向从目标盒选借道轨迹终点：向左 borrow 时过自车右前角沿自车航向作直线，取目标
  // 盒位于直线左侧部分中最左的角点；向右镜像。
  static pnc::Vec2d PickBorrowEndPoint(const pnc::Box2d& target_box, const pnc::Box2d& ego_box,
                                       BorrowSide side);
  // 生成 BORROW 借道轨迹（Bezier 自适应点 + borrow 道前方段）写入 borrow_path。
  bool GenerateBorrowTrajectory(Frame* const frame, const ObstacleInfo* borrow_target,
                                 const std::string& borrow_lane_id,
                                 std::vector<pnc::PathPoint>* const borrow_path) const;
  // 借道前置门控 + 目标/轨迹准备（车速、车道模式、目标确认、侧方车、轨迹生成与越过前轴
  // 检查），SimulateOneFuture 在序列含 BORROW 时每 scenario 调一次；通过后写入 borrow_* 成员。
  bool PrepareBorrowTargetAndPath(Frame* const frame);
  // 把缓存的借道轨迹由"生成/上次变换时的坐标系"刚体变换到当帧坐标系（坐标系原点每
  // planning 周期重建，见 --use_utm_coordinate=false）。返回 false 表示缓存已失效
  // （位姿无效、单帧位移/航向跳变过大、或目标车已明显移动），调用方应清空后重新生成。
  static bool PropagateBorrowPathToCurrentFrame();
  // 借道动作序列专用的单步推进：CACC 纵向跟车 + PurePursuit 横向跟随借道轨迹折线
  // （target_path 传 borrow_path 派生路径），不做 gap 横向偏移与 platoon_only 变道避让。
  bool PropagateOneStepForBorrow(double sim_dt, IdmConfigs& idm_params,
                                 const PurePursuitConfigs& pp_params, double wheel_base,
                                 const State& init_state, const std::vector<pnc::PathPoint>& target_path,
                                 const LonState& leading_state, Control* const last_control,
                                 State* const next_state, const std::string& leading_id,
                                 bool yield_to_side_obs = false);
  // 以 FindLeadVehicleOnLeaderRefLine 为模板：投影基准换成借道轨迹折线 borrow_path，
  // 沿借道轨迹查找前车；待 borrow 目标车（borrow_target_id）跳过不作为前车；必须判断
  // 横向是否重叠（含锥桶放宽/领航车豁免，同模板）；不做 box 几何的在前方过滤。
  bool FindLeadVehicleOnBorrowPath(const CandidateTrajectoryPoint& initial_point,
                                   const std::vector<pnc::PathPoint>& borrow_path,
                                   const std::string& borrow_target_id,
                                   std::pair<std::string, LonState>* const leading_vehicle);
  // BORROW 动作序列专用的自车前向仿真（前车只在 borrow 轨迹上查找，不做按横向行为记录的
  // 首步加塞判断）。
  bool EgoAgentForwardSimForBorrow(double dt, Frame* const frame, const IdmConfigs& idm_params,
                                   const PurePursuitConfigs& pp_params,
                                   const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
                                   const DcpAction& action, EudmScenario* const scenario,
                                   const std::string& gap_front_id, const std::string& gap_rear_id,
                                   const std::string& gap_lane_id, std::string* ego_leading_id);
  bool SimulationInit(Frame* const frame);

  bool PrepareSimScenario(Frame* const frame, EudmScenario* const scenario);

  // 预测轨迹在 t 时刻的位置，t 不在轨迹时间范围内返回 false、不写出参
  static bool PredictionXYAt(const std::vector<CandidateTrajectoryPoint>& traj, const double t, double* const x, double* const y);

  void GetSimTimeSteps(const DcpAction& action, std::vector<double>* const dt_steps);

  // 社会车让行假定：把障碍 [base_index, collide_index) 的轨迹改写为以不超过
  // kMaxYieldDecel(1 m/s²) 的匀减速恰停在碰撞前一帧位置；失败时置 reject_reason。
  bool RewriteObstacleYieldTrajectory(EudmScenario* const scenario, const int obst_index,
                                      const int base_index, const int collide_index,
                                      std::string* const reject_reason);

  void SetEgoSimulationParams(EudmScenario* const scenario, const DcpAction& action, IdmConfigs* const idm_params,
                              PurePursuitConfigs* const pp_params);

  void InsertEgoToObstGroups(Frame* const frame, EudmScenario* const scenario);

  void SortObstaclesOnEachLane();

  // 自车道前方最近阻挡车（每动作序列在 FindGapVehicles 里查一次，仅本函数内使用：
  // 加塞改判条件 C 与静止车压力都在此算完，不再往下游传，避免逐步复判振荡）。
  // id 为空 = 无阻挡；v 为其速度，按速度分类：< 2.0 m/s 视为静止（紧急并入压力），
  // 明显慢于自车/加塞车视为阻挡慢车（加塞改判追及）；longi 为其车头到自车车尾的纵向间隙（自车道坐标系）。
  struct EgoLaneBlocker {
    std::string id;
    double v;
    double longi;
    // 显式构造函数（而非 NSDMI）：GCC 不允许类内默认实参依赖尚未完成的本类嵌套类型 NSDMI。
    EgoLaneBlocker() : v(0.0), longi(std::numeric_limits<double>::max()) {}
  };

  // gap 前后车与断头/静止车压力都按动作序列算一次：gap_pressure 供 ApplyGapBasedPlanning 每步复用，保证同一动作内 10 个仿真步的放宽量恒定。
  // action_layer：动作层号，由 SimulateOneFuture 的循环变量 ai 透传（dcp_actions[0] 为正在执行的动作，从 1 起计），供贴边 offset 层状态复位/偏置用。
  void FindGapVehicles(Frame* const frame, EudmScenario* const scenario, const DcpAction& action,
                       std::string* gap_front_id, std::string* gap_rear_id, std::string* gap_lane_id = nullptr,
                       double* gap_pressure = nullptr, int action_layer = 1);

  // 自车车道上、自车前方、与自车横向走廊重叠的最近车辆（排除自车/行人/锥桶/领航车）。
  // ego_lane_id 由调用方传入（与本帧其余 gap 判定同一口径），不再用盒心另算一次道籍。
  std::string FindEgoLaneBlockingVehicle(Frame* const frame, const pnc::Box2d& ego_box, const std::string& ego_lane_id,
                                         const std::string& lead_id, double* out_speed, double* out_longi);

  // 加塞追及判定（FindGapVehicles 改判触发条件调用）：窗口内终点位置比较——自车以前瞻速度 + 舒适加速度上限推进，前方有阻挡慢车时终点被限制在“慢车终点位置 − 安全距离”以内； 
  // 窗口结束时与加塞车的剩余距离满足“明显缩短（≥ kCatchUpCloseRatio×当前落后量，比例与窗口无关）”或“绝对贴近（≤ 允许剩余距离 = min_ego_to_cut_in_dist × kCatchUpCloseRatio × 窗口比例）”
  // 任一即判为可追上（返回 false），否则返回 true（改判 gap front 为加塞车，自车跟到其后方）。
  bool GapCutInCatchUpInfeasible(const ObstacleInfo& cut_in_obst, double lag_dist, double min_ego_to_cut_in_dist,
                                 double ego_v, double action_remaining_time, double ego_lane_slow_v,
                                 double ego_lane_slow_dist, const EudmScenario* const scenario) const;

  // Gap lookup lane for an action: lane-change -> target lane;
  // PLATOON_FOLLOWING -> the leader's lane-change direction lane, or the lead vehicle's lane when lead and ego are
  // on different lanes; else none.
  std::shared_ptr<ReferenceLineInfo> GetGapReferenceLine(Frame* const frame, const DcpAction& action, const pnc::Vec2d& ego_xy);

  // 拓扑上相邻的车道实际可能隔得很远（分流、地图缺车道），等空档的偏移按紧邻算，会把跟踪线放到两条车道中间。规划起点离它的车道线超过一个车道宽就不当空档车道，返回空。按起点判，整帧各步结论一致，不会推演到一半才因车道汇拢触发。
  static std::shared_ptr<ReferenceLineInfo> ReachableGapLane(const std::shared_ptr<ReferenceLineInfo>& ref_line,
                                                             const pnc::Vec2d& start_xy);

  // Lane id of the ego's nearest reference line excluding the platoon lane.
  std::string FindEgoLaneId(Frame* const frame, const pnc::Vec2d& ego_xy);

  void ApplyGapBasedPlanning(const std::string& gap_front_id, const std::string& gap_rear_id,
                             const std::string& gap_lane_id, const std::vector<pnc::PathPoint>& target_path,
                             const State& init_state, const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
                             const DcpAction& action, EudmScenario* const scenario, Frame* const frame,
                             const std::vector<pnc::PathPoint>** path_ptr, double* lat_track_offset = nullptr,
                             double gap_pressure = 0.0);

  bool PropagateOneAction(std::vector<double>& dt_steps, Frame* const frame, const DcpAction& action,
                          EudmScenario* const scenario, std::vector<std::string>* front_continue_skip_ids = nullptr,
                          bool record_platoon_collision = false, int action_layer = 1);

  // Whether every layer 1..N-1 of the action sequence is the given lat/lon pair (layer 0, the ongoing action, is
  // ignored).
  static bool IsLatLonSequence(const ActionSequence& action_sequence, EudmLatAction lat_action, EudmLonAction lon_action);

  // True if any layer 1..N-1 of the action sequence carries the BORROW
  // longitudinal action (the platoon-borrow sequence; layer 0 is the ongoing
  // action and is ignored).
  static bool HasBorrowAction(const ActionSequence& action_sequence);

  // Record a collision from the platoon-moderate forward sim; only the earliest collision is kept.
  void RecordPlatoonCollision(const int obst_index, const int step_index, EudmScenario* const scenario);

  // Build the virtual obstacle from the recorded collision;
  // called once between the moderate and conservative forward simulations.
  void BuildVirtualObstacle();

  // Merge the active virtual obstacle into the ego's leading vehicle.
  // Ego-only (never enters obstacle_groups_), applied under PLATOON_FOLLOWING + CONSERVATIVE and only for t <
  // t_active_until.
  void ApplyVirtualObstacle(const DcpAction& action, const CandidateTrajectoryPoint& ego_pt, Frame* const frame,
                            std::pair<std::string, LonState>* leading_vehicle);

  // Ego single-step sim; outputs the ego's current leading vehicle id via ego_leading_id (empty if none),
  // and the second-nearest leading candidate id via ego_second_leading_id (empty if none).
  bool EgoAgentForwardSimOneStep(double dt, Frame* const frame, const IdmConfigs& idm_params,
                                 const PurePursuitConfigs& pp_params,
                                 const std::shared_ptr<ReferenceLineInfo>& target_ref_line, const DcpAction& action,
                                 EudmScenario* const scenario, const std::string& gap_front_id,
                                 const std::string& gap_rear_id, const std::string& gap_lane_id, double gap_pressure,
                                 std::string* ego_leading_id,
                                 std::string* ego_second_leading_id = nullptr);

  // Social-vehicle single-step sim; ego_leading_id comes from EgoAgentForwardSimOneStep.
  // second_leading_id（次近目标）与自车前车同款队列跟走待遇：沿自身预测轨迹匀加速推演。
  bool OtherAgentsForwardSimOneStep(double sim_dt, Frame* const frame, EudmScenario* const scenario,
                                    const std::string& ego_leading_id, const std::string& gap_rear_id = "",
                                    const std::string& second_leading_id = "");

  // One-step propagation (IDM/CACC longitudinal + PurePursuit lateral). use_path_theta=true only when target_path
  // carries a trustworthy heading (reference lines); obstacle predictions carry box yaw, up to 180 deg off.
  bool PropagateOneStep(double sim_dt, IdmConfigs& idm_params, const PurePursuitConfigs& pp_params, double wheel_base,
                        const State& init_state, const std::vector<pnc::PathPoint>& target_path,
                        const LonState& leading_state, Control* const last_control, State* const next_state,
                        bool use_cacc = false, double lat_track_offset = 0.0, const std::string& leading_id = "",
                        double perception_acc = 0.0, bool is_rear = false,
                        bool is_cacc_forward = false, bool use_path_theta = false, bool platoon_only = false,
                        const std::string& lc_avoid_target_id = "",
                        const std::pair<std::string, LonState>* const second_leading = nullptr,
                        const std::pair<std::string, LonState>* const gap_front_on_lead_line = nullptr,
                        double speed_cap = std::numeric_limits<double>::infinity());

  // Nearest social vehicle on the lane-change side (side_sign: +1 left, -1 right) by init_box;
  // distance via best_dist, nullptr if none.
  // consider_static: when true, static obstacles (stopped vehicles) are also considered;
  // cones / pedestrians are still always excluded by sub_type.
  const ObstacleInfo* FindNearestLcSideObstacle(const pnc::Box2d& ego_box, double side_sign, double* best_dist,
                                                bool consider_static = false) const;

  // Lane-change side avoidance: steer least toward the side obstacle (a straight path along its heading, lateral
  // offset = both half widths + 1.0 m); also clamps desired_acc. lc_avoid_target_id empty means no avoidance.
  double ComputeLcObstacleAvoidanceSteerAndAcc(const State& init_state, double original_steer_angle,
                                               double wheel_base, const PurePursuitConfigs& pp_params,
                                               double* desired_acc,
                                               const std::string& lc_avoid_target_id = std::string()) const;

  void LimitLongitudinalControlEgo(double dt, double velocity, double steer_angle, double wheel_base, double last_acc,
                                   double* const desired_acc, double min_jerk, double min_acc);
  void LimitLongitudinalControlSocial(double dt, double velocity, double steer_angle, double wheel_base, double last_acc,
                                      double* const desired_acc, double min_jerk, double min_acc);
  // 借道专用纵向限幅：与 Ego 相同的 jerk/加速度基础限幅之上，叠加按方向盘转角→曲率限速
  // （表定 + 横向加速度模型取更保守者）与直线限速 v_straight_limit 的进一步压顶。
  void LimitLongitudinalControlForBorrow(double dt, double velocity, double steer_angle, double wheel_base,
                                         double last_acc, double* const desired_acc, double min_jerk, double min_acc,
                                         double v_straight_limit);
  void LimitLateralControl(double dt, double velocity, double last_steer_angle, double* const steer_angle);

  // Like LimitLateralControl but without the steer-rate clamp (use_cacc=false).
  void LimitLateralControlNoRate(double dt, double velocity, double last_steer_angle, double* const steer_angle);

  double SteerAngleRateLimit(double velocity, double steer_ratio) const;

  const std::shared_ptr<ReferenceLineInfo> GetTargetRefLine(const DcpAction& action, Frame* const frame);

  // second_leading_vehicle：距自车第二近的前车候选（id + state(s,v,a)），仅作输出观察，默认不参与决策；
  // second_leading_vehicle->first 为空表示无次近目标。


  // 静止 leading 变道脱出可行性(数学判据,命中则调用方不将其作为前车):
  // 意图门控 gap 有前车且 lat_track_offset==0;自车 v0<3m/s;leading 静止(|v|<=0.15,is_static)且非领航。
  // 几何:从当前状态以 v0 用 PP 前视律沿期望路径 rollout 探针轨迹,逐位姿组合 box 与障碍 box
  // 四轴投影重叠检验(深度>0.2m 记为冲突,静止障碍下时间消去);无悔中止:d_rear>=v0*0.8+v0^2/6。
  bool CanMergeAwayStaticLeading(const CandidateTrajectoryPoint& initial_point,
                                 const ObstacleInfo* obs,
                                 const std::vector<pnc::PathPoint>* path_ptr) const;

  // Leader with an articulated trailer: lower start_s to the trailer's, which swings inside the
  // tractor's heading in turns (L4-46178). Returns true if the trailer set start_s.
  static bool LowerLeadStartSByTrailer(const ReferenceLine& reference_line, const ObstacleInfo& obs,
                                       SLBoundary* const sl_boundary);
  // Heading and speed of the part at start_s: the trailer if from_trailer, else the leader box
  static void LeadMotionAtStartS(const ObstacleInfo& obs, bool from_trailer, double* const theta,
                                 double* const v);

  bool FindEgosLeadingVehicle(Frame* const frame, const CandidateTrajectoryPoint& initial_point,
                              const std::shared_ptr<ReferenceLineInfo>& target_ref_line, const DcpAction& action,
                              std::pair<std::string, LonState>* const leading_vehicle,
                              EudmScenario* const scenario = nullptr,
                              std::pair<std::string, LonState>* const second_leading_vehicle = nullptr,
                              const std::string& gap_front_id = "",
                              const std::string& gap_rear_id = "",
                              const std::vector<pnc::PathPoint>* path_ptr = nullptr);

  bool FindLeadVehicleOnLeaderRefLine(Frame* const frame, const CandidateTrajectoryPoint& initial_point,
                                      std::pair<std::string, LonState>* const leading_vehicle,
                                      const std::string& lc_avoid_target_id = std::string(),
                                      bool platoon_only = false,
                                      std::pair<std::string, LonState>* const second_leading_vehicle = nullptr,
                                      const std::vector<pnc::PathPoint>* path_ptr = nullptr);

  void FindObstsLeadingVehicle(size_t index, const std::vector<ObstacleInfo>& obst_vec,
                               const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
                               LonState* const leading_lon_state, std::string* const leading_id = nullptr);

  bool FindObstsLeadingVehicleProtection(size_t index, const std::vector<ObstacleInfo>& obst_vec,
                                         const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
                                         const std::string& ego_leading_id);

  // Detect cut-in (leading distance sudden drop or leading id change), adapt time-headway / safe-distance /
  // min_jerk / min_acc with linear recovery.
  void ApplyCutInAdaptation(double sim_dt, const LonState& leading_state, const State& init_state, double *thw_factor,
                            double *safe_dist_factor, double* min_jerk, double* min_acc,
                            const std::string& leading_id = "");

  // Backup future: deceleration-to-stop along the platoon leader's ref line.
  void GenerateBackupFuture(Frame* const frame);

  // Sharp/U-turn lock: heading diff vs lead or small turn radius at low speed locks it;
  // sustained small heading error + small lateral offset unlocks it.
  void UpdateSharpTurnState(Frame* const frame);

  bool PrecomputeLeadVehicle(Frame* const frame, EudmScenario* const scenario);

  // Lead vehicle speed at the current sim step; -1 if the lead is invalid or not in the simulation.
  double LeadSimSpeed() const;

  // A social vehicle followed by ego does not speed up beyond the lead vehicle (ego never passes the lead). One
  // already faster than the lead keeps its speed; deceleration is not limited.
  static double CapAccByLeadSpeed(double v, double acc, double lead_v, double dt);

  double WheelBaseEstimation(double length);

 private:
  ForwardSimulationConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<Future> futures_;
  std::unique_ptr<SafetyChecker> safety_checker_ptr_;

  // Platoon moderate -> conservative: earliest recorded collision and the virtual obstacle derived from it.
  PlatoonCollisionRecord platoon_moderate_collision_;
  VirtualObstacle active_virtual_obstacle_;
  CandidateTrajectoryPoint plannig_start_point_;
  double wheel_base_ = 0.0;

  // Cut-in detection memory: previous leading-vehicle distance/id (global cross-frame state).
  static double last_leading_s_;
  static bool cut_in_active_;
  static double cut_in_duration_;
  static bool braking_comfort_;
  // A pedestrian was the ego's leader at some step of this future: the ego must not accelerate for the rest of it.
  static bool pedestrian_ahead_;
  // Gap lateral track offset: once computed for an action, all later steps reuse it; reset each planning cycle.
  static double lat_track_offset_;
  bool merge_away_excluded_ = false;
  // CanMergeAwayStaticLeading 命中(静止目标被排除)时置 true:LimitLongitudinalControlEgo 在车速>=1m/s 后加速上限置 0(<1m/s 允许起步)。

  // platoon-moderate 队列本帧第一步推演出的前车目标 id 及该队列是否推演成功；
  // 用于 borrow 目标一致性校验：moderate 成功时 borrow 目标必须与之一致。
  std::string platoon_moderate_leading_id_;
  bool platoon_moderate_ok_ = false;
  // DCP 树中所有动作序列的第二层（index 1）横向行为是否都是 PLATOON_FOLLOWING
  // （即本帧没有变道备选）。platoon_only（变道侧方避让）与
  // skip_last_half_second（忽略末段 0.5s 碰撞）共用此判据；原实现用
  // "序列数 <= 2" 作代理判据，加入 borrow 队列后序列数变为 3+，代理判据失效。
  bool all_sequences_platoon_ = false;

  // Per-lateral-behavior cut-in state/timer for a cut-in seen at the lay1 first step of the previous forward sim
  // (recovery via the shared cut_in_active_/cut_in_duration_ mechanism).
  static std::unordered_map<int, bool> first_step_cut_in_active_;
  static std::unordered_map<int, double> first_step_cut_in_duration_;
  // Whether the ego's leading vehicle is faster than ego (ApplyCutInAdaptation).
  static bool leading_vehicle_faster_;
  // Previous leading vehicle id, for cut-in detection on id change.
  static std::string last_leading_id_;

  // Sharp/U-turn lock state and recovery frame counter.
  static bool sharp_turn_active_;
  static int sharp_turn_recovery_counter_;

  static std::string lead_vehicle_target_lane_id_;

  // ===== BORROW 借道跨帧状态（PrepareBorrowTargetAndPath 每 scenario 刷新，
  // 拒绝路径与 SimulationInit 清空/复位） =====
  // GenerateBorrowTrajectory 生成的借道轨迹（Bezier 自适应点 + borrow 道前方段）。
  static std::vector<pnc::PathPoint> borrow_path_;
  // borrow_path_（及 borrow_bezier_pts_）当前内容所属的坐标系原点，即生成时或上次
  // 帧间变换后的定位位姿。坐标系原点每 planning 周期重建（--use_utm_coordinate=
  // false），缓存轨迹在复用前必须据此刚体变换到当帧；is_valid==false 表示不可用。
  static pnc::LocalizePose borrow_path_localize_pose_;
  // 生成 borrow_path_ 时的目标车 box 数值副本（borrow_target_ 指针跨帧会悬垂，
  // 只能存副本）：随轨迹一起做帧间变换，用于判断目标车是否已明显移动而需重生成。
  static pnc::Box2d borrow_path_target_box_;
  // 借道曲线 5 个控制点（start、A 段中点、mid、B 段中点、end），生成成功且开
  // 调试打印时缓存；复用帧据此重打 BORROW_BEZIER 行供
  // scripts/plot_borrow_trajectory.py 绘制，与 borrow_path_ 同生命周期。
  static std::vector<pnc::Vec2d> borrow_bezier_pts_;
  // 确认的待 borrow 目标车指针（指向 obstacle_groups_ 内部，可能随增删/排序失效，
  // 使用以 id 为准）。
  static const ObstacleInfo* borrow_target_;
  // 待 borrow 目标车 id（= borrow_target_->obst_id）。
  static std::string borrow_target_id_;
  // 本帧要 borrow 的道路 id（DetermineBorrowSide 选出、轨迹生成成功后写入）。
  static std::string borrow_lane_id_;
  // 借道侧向（DetermineBorrowSide/GenerateBorrowTrajectory 判定），与 borrow_lane_id_ 同生命周期。
  static BorrowSide borrow_side_;
  // 借道车道场景模式：1=领航车道与自车道不同（借领航道），2=相同（借自车道），0=本帧未判定。
  static int borrow_lane_mod_;

  static std::unordered_map<int, std::string> last_lay1_first_step_leading_id_;
  static std::unordered_map<int, double> last_lay1_first_step_leading_s_;

  static std::unordered_map<int, bool> first_step_processed_;

  // Global cross-frame state (forward simulation is single-threaded).
  static std::unordered_map<std::string, std::vector<ObstacleInfo>>
      obstacle_groups_;
  // Ego's lateral offset on the platoon leader ref line (ClosedLoopSimulate), fallback for inferring the leader's
  // turn direction.
  static double ego_platoon_l_;
  // Leader turn direction this cycle, latched from its turn signal with a hold after the signal switches off.
  static pnc::TurnSignal lc_turn_dir_;
  // Wall-clock time lc_turn_dir_ was last refreshed (implements the hold).
  static double lc_turn_dir_last_seen_time_;
  static std::unordered_map<std::string, bool> obs_is_static_;

  // Lead-vehicle precomputation step (only the fields used when applying it).
  struct LightObstacleInfo {
    SLBoundary sl_boundary;
    pnc::Box2d bounding_box;
    CandidateTrajectoryPoint pt;
    bool has_trailer = false;
    pnc::Box2d trailer_box;
    LightObstacleInfo(const SLBoundary& _sl_boundary, const pnc::Box2d& _bounding_box, const CandidateTrajectoryPoint& _pt)
        : sl_boundary(_sl_boundary), bounding_box(_bounding_box), pt(_pt) {}
  };

  // Platoon leader (V2V) follows its prediction with uniform acceleration, identical across futures: precompute 30
  // steps once per planning cycle.
  static bool lead_precomputed_;
  static std::vector<LightObstacleInfo> lead_precomputed_steps_;
  static int lead_precomputed_step_index_;

  // 当前 future 整个动作序列（第 1 层起）仿真结束时的相对时间，在 SimulateOneFuture 里计算。追及判定（FindGapVehicles）用它换算“剩余仿真时间”（= sim_horizon_end_time_ − 当前仿真时刻），避免用单层 during_time 减跨层累计的时间导致后续层剩余时间恒为 0。
  double sim_horizon_end_time_ = 0.0;

  // 加塞改判保持态（滞回）：改判成立后 reassign_lambda 基数抬高，退出需要输入越过更高的线；换加塞车（lead_rear 变化）即复位。层间/帧间共用。
  bool cut_in_reassess_hold_ = false;
  std::string cut_in_reassess_id_;

  // 第四路压力（等待超时）：因 gap 后车阻挡长时间切不进领航车车道且未发生改判时，按规划帧包时间累计等待时长，5 s 起压、10 s 饱和。
  // 同帧多次评估（多 future×多层）用帧戳去重，只在帧界推进一次；改判成功、gap 后车消失或帧间隔异常（回放重启）即清零。
  double gap_wait_time_ = 0.0;          // 已累计等待时长 (s)
  double gap_wait_last_stamp_ = -1.0;   // 上次处理的规划帧戳 (bag time)
  bool gap_wait_frame_blocked_ = false; // 本帧定稿的 gap 后车是否非空（改判前的领航后车或改判后的新后车都算）：非空即仍在等待，继续计时

  // 贴边 offset 每层算一次 + 层间 λ 偏置（见 ApplyGapBasedPlanning）：
  // FindGapVehicles 每动作层调一次，层号由 SimulateOneFuture 的循环变量 ai 透传（action_layer，从 1 起计）；action_layer==1 即新 future 首层，复位跨层状态，future 间完全重算。
  int gap_layer_idx_ = 0;               // 当前 future 内的动作层号（1/2/3）
  bool gap_step0_cache_valid_ = false;  // 本层 step0 已算出：后续 9 个仿真步无论 0/非0 直接沿用
  double gap_step0_offset_ = 0.0;       // 本层 step0 的 lat_track_offset 结果
  bool gap_layer1_valid_ = false;       // 第 1 层 step0 结果已记录（供层 2/3 λ 偏置）
  double gap_layer1_offset_ = 0.0;      // 第 1 层 step0：非0=贴边等待，0=可切入（紧急豁免用各层自己的 urgent_cut_in，不跨层记录）
};
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_