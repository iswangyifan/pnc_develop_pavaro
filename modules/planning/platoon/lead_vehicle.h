/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_LEAD_VEHICLE_H_
#define PLANNING_PLATOON_LEAD_VEHICLE_H_

#include <deque>
#include <vector>
#include <string>
#include <list>
#include <array>
#include <memory>

#include "Eigen/Core"

#include "platoon.pb.h"
#include "lead_vehicle.pb.h"
#include "pnc_point.pb.h"
#include "vehicle_signal.pb.h"
#include "pnc_map/reference_line.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/design_pattern/singleton.h"
#include "common/data_manager/data_manager.h"
#include "localization_pose.pb.h"
#include "common/math/vec2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/smoothness/cubic_spline_smoother.h"
#include "common/obstacle/obstacle.h"
#include "common/math/box2d.h"
#include "common/truck_config/truck_config_provider.h"
#include "platoon_state.pb.h"
#include "common/util/coordinate.h"


namespace deepway {
namespace planning {

class LeadVehicle {
 public:
  struct SXYPoint {
    double x;
    double y;
    double s;
  };

 public:
  using PathPoint = pnc::PathPoint;
  using TrajectoryPoint = pnc::TrajectoryPoint;
  using LocalizePose = pnc::LocalizePose;
  using LocalizationPose = pnc::LocalizationPose;
  using Vec2d = pnc::Vec2d;
  using TruckStateProvider = pnc::TruckStateProvider;
  using TurnSignal = pnc::TurnSignal;
  using TruckConfigProvider = pnc::TruckConfigProvider;

  struct HistoryDate {
    double timestamp;
    double x;
    double y;
    double theta;
    double s;
    double speed;
    double acc;
    std::string lane_id;
    TurnSignal turn_signal = TurnSignal::TURN_NONE;

    HistoryDate() = default;

    HistoryDate(const double time, const double _x, const double _y,
                const double _theta, const double _s, const double _speed,
                const double _acc, const std::string _lane_id = "",
                const TurnSignal& _turn_signal = TurnSignal::TURN_NONE)
        : timestamp(time),
          x(_x),
          y(_y),
          theta(_theta),
          s(_s),
          speed(_speed),
          acc(_acc),
          lane_id(_lane_id),
          turn_signal(_turn_signal) {}
  };

  struct Statistics {
    double left_position_error = 0.0;
    double right_position_error = 0.0;
    double position_error = 0.0;
    double mean_position_error = 0.0;

    double speed_error = 0.0;
    double mean_speed_error = 0.0;
  };

  struct PoseInfo {
    double x;
    double y;
    double theta;
    double s;

    PoseInfo() = default;

    PoseInfo(const double _x, const double _y, 
             const double _theta, const double _s)
        : x(_x)
        , y(_y)
        , theta(_theta)
        , s(_s) {}
  };

  struct SpeedInfo {
    double timestamp;
    double speed;
    double acc;

    SpeedInfo() = default;

    SpeedInfo(const double time, const double _speed, const double _acc)
        : timestamp(time)
        , speed(_speed)
        , acc(_acc) {}
  };

  enum Method {
    NO_METHOD = 0,
    LV_HISTORY = 1,
    QUINTIC_POLYNOMIAL = 2,
    DUBINS = 3,
    CUBIC_POLYNOMIAL = 4,
  };

 public:
  void Init(const std::shared_ptr<PlanningInternal>& internal) {
    internal_ = internal;
  }

  void UpdateInfo(
      const double planning_start_time,
      const pnc::LeadVehicles& lead_vehicles,
      const pnc::PlatoonState& platoon_state,
      const pnc::Localization& v2v_localization);

  // lane of lead vehicle
  std::string lane_id() const {
    return lane_id_;
  }

  std::string lane_id_before_lane_change() const {
    return lane_id_before_lane_change_;
  }

  PathPoint current_path_point() const {
    return current_path_point_;
  }

  bool GenerateReferenceLine(
      std::list<ReferenceLine>* const reference_lines);

  bool is_lane_change() const {
    return is_lane_change_;
  }

  TurnSignal lane_change_direction() const {
    return lane_change_direction_;
  }

  TurnSignal last_lane_change_direction() const {
    return last_lane_change_direction_;
  }

  PathPoint lane_change_start_point() const {
    PathPoint pt = lane_change_start_point_;
    if (!FLAGS_use_utm_coordinate) {
      double x = pt.x();
      double y = pt.y();
      double theta = pt.theta();
      pnc::TransformLocalToVehicleCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &x, &y, &theta);
      pt.set_x(x);
      pt.set_y(y);
      pt.set_theta(theta);
    }
    return pt;
  }

  // ReferenceLine reference_line() const {
  //   return reference_line_;
  // }

  void reset();

  std::vector<LocalizationPose> histroy_trajectory() const {
    return histroy_trajectory_;
  }

  std::vector<TrajectoryPoint> prediction_trajectroy() const {
    return prediction_;
  }

  bool is_valided() const {
    return is_valided_;
  }

  bool is_acc_invalid() const {
    return is_acc_invalid_;
  }

  // V2V 断开：EM 给的领航车加速度是 -99
  bool is_v2v_lost() const {
    return is_v2v_lost_;
  }

  LocalizationPose current_localize() const {
    return current_localize_;
  }

  double speed() const {
    return speed_;
  }

  double acceleration() const {
    return accelerate_;
  }

  double steer_angle() const; 

  std::shared_ptr<Obstacle> obstacle_ptr() const {
    return obstacle_ptr_;
  }

  std::shared_ptr<Obstacle> tractor_obstacle_ptr() const {
    return tractor_obstacle_ptr_;
  }

  std::shared_ptr<Obstacle> trailer_obstacle_ptr() const {
    return trailer_obstacle_ptr_;
  }

  // Obstacle obstacle() const {
  //   return *(obstacle_ptr_.get());
  // }

  pnc::Box2d tractor_box() {
    return tractor_box_;
  }

  bool is_trailer_valided() {
    return is_trailer_valided_;
  }

  pnc::Box2d trailer_box() {
    return trailer_box_;
  }

  double length() {
    return length_;
  }

  double width() {
    return width_;
  }

  ManeuverType maneuver_type() {
    return maneuver_type_;
  }

  bool is_high_beam_light_on() {
   return is_high_beam_light_on_;
  }

  bool is_low_beam_light_on() {
    return is_low_beam_light_on_;
  }

  bool is_emergency_light_on() {
    return is_emergency_light_on_;
  }

  bool is_horn_on() {
    return is_horn_on_;
  }

  bool is_wiper_on() {
    return is_wiper_on_;
  } 

  const pnc::BrakeInfo& brake_info() const {
    return info_.brake_info();
  }

  TurnSignal current_turn_signal() {
    return current_turn_signal_;
  }

  bool is_trailer_towing() const {
    return info_.vehicle_config().towing() != 2;
  }

  // 感知给的是几何中心（V2V 或融合单源），否则是后轴
  bool is_position_at_center() const {
    return message_source_ == 2 ||
           (message_source_ == 1 && info_.perception_id() == 0);
  }

  double weight() const {
    return info_.vehicle_config().weight();
  }

  std::string vehicle_id() const {
    return info_.vehicle_config().vehicle_id();
  }

  const double motor_torque_actual() const {
    return info_.throttle_info().motor_torque_actual();
  }

 private:
  class LeadReferenceFitStateMachine {
   public:
    struct Result {
      bool active = false;
      double weight = 0.15;
      double segment_length = 3.5;
    };

    Result Update(const double now, const bool turn_enter,
                  const double ego_speed, const double motion_kappa,
                  const double steering_kappa, const double normal_weight,
                  const double normal_segment_length);

    void Reset();

   private:
    enum class State {
      NORMAL = 0,
      LOW_SPEED_TURN = 1,
    };

    static constexpr bool kEnableContinuousSpeedInterpolation = false;
    static constexpr double kTurnExitKappa = 0.005;
    static constexpr uint32_t kTurnExitFrameCount = 10;
    static constexpr double kInterpolationStartSpeed = 15.0 / 3.6;
    static constexpr double kInterpolationEndSpeed = 20.0 / 3.6;
    static constexpr double kSpecialWeight = 0.15;
    static constexpr double kSpecialSegmentLength = 3.5;
    static constexpr double kMaxUpdateGap = 1.0;

    State state_ = State::NORMAL;
    uint32_t recovery_count_ = 0;
    double last_update_time_ = 0.0;
    bool has_last_update_time_ = false;
  };

  bool ChooseLeadVehicle(
      const pnc::LeadVehicles& lead_vehicles,
      const pnc::PlatoonState& platoon_state,
      pnc::LeadVehicle* const lead_vehicle_ptr);

  // V2V 报的加速度会在两种值之间跳（实测 -0.2/-0.9，按速度算只有 -0.27），
  // 取最近一段 V2V 速度拟合的斜率；报得更狠的急刹照收。拟合不出来时返回报的值。
  double FilterV2vAcceleration(const pnc::Localization& v2v_localization);

  // V2V 断开时没有加速度，按感知位置窗口拟合估计（写法参照 EUDM EstimateKeyObstacleAcc）。
  // 每帧都要调，样本够了才返回 true。
  bool EstimatePerceptionAcceleration(double measure_time, double* const acc);

  // 样本（时刻, x, y）二次拟合，返回加速度在 heading 方向的分量
  static double FitAlongHeadingAcc(
      const std::deque<std::array<double, 3>>& samples, double heading);

  void CreateObstacle();

  void CreateTractorTrailerObstacle();

  void set_current_localize();

  void set_history_trajectory();

  // Detects and handles a lead-vehicle position jump for the current frame.
  // Returns true if the frame is an outlier and should not be appended to the
  // history as usual (a persistent jump rebuilds the history internally).
  bool HandlePositionJump(HistoryDate current_data);

  void set_prediction_trajectory();

  void RemoveOverlappedSegment();

  bool EgoInHistoryPath();

  bool EgoInSupplementPath();

  double EgoSInSupplementPath();

  SXYPoint MatchPointInSupplementPath();

  bool ConditionSatisfiedForPolyPathOnFrenet(
      std::list<ReferenceLine>* const reference_lines,
      ReferenceLine* const ego_ref_line);

  bool FindEgoReferenceLine(
    const std::list<ReferenceLine>& reference_lines,
    ReferenceLine* const ego_ref_line);
  
  void FindLaneOfLeadVehicle(
      const std::list<ReferenceLine>& reference_lines);

  void PolynomialPathFromCartesian();

  void PolynomialPathByDubins();

  void PolynomialPathByCubicCurve(
      const double lead_x, 
      const double lead_y,
      const double lead_theta);

  void PolynomialPathFromFrenet(
      const ReferenceLine& reference_line);

  // 按刚启动的方式从自车到领航车重拟补充路径
  void RebuildSupplementPath(std::list<ReferenceLine>* const reference_lines);

  // 历史只留领航车当前点，相当于刚启动
  void KeepLatestHistoryOnly();

  // 兜底：历史和补充路径开头落在自车身后太远的点删掉，防止参考线越积越长
  void DropPointsFarBehindEgo();

  bool GenerateReferencePoints(
     std::vector<pnc::PathPoint>* const smoothed_path_points);

  void SmoothPointsSample(
      const double seg_length,
      const std::vector<SXYPoint>& points,
      std::vector<double>* const s_vec,
      std::vector<double>* const x_vec,
      std::vector<double>* const y_vec,
      double* const sampled_end_s);

  void TrimFoldBackSamplePoints(
      std::vector<double>* const s_vec,
      std::vector<double>* const x_vec,
      std::vector<double>* const y_vec);

  void SetReferenceLineProperties(
      ReferenceLine* const reference_line,
      const bool has_map);

  void RemoveLastSupplementPoints(const double s);

  void ConstructPointFromSpline(
    const double s,
    pnc::CubicSplineSmoother* const spline_xs,
    pnc::CubicSplineSmoother* const spline_ys,
    PathPoint* const point);

  double Distance(
      const LocalizationPose& pt1, 
      const LocalizationPose& pt2) {
    return std::hypot(pt1.x() - pt2.x(), pt1.y() - pt2.y());
  }

  double Distance(
      const Vec2d& pt1, 
      const LocalizationPose& pt2) {
    return std::hypot(pt1.x() - pt2.x(), pt1.y() - pt2.y());
  }

  double Distance(
      const double x, const double y,
      const LocalizationPose& pt2) {
    return std::hypot(x - pt2.x(), y - pt2.y());
  }

  double Distance(
      const Vec2d& pt1, 
      const SXYPoint& pt2) {
    return std::hypot(pt1.x() - pt2.x, pt1.y() - pt2.y);
  }

  Eigen::VectorXd CalculateCubicPolyCurve(
      const double x_0, const double y_0, const double dy_0,
      const double x_1, const double y_1, const double dy_1);

  Eigen::VectorXd CubicPolynomialCurve(const double x0, const double dx0,
                                       const double x1, const double dx1,
                                       const double p);

  Eigen::VectorXd QuinticPolynomialCurve(
    const double x0, const double dx0, const double ddx0, 
    const double x1, const double dx1, const double ddx1, const double p);

  double QuinticPolynomialEvaluate(const int& order, const double& p,
                                   const Eigen::VectorXd& coef);

  ManeuverType TransManeuverType(const uint32_t maneuver_type) {
    if (maneuver_type == ManeuverType::UNKNOWN) {
      return ManeuverType::UNKNOWN;
    } else if (maneuver_type == ManeuverType::STATIONARY) {
      return ManeuverType::STATIONARY;
    } else if (maneuver_type == ManeuverType::MOVING) {
      return ManeuverType::MOVING;
    } else if (maneuver_type == ManeuverType::STRAIGHT) {
      return ManeuverType::STRAIGHT;
    } else if (maneuver_type == ManeuverType::LEFT_CHANGE) {
      return ManeuverType::LEFT_CHANGE;
    } else if (maneuver_type == ManeuverType::RIGHT_CHANGE) {
      return ManeuverType::RIGHT_CHANGE;
    } else  {
      return ManeuverType::UNKNOWN;
    }
  }

  void IsValied();

  bool IsLeadVehicleLegal();

  // 领航车位置或航向相对上一帧可信位姿突跳（感知跳到别的车、定位飘）。
  bool IsPoseJump();

  // 参考位姿按车速沿航向外推 dt 后，当前位姿是否超出突跳门限
  static bool ExceedsPoseJumpLimit(const LocalizationPose& ref,
                                   const double ref_speed, const double dt,
                                   const LocalizationPose& cur,
                                   double* const lat, double* const lon,
                                   double* const dtheta);

  bool IsOvertakeLeadVehicle(
      const std::list<ReferenceLine>& reference_lines);

  void CalculateLaneChangeProperty(
      const std::list<ReferenceLine>& reference_lines);

  bool CalculateLaneChangeProperty(
      const std::list<ReferenceLine>& reference_lines,
      const TurnSignal& turn_direction,
      const int seg_end,
      int* const start_turn_index);

  int TurnSignalSegmentEnd(const int begin) const;

  bool IsTurnSignalRecentlyOn(const TurnSignal& dir) const;

  bool IsLaneChangePointDeadth(
    const std::list<ReferenceLine>& reference_lines);

  bool IsContinueLastLaneChange(const int index);

  std::string TurnDirection(const TurnSignal& turn_direction) {
    if (turn_direction == TurnSignal::TURN_LEFT) {
      return "TURN_LEFT";
    } else if (turn_direction == TurnSignal::TURN_RIGHT) {
      return "TURN_RIGHT";
    } else {
      return "TURN_NONE";
    }
  }

  void TransLaneChangePointToCurrent() {
    if (FLAGS_use_utm_coordinate) {
      lane_change_start_point_ = reference_line_.GetReferencePoint(
        lane_change_start_point_.x(), lane_change_start_point_.y());
    } else {
      double x = lane_change_start_point_.x();
      double y = lane_change_start_point_.y();
      pnc::TransformLocalToVehicleCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &x, &y);
      lane_change_start_point_ = reference_line_.GetReferencePoint(x, y);
      x = lane_change_start_point_.x();
      y = lane_change_start_point_.y();
      double theta = lane_change_start_point_.theta();
      pnc::TransformVehicleToLocalCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &x, &y, &theta);
      lane_change_start_point_.set_x(x);
      lane_change_start_point_.set_y(y);
      lane_change_start_point_.set_theta(theta);
    }
  }

  bool IsTurnAlongLane(
      const HistoryDate& ponit, 
      const std::list<ReferenceLine>& reference_lines);

  void HandlePoseHistory();

  void HandleSpeedHistory();

  void DataStatistics();

  PoseInfo FindMatchPoint();

  PoseInfo FindMatchPoint(const Vec2d& pos,
                          const std::vector<PoseInfo>& ref_points);

  void DrawDebugInfo();

  bool CompleteLaneChange(const std::list<ReferenceLine>& reference_lines);

  void ChangeFitParams(double* const weight, double* const seg_length);

  void ApplyTollGateFitWeight(double* const weight) const;

  bool FindLowSpeedPredictionConnection(
      const std::vector<double>& x_vec,
      const std::vector<double>& y_vec, std::size_t history_begin,
      std::size_t* const prediction_begin,
      double* const prediction_s_origin,
      double* const connection_distance) const;

  bool IsNeedUseHistoryData(const std::list<ReferenceLine>& reference_lines);

  void CheckIsOnHighway();

  double CalculaterTimeHeadway();

  bool IsMoveBack(
      const pnc::Vec2d& origin_xy,
      const double origin_theta,
      const pnc::Vec2d& pt0, 
      const pnc::Vec2d& pt1);

  bool IsMoveBack(const HistoryDate& current_data);

 private:
  LeadReferenceFitStateMachine reference_fit_state_machine_;

  std::shared_ptr<PlanningInternal> internal_;

  std::string id_;
  double width_;
  double length_;
  double speed_;
  double accelerate_;
  double prev_accelerate_ = 0.0;
  // 最近一段 V2V 的 (时间戳, 速度)，给加速度做基准
  std::deque<std::pair<double, double>> v2v_speed_history_;
  double steer_angle_;
  double planning_start_time_;
  bool is_valided_ = true;
  bool is_trailer_valided_ = false;
  pnc::LeadVehicle info_;
  double lead_vehicle_timestamp_ = 0.0;
  uint32_t message_source_ = 2;

  pnc::Box2d box_;
  pnc::Box2d tractor_box_;
  pnc::Box2d trailer_box_;
  // Obstacle obstacle_;
  std::shared_ptr<Obstacle> obstacle_ptr_;
  std::shared_ptr<Obstacle> tractor_obstacle_ptr_;
  std::shared_ptr<Obstacle> trailer_obstacle_ptr_;

  std::vector<LocalizationPose> histroy_trajectory_;
  std::vector<HistoryDate> history_datas_;
  ManeuverType maneuver_type_;
  // pose in local coord
  std::vector<pnc::PathPoint> prediction_trajectroy_;
  std::vector<pnc::TrajectoryPoint> prediction_;

  // need to align time, vehicle coord
  PathPoint current_path_point_;
  // local coord
  LocalizationPose current_localize_;

  LocalizationPose leader_pose_in_ego_;

  LocalizationPose prediction_localize_;

  std::string lane_id_;
  std::string last_lane_id_;
  double lv_dis2_nearest_lane_ = 0.0;
  std::string lane_id_before_lane_change_;
  int virtual_lane_id_ = 9999;
  std::string last_ego_ref_line_id_;

  bool is_lane_change_;
  PathPoint lane_change_start_point_;
  PathPoint fist_time_lane_change_start_point_;
  TurnSignal lane_change_direction_ = TurnSignal::TURN_NONE;
  TurnSignal last_lane_change_direction_ = TurnSignal::TURN_NONE;
  // 上一次变道判定结束的时刻。起点不晚于它的打灯段属于那次变道，不再重判。
  double lane_change_end_time_ = -1.0;

  ReferenceLine reference_line_;

  // local loc, do not be origin of vehicle coord
  Vec2d origin_;
  double ego_heading_;
  double ego_speed_;
  // local coord
  std::vector<SXYPoint> supplement_points_;
  double last_history_s_ = 0.0;
  double forward_s_ = 0.0;
  int jump_count_ = 0;
  // 最近一帧可信的领航车位姿（局部系），突跳帧不更新
  LocalizationPose last_legal_pose_;
  double last_legal_speed_ = 0.0;
  double last_legal_time_ = 0.0;
  bool last_legal_at_center_ = false;
  bool has_last_legal_pose_ = false;
  double pose_jump_check_time_ = -1.0;
  bool is_pose_jump_ = false;
  // 上一帧原始位姿（不管是否突跳），用来判突跳期间数据自身是否连续
  LocalizationPose last_raw_pose_;
  double last_raw_speed_ = 0.0;
  double last_raw_time_ = 0.0;
  bool has_last_raw_pose_ = false;
  // 这一段连续突跳的起始时刻，-1 表示当前没在突跳
  double pose_jump_start_time_ = -1.0;
  Eigen::VectorXd last_supplement_coeffs_;
  Method last_supplement_method_ = Method::NO_METHOD;
  std::vector<PoseInfo> last_ref_line_pts_;
  double last_retain_s_ = 0.0;

  bool is_high_beam_light_on_ = false;
  bool is_low_beam_light_on_ = false;
  bool is_emergency_light_on_ = false;
  bool is_horn_on_ = false;
  bool is_wiper_on_ = false;
  TurnSignal current_turn_signal_ = TurnSignal::TURN_NONE;

  bool is_lead_vailed_;
  bool is_ego_vailed_;
  std::vector<PoseInfo> lv_pose_his_;
  std::vector<PoseInfo> ego_pose_his_;
  std::vector<SpeedInfo> lv_speed_his_;
  std::vector<SpeedInfo> ego_speed_his_;
  Statistics all_statistics_;
  Statistics current_statistics_;
  uint64_t speed_sequence_num_ = 0;
  uint64_t position_sequence_num_ = 0;

  bool is_on_highway_ = false;
  bool use_history_data_ = false;

  bool is_acc_invalid_ = false;

  bool is_v2v_lost_ = false;
  // 感知位置样本（测量时刻, 局部 x, y），换目标、换源、跳变时清空
  std::deque<std::array<double, 3>> perception_pose_samples_;
  uint32_t perception_sample_id_ = 0;
  uint32_t perception_sample_source_ = 0;

 private:
  LeadVehicle() {}
  DECLARE_SINGLETON(LeadVehicle)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_LEAD_VEHICLE_H_
