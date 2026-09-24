/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LOCP_COMPONENTS_H_
#define SAFETY_COMMON_LOCP_COMPONENTS_H_

#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include "common/math/vec2d.h"

// Forward declarations to avoid circular includes and Config shadowing
namespace deepway {
namespace pnc {
class PredictionObstacle;
class PredictionObstacles;
class LocalizationPose;
}  // namespace pnc
}  // namespace deepway

namespace deepway {
namespace safety {
struct LocalView;

struct EgoCurvatureEstimatorInput {
  double steering_angle_deg{0.0};
  double yaw_rate_rad_per_s{0.0};
  double speed_mps{0.0};
};

enum class EgoCurvatureEstimatorStatus {
  kOk,
  kNonFiniteInput,
  kReverseSpeed,
};

struct EgoCurvatureEstimatorOutput {
  double curvature_1pm{0.0};
  double steering_curvature_1pm{0.0};
  double yaw_rate_curvature_1pm{0.0};
  double filtered_yaw_rate_curvature_1pm{0.0};
  double curvature_rate_1pmps{0.0};
  double curvature_disagreement_1pm{0.0};
  double confidence{0.0};
  EgoCurvatureEstimatorStatus status{EgoCurvatureEstimatorStatus::kOk};

  bool Valid() const noexcept {
    return status == EgoCurvatureEstimatorStatus::kOk;
  }
};

struct EgoCurvatureEstimatorConfig {
  double steering_ratio{24.85};
  double wheelbase_m{5.9};
  double degrees_to_radians{0.017453292519943295};
  double minimum_speed_mps{1.0};
  double curvature_saturation_1pm{0.1};
  double steering_offset_deg{0.0};
  double backlash_deg{3.0};
  double steering_scale{0.9906443552};
  double understeer_coefficient_s2_per_m{0.0064868316};
  double sample_time_sec{0.1};
  double steering_filter_cutoff_hz{1.0};
  uint32_t steering_filter_prefill_samples{50};
  double curvature_rate_filter_cutoff_hz{1.0};
  double maximum_curvature_rate_1pmps{0.02};
  double curvature_disagreement_full_scale_1pm{0.01};
};

class SymmetricBacklashFilter final {
 public:
  double Update(double input, double full_width);
  void Reset() noexcept;

 private:
  bool initialized_{false};
  double output_{0.0};
};

class EgoCurvatureEstimator final {
 public:
  EgoCurvatureEstimator() = default;
  EgoCurvatureEstimatorOutput Update(
      const EgoCurvatureEstimatorInput& input);
  void Reset() noexcept;
  bool SetConfig(const EgoCurvatureEstimatorConfig& config);
  const EgoCurvatureEstimatorConfig& Config() const noexcept;
  static std::vector<std::string> ValidateConfig(
      const EgoCurvatureEstimatorConfig& config);

 private:
  struct FirstOrderFilterState {
    bool initialized{false};
    double previous_input{0.0};
    double previous_output{0.0};
  };

  double UpdateFirstOrderFilter(double input, double cutoff_hz,
                                uint32_t prefill_samples,
                                FirstOrderFilterState* state);

  EgoCurvatureEstimatorConfig config_;
  SymmetricBacklashFilter backlash_filter_;
  bool curvature_initialized_{false};
  FirstOrderFilterState steering_filter_state_;
  FirstOrderFilterState curvature_rate_filter_state_;
  double filtered_yaw_rate_curvature_1pm_{0.0};
  double last_curvature_1pm_{0.0};
};

struct EgoMotionPredictionInput {
  double speed_mps{0.0};
  double yaw_rate_rad_per_s{0.0};
  double curvature_1pm{0.0};
  double curvature_rate_1pmps{0.0};
};

struct EgoMotionPredictionConfig {
  double horizon_sec{2.0};
  double time_step_sec{0.05};
  double yaw_rate_time_constant_sec{0.3};
  double curvature_rate_decay_time_sec{0.4};
};

struct EgoPredictedState {
  double relative_time_sec{0.0};
  double rear_axle_x{0.0};
  double rear_axle_y{0.0};
  double heading_rad{0.0};
  double yaw_rate_rad_per_s{0.0};
  double curvature_1pm{0.0};
};

class EgoMotionPredictor final {
 public:
  bool SetConfig(const EgoMotionPredictionConfig& config);
  const EgoMotionPredictionConfig& Config() const noexcept;
  std::vector<EgoPredictedState> Predict(
      const EgoMotionPredictionInput& input) const;
  static std::vector<std::string> ValidateConfig(
      const EgoMotionPredictionConfig& config);

 private:
  EgoMotionPredictionConfig config_;
};

enum class CollisionSide {
  kNone,
  kLeft,
  kRight,
};

struct EgoEnvelopeConfig {
  double vehicle_length_m{7.975};
  double vehicle_width_m{2.55};
  double rear_axle_to_center_m{2.5335};
  double longitudinal_margin_m{0.3};
  double lateral_margin_m{0.2};
};

struct EgoEnvelopeOccPolygon {
  int original_index{-1};
  std::vector<pnc::Vec2d> points;
  double relative_time_sec{0.0};  // 0.0 = current OCC polygon; >0 = predicted obstacle at this time
};

struct EgoEnvelopeCollisionResult {
  bool collision{false};
  double ttc_sec{std::numeric_limits<double>::infinity()};
  CollisionSide side{CollisionSide::kNone};
  int collision_polygon_index{-1};
  double collision_x{0.0};
  double collision_y{0.0};
  double collision_lateral_distance_to_trajectory_m{0.0};
  double minimum_clearance_m{std::numeric_limits<double>::infinity()};
};

class EgoEnvelopeCollisionChecker final {
 public:
  bool SetConfig(const EgoEnvelopeConfig& config);
  const EgoEnvelopeConfig& Config() const noexcept;
  EgoEnvelopeCollisionResult Check(
      const std::vector<EgoPredictedState>& states,
      const std::vector<EgoEnvelopeOccPolygon>& polygons) const;
  static std::vector<std::string> ValidateConfig(
      const EgoEnvelopeConfig& config);

 private:
  EgoEnvelopeConfig config_;
};

// =============================================================================
// Occupancy Grid — 占用栅格评估
// 3 条带 × 2 段 = 6 个窗格，用于判断避让方向是否安全
// =============================================================================

// 单个占用栅格窗格
struct OccupancyGridCell {
  enum class Type {
    EGO = 0,        // 条带 中 · rear:  自车所在区域
    REAR_LEFT = 1,  // 条带 左 · rear:  左后方区域
    REAR_RIGHT = 2, // 条带 右 · rear:  右后方区域
    FWD_LEFT = 3,   // 条带 左 · fwd:   左前方区域
    FWD_EGO = 4,    // 条带 中 · fwd:   当前车道前方
    FWD_RIGHT = 5,  // 条带 右 · fwd:   右前方区域
  };

  Type type = Type::EGO;
  double x_min = 0.0;  // 纵向起始 (车辆坐标系, m)
  double x_max = 0.0;  // 纵向终止 (车辆坐标系, m)
  double y_min = 0.0;  // 横向下界 (车辆坐标系, m)
  double y_max = 0.0;  // 横向上界 (车辆坐标系, m)

  // Phase 1: 当前占用
  bool occupied = false;

  // Phase 3: 预测占用 (预留)
  bool predicted_occupied = false;
  double predicted_occupy_time_sec = 999.0;
};

// 完整的占用栅格 (6 个窗格 + 可行驶边界)
struct OccupancyGrid {
  bool valid = false;

  // 纵向分段点 (车辆坐标系, m)
  double rear_range_m = -20.0;       // 后方边界
  double mid_point_m = 0.0;          // 0.5 * ego_speed_mps
  double forward_range_m = 0.0;      // max(lead_dist, 1.5 * ego_speed_mps)

  // 横向可行驶边界 (来自车道线/路沿, 车辆坐标系, m)
  double left_boundary_m = 0.0;      // 最外侧左边界 (left/left_left/left_edge 中最靠近 ego 的)
  double right_boundary_m = 0.0;     // 最外侧右边界 (right/right_right/right_edge 中最靠近 ego 的)
  double left_lane_boundary_m = 0.0; // 当前车道左线 (left.c0)
  double right_lane_boundary_m = 0.0;// 当前车道右线 (right.c0)

  // Source of boundaries
  bool from_lane_lines = false;      // true = from lane lines, false = from funnel
  bool from_funnel = false;          // true = fallback from lead vehicle trail
  bool has_virtual_lane = false;     // true = one or more lane boundaries are virtualized

  // 6 个窗格
  std::vector<OccupancyGridCell> cells;
};

// =============================================================================
// Phase 2: Lead Funnel — 前车轨迹漏斗
// 无车道线时，利用前车/领航车历史轨迹构建可行驶边界
// =============================================================================

// 前车轨迹历史点
struct LeadVehicleTrail {
  int vehicle_id = 0;
  std::deque<pnc::Vec2d> history;  // ego 坐标系下的历史位置
  double last_update_time_ms = 0.0;
};

// Funnel 边界输出
struct FunnelBoundary {
  bool valid = false;
  double left_boundary_m = 0.0;   // OCC 滤波边界 (left_lane + 0.2)
  double right_boundary_m = 0.0;  // OCC 滤波边界 (right_lane - 0.2)
  double left_lane_boundary_m = 0.0;  // ego 车道左线
  double right_lane_boundary_m = 0.0; // ego 车道右线
  double left_left_m = 0.0;       // 虚拟左左线 (left_lane + 3.5)
  double right_right_m = 0.0;     // 虚拟右右线 (right_lane - 3.5)
  double confidence = 0.0;        // [0, 1]
  int trail_count = 0;            // 参与构建的前车数量
};

class LeadTrailManager final {
 public:
  struct LeadTrailConfig {
    double max_history_sec = 5.0;       // 历史轨迹保留时长
    double vehicle_width_margin_m = 0.3; // 前车宽度额外余量
    double lookahead_x_m = 50.0;        // 前向考虑范围
    double default_lane_width_m = 3.5;  // 默认车道宽度 (用于估算车道线)
    double min_trail_count_for_funnel = 3; // 至少需要多少轨迹点才有效
  };

  bool SetConfig(const LeadTrailConfig& config);
  const LeadTrailConfig& Config() const noexcept;

  // 更新：将前车位置转换到 ego 坐标系并记录
  void Update(const LocalView& local_view,
              double ego_x, double ego_y, double ego_heading,
              double current_time_ms);

  // 构建 funnel：从历史轨迹中提取可行驶边界
  FunnelBoundary GetFunnel(double ego_half_width) const;

  void Reset();

 private:
  pnc::Vec2d TransformToEgoFrame(const pnc::LocalizationPose& pose,
                                  double ego_x, double ego_y,
                                  double ego_heading) const;

  LeadTrailConfig config_;
  std::vector<LeadVehicleTrail> trails_;
  double current_time_ms_ = 0.0;
};

// =============================================================================
// Phase 3: Obstacle Predictor — 障碍物预测
// 预测障碍物 3s 内的未来位置，判断是否会占用窗格
// =============================================================================

struct ObstaclePredictedState {
  double relative_time_sec = 0.0;
  double x = 0.0;          // ego 坐标系
  double y = 0.0;
  double heading_rad = 0.0;
  double half_width = 0.0;
  double half_length = 0.0;
};

struct ObstaclePredictorConfig {
  double prediction_horizon_sec = 2.0;
  double time_step_sec = 0.1;
  bool use_prediction_module = true;  // 优先使用预测模块轨迹
};

class ObstaclePredictor final {
 public:
  bool SetConfig(const ObstaclePredictorConfig& config);
  const ObstaclePredictorConfig& Config() const noexcept;

  // 预测障碍物未来轨迹 (ego 坐标系)
  std::vector<ObstaclePredictedState> Predict(
      const pnc::PredictionObstacle& obs,
      double ego_x, double ego_y, double ego_heading) const;

  // 恒加速模型预测 (fallback)
  std::vector<ObstaclePredictedState> PredictConstantVelocity(
      double x0, double y0, double vx, double vy,
      double ax, double ay,
      double half_width, double half_length) const;

  void Reset();

 private:
  ObstaclePredictorConfig config_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCP_COMPONENTS_H_
