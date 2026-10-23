/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <unistd.h>

#include "glog/logging.h"
#include "control_msgs/proto/Control.pb.h"
#include "geometry_msgs/proto/PoseStamped.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "pavaro/component/component.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "perception_em_msgs/proto/OccPolygons.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "perception_nn_msgs/proto/TollAccess.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/interface/ros/safety_close_topic.h"
#include "hybrid_pnc_handoff.h"

namespace deepway {
namespace simulator {
namespace {

constexpr double kEpsilon = 1.0e-6;
constexpr char kDynamicModelResetTopic[] =
    "/safety_close/dynamic_model/reset";

struct Pose2d {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  bool valid = false;
};

double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

class RelayStats {
 public:
  RelayStats(std::string input_topic, std::string output_topic,
             bool transform)
      : input_topic_(std::move(input_topic)),
        output_topic_(std::move(output_topic)), transform_(transform) {}

  void OnInput() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (has_last_input_) {
      const double elapsed = std::chrono::duration<double>(now - last_input_).count();
      if (elapsed > 0.0) {
        const double instantaneous_hz = 1.0 / elapsed;
        input_hz_ = input_hz_ == 0.0 ? instantaneous_hz
                                      : 0.9 * input_hz_ + 0.1 * instantaneous_hz;
      }
    }
    has_last_input_ = true;
    last_input_ = now;
    callback_start_ = now;
    ++input_count_;
  }

  void OnOutput() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++output_count_;
    const auto now = std::chrono::steady_clock::now();
    if (has_last_output_) {
      const double elapsed = std::chrono::duration<double>(now - last_output_).count();
      if (elapsed > 0.0) {
        const double instantaneous_hz = 1.0 / elapsed;
        output_hz_ = output_hz_ == 0.0 ? instantaneous_hz
                                        : 0.9 * output_hz_ + 0.1 * instantaneous_hz;
      }
    }
    has_last_output_ = true;
    last_output_ = now;
    const double latency_ms = std::chrono::duration<double, std::milli>(
        now - callback_start_).count();
    latency_ms_ = output_count_ == 1 ? latency_ms
                                     : 0.9 * latency_ms_ + 0.1 * latency_ms;
    MaybeLog();
  }

  void OnPoseNotReadyDrop() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++pose_not_ready_drop_count_;
    MaybeLog();
  }

  void OnTransformFailure() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++transform_failure_count_;
    MaybeLog();
  }

 private:
  void MaybeLog() const {
    if (input_count_ % 100 != 0) return;
    AINFO << "close relay input=" << input_topic_
              << " output=" << output_topic_
              << " policy=" << (transform_ ? "transform" : "passthrough")
              << " in=" << input_count_ << " out=" << output_count_
              << " pose_not_ready_drop=" << pose_not_ready_drop_count_
              << " transform_failure=" << transform_failure_count_
              << " input_ewma_hz=" << input_hz_
              << " output_ewma_hz=" << output_hz_
              << " callback_to_publish_ewma_ms=" << latency_ms_;
  }

  std::string input_topic_;
  mutable std::mutex mutex_;
  std::string output_topic_;
  bool transform_ = false;
  uint64_t input_count_ = 0;
  uint64_t output_count_ = 0;
  uint64_t pose_not_ready_drop_count_ = 0;
  uint64_t transform_failure_count_ = 0;
  bool has_last_input_ = false;
  bool has_last_output_ = false;
  std::chrono::steady_clock::time_point last_input_;
  std::chrono::steady_clock::time_point callback_start_;
  std::chrono::steady_clock::time_point last_output_;
  double input_hz_ = 0.0;
  double output_hz_ = 0.0;
  double latency_ms_ = 0.0;
};

class CoordinateTransformer {
 public:
  CoordinateTransformer(const Pose2d& source, const Pose2d& target)
      : source_(source), target_(target) {}

  bool TransformTrafficLights(perception_nn_msgs::msg::Objects* message) const {
    for (int i = 0; i < message->objects_size(); ++i) {
      auto* object = message->mutable_objects(i);
      if (!object->has_box3d()) continue;
      auto* box = object->mutable_box3d();
      if (box->center_size() < 2 || !std::isfinite(box->center(0)) ||
          !std::isfinite(box->center(1))) {
        return false;
      }
      double x = box->center(0);
      double y = box->center(1);
      TransformPoint(&x, &y);
      box->set_center(0, static_cast<float>(x));
      box->set_center(1, static_cast<float>(y));
      if (box->has_yaw()) {
        if (!std::isfinite(box->yaw())) return false;
        box->set_yaw(static_cast<float>(TransformHeading(box->yaw())));
      }
    }
    return true;
  }

  void TransformPoint(double* x, double* y, double* heading = nullptr) const {
    VehicleToWorld(source_, x, y, heading);
    WorldToVehicle(target_, x, y, heading);
  }

  void TransformVector(double* x, double* y) const {
    VehicleVectorToWorld(source_, x, y);
    WorldVectorToVehicle(target_, x, y);
  }

  double TransformHeading(double heading) const {
    return NormalizeAngle(heading + source_.heading - target_.heading);
  }

  static void WorldToVehicle(const Pose2d& ego, double* x, double* y,
                             double* heading = nullptr) {
    const double dx = *x - ego.x;
    const double dy = *y - ego.y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = dx * c + dy * s;
    *y = dy * c - dx * s;
    if (heading != nullptr) {
      *heading = NormalizeAngle(*heading - ego.heading);
    }
  }

  static void VehicleToWorld(const Pose2d& ego, double* x, double* y,
                             double* heading = nullptr) {
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    const double local_x = *x;
    const double local_y = *y;
    *x = ego.x + local_x * c - local_y * s;
    *y = ego.y + local_y * c + local_x * s;
    if (heading != nullptr) {
      *heading = NormalizeAngle(*heading + ego.heading);
    }
  }

  static void WorldVectorToVehicle(const Pose2d& ego, double* x, double* y) {
    const double raw_x = *x;
    const double raw_y = *y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = raw_x * c + raw_y * s;
    *y = raw_y * c - raw_x * s;
  }

  static void VehicleVectorToWorld(const Pose2d& ego, double* x, double* y) {
    const double raw_x = *x;
    const double raw_y = *y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = raw_x * c - raw_y * s;
    *y = raw_y * c + raw_x * s;
  }

 private:
  Pose2d source_;
  Pose2d target_;
};

Pose2d BuildPose(const localization_msgs::msg::LocalizeOutput& message) {
  Pose2d pose;
  if (!message.has_local_localize_result()) return pose;
  const auto& result = message.local_localize_result();
  pose.x = result.position().x();
  pose.y = result.position().y();
  pose.heading = result.euler_ypr().x();
  pose.valid = std::isfinite(pose.x) && std::isfinite(pose.y) &&
               std::isfinite(pose.heading);
  return pose;
}

Pose2d ToSimWorldPose(const Pose2d& origin, const Pose2d& pose) {
  Pose2d out;
  if (!origin.valid || !pose.valid) return out;
  double x = pose.x;
  double y = pose.y;
  double heading = pose.heading;
  CoordinateTransformer::WorldToVehicle(origin, &x, &y, &heading);
  out.x = x;
  out.y = y;
  out.heading = heading;
  out.valid = true;
  return out;
}

void FillLocalizeState(common_msgs::msg::LocalizeState* state,
                       const Pose2d& pose) {
  if (state == nullptr) return;
  state->set_x(pose.x);
  state->set_y(pose.y);
  state->set_theta(pose.heading);
}

template <typename PointT>
void TransformPoint(PointT* point, const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  transform.TransformPoint(&x, &y);
  point->set_x(x);
  point->set_y(y);
}

template <typename PointT>
void TransformVector(PointT* point, const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  transform.TransformVector(&x, &y);
  point->set_x(x);
  point->set_y(y);
}

void TransformPathPoint(common_msgs::msg::PathPoint* point,
                        const CoordinateTransformer& transform) {
  if (point == nullptr) return;
  double x = point->x();
  double y = point->y();
  double theta = point->theta();
  transform.TransformPoint(&x, &y, &theta);
  point->set_x(x);
  point->set_y(y);
  point->set_theta(theta);
  if (point->has_theta_sub()) {
    point->set_theta_sub(transform.TransformHeading(point->theta_sub()));
  }
}

void TransformTrajectoryPoint(common_msgs::msg::TrajectoryPoint* point,
                              const CoordinateTransformer& transform) {
  if (point == nullptr || !point->has_path_point()) return;
  TransformPathPoint(point->mutable_path_point(), transform);
}

void TransformObstacle(perception_em_msgs::msg::EmObstacle* obstacle,
                       const CoordinateTransformer& transform) {
  if (obstacle == nullptr) return;
  if (obstacle->has_position()) {
    double x = obstacle->position().x();
    double y = obstacle->position().y();
    double theta = obstacle->theta();
    transform.TransformPoint(&x, &y, &theta);
    obstacle->mutable_position()->set_x(x);
    obstacle->mutable_position()->set_y(y);
    obstacle->set_theta(theta);
  }
  if (obstacle->has_velocity()) {
    TransformVector(obstacle->mutable_velocity(), transform);
  }
  if (obstacle->has_acceleration()) {
    TransformVector(obstacle->mutable_acceleration(), transform);
  }
  for (int i = 0; i < obstacle->polygon_point_size(); ++i) {
    TransformPoint(obstacle->mutable_polygon_point(i), transform);
  }
}

void TransformPredictionObstacle(
    perception_em_msgs::msg::PredictionObstacle* obstacle,
    const CoordinateTransformer& transform) {
  if (obstacle == nullptr) return;
  if (obstacle->has_perception_obstacle()) {
    TransformObstacle(obstacle->mutable_perception_obstacle(), transform);
  }
  for (int i = 0; i < obstacle->prediction_trajectory_size(); ++i) {
    auto* trajectory = obstacle->mutable_prediction_trajectory(i);
    for (int j = 0; j < trajectory->trajectory_size(); ++j) {
      TransformTrajectoryPoint(trajectory->mutable_trajectory(j), transform);
    }
  }
}

bool SolveCubic(const double a[4][5], double coeff[4]) {
  double m[4][5];
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 5; ++c) m[r][c] = a[r][c];
  }
  for (int col = 0; col < 4; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row) {
      if (std::fabs(m[row][col]) > std::fabs(m[pivot][col])) pivot = row;
    }
    if (std::fabs(m[pivot][col]) < kEpsilon) return false;
    if (pivot != col) {
      for (int c = col; c < 5; ++c) std::swap(m[pivot][c], m[col][c]);
    }
    const double div = m[col][col];
    for (int c = col; c < 5; ++c) m[col][c] /= div;
    for (int row = 0; row < 4; ++row) {
      if (row == col) continue;
      const double factor = m[row][col];
      for (int c = col; c < 5; ++c) m[row][c] -= factor * m[col][c];
    }
  }
  for (int i = 0; i < 4; ++i) coeff[i] = m[i][4];
  return true;
}

bool FitCubicYOfX(const std::vector<std::pair<double, double>>& points,
                  double coeff[4]) {
  if (points.size() < 4) return false;
  double normal[4][5] = {};
  for (const auto& point : points) {
    const double x = point.first;
    const double y = point.second;
    const double basis[4] = {1.0, x, x * x, x * x * x};
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) normal[r][c] += basis[r] * basis[c];
      normal[r][4] += basis[r] * y;
    }
  }
  return SolveCubic(normal, coeff);
}

void TransformCubicCurve(perception_em_msgs::msg::CubicCurve* curve,
                         const CoordinateTransformer& transform) {
  if (curve == nullptr || curve->end() <= curve->start()) return;
  const double start = curve->start();
  const double end = curve->end();
  const double length = end - start;
  const int sample_count =
      std::max(4, std::min(80, static_cast<int>(std::ceil(length)) + 1));
  std::vector<std::pair<double, double>> samples;
  samples.reserve(sample_count);
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  for (int i = 0; i < sample_count; ++i) {
    const double ratio =
        sample_count == 1 ? 0.0 : static_cast<double>(i) / (sample_count - 1);
    double x = start + ratio * length;
    double y = curve->c0() + curve->c1() * x + curve->c2() * x * x +
               curve->c3() * x * x * x;
    transform.TransformPoint(&x, &y);
    samples.emplace_back(x, y);
    min_x = std::min(min_x, x);
    max_x = std::max(max_x, x);
  }
  double coeff[4] = {};
  if (!FitCubicYOfX(samples, coeff)) return;
  curve->set_c0(static_cast<float>(coeff[0]));
  curve->set_c1(static_cast<float>(coeff[1]));
  curve->set_c2(static_cast<float>(coeff[2]));
  curve->set_c3(static_cast<float>(coeff[3]));
  curve->set_start(static_cast<float>(min_x));
  curve->set_end(static_cast<float>(max_x));
}

void TransformEmLanes(perception_em_msgs::msg::EmLanes* lanes,
                      const Pose2d& target_pose,
                      const CoordinateTransformer& transform) {
  if (lanes == nullptr) return;
  if (lanes->has_localize_state()) {
    FillLocalizeState(lanes->mutable_localize_state(), target_pose);
  }
  for (int i = 0; i < lanes->lane_mark_size(); ++i) {
    auto* mark = lanes->mutable_lane_mark(i);
    if (mark->has_curve_vehicle_coord()) {
      TransformCubicCurve(mark->mutable_curve_vehicle_coord(), transform);
    }
    for (int j = 0; j < mark->pts_vehicle_coord_size(); ++j) {
      TransformPoint(mark->mutable_pts_vehicle_coord(j), transform);
    }
  }
  for (int i = 0; i < lanes->lane_info_size(); ++i) {
    auto* lane = lanes->mutable_lane_info(i);
    if (lane->has_curve_center()) {
      TransformCubicCurve(lane->mutable_curve_center(), transform);
    }
    for (int j = 0; j < lane->pts_center_size(); ++j) {
      TransformPoint(lane->mutable_pts_center(j), transform);
    }
    if (lane->has_mark_center()) {
      TransformPoint(lane->mutable_mark_center(), transform);
    }
    for (int j = 0; j < lane->hdmap_lane_data_size(); ++j) {
      auto* hdmap_lane = lane->mutable_hdmap_lane_data(j);
      if (hdmap_lane->has_left_linemarking()) {
        auto* left = hdmap_lane->mutable_left_linemarking();
        for (int k = 0; k < left->pts_vehicle_coord_size(); ++k) {
          TransformPoint(left->mutable_pts_vehicle_coord(k), transform);
        }
      }
      if (hdmap_lane->has_right_linemarking()) {
        auto* right = hdmap_lane->mutable_right_linemarking();
        for (int k = 0; k < right->pts_vehicle_coord_size(); ++k) {
          TransformPoint(right->mutable_pts_vehicle_coord(k), transform);
        }
      }
    }
  }
  for (int i = 0; i < lanes->left_road_boudary_size(); ++i) {
    TransformPoint(lanes->mutable_left_road_boudary(i), transform);
  }
  for (int i = 0; i < lanes->right_road_boudary_size(); ++i) {
    TransformPoint(lanes->mutable_right_road_boudary(i), transform);
  }
}

void TransformPrediction(perception_em_msgs::msg::PredictionObstacles* message,
                         const Pose2d& target_pose,
                         const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  FillLocalizeState(message->mutable_local_localize_state(), target_pose);
  FillLocalizeState(message->mutable_global_localize_state(), target_pose);
  for (int i = 0; i < message->prediction_obstacle_size(); ++i) {
    TransformPredictionObstacle(message->mutable_prediction_obstacle(i),
                                transform);
  }
}

void TransformLeadVehicles(
    perception_em_msgs::msg::PredictionLeadVehicles* message,
    const Pose2d& target_pose, const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  FillLocalizeState(message->mutable_local_localize_state(), target_pose);
  FillLocalizeState(message->mutable_global_localize_state(), target_pose);
  for (int i = 0; i < message->prediction_lead_vehicle_size(); ++i) {
    auto* lead = message->mutable_prediction_lead_vehicle(i);
    if (lead->has_prediction_obstacle()) {
      TransformPredictionObstacle(lead->mutable_prediction_obstacle(),
                                  transform);
      const auto& obstacle = lead->prediction_obstacle().perception_obstacle();
      if (obstacle.has_position()) {
        FillLocalizeState(lead->mutable_local_localize_state(),
                          {obstacle.position().x(), obstacle.position().y(),
                           obstacle.theta(), true});
      }
      if (lead->prediction_obstacle().prediction_trajectory_size() > 0) {
        const auto& trajectory =
            lead->prediction_obstacle().prediction_trajectory(0);
        if (trajectory.trajectory_size() > 0 &&
            trajectory.trajectory(0).has_path_point()) {
          const auto& point = trajectory.trajectory(0).path_point();
          FillLocalizeState(lead->mutable_global_localize_state(),
                            {point.x(), point.y(), point.theta(), true});
        }
      }
    }
  }
}

void TransformOccObstacles(perception_em_msgs::msg::OccObstacles* message,
                           const Pose2d& target_pose,
                           const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  FillLocalizeState(message->mutable_localize_state(), target_pose);
  for (int i = 0; i < message->occ_obstacles_size(); ++i) {
    auto* obstacle = message->mutable_occ_obstacles(i);
    for (int j = 0; j < obstacle->occ_points_size(); ++j) {
      TransformPoint(obstacle->mutable_occ_points(j), transform);
    }
    if (obstacle->has_velocity()) {
      TransformVector(obstacle->mutable_velocity(), transform);
    }
    if (obstacle->has_acceleration()) {
      TransformVector(obstacle->mutable_acceleration(), transform);
    }
  }
}

void TransformPlanning(planning_msgs::msg::Planning* message,
                       const Pose2d& target_pose,
                       const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  FillLocalizeState(message->mutable_localize_state(), target_pose);
  for (int i = 0; i < message->trajectory_point_size(); ++i) {
    TransformTrajectoryPoint(message->mutable_trajectory_point(i), transform);
  }
  for (int i = 0; i < message->path_point_size(); ++i) {
    TransformPathPoint(message->mutable_path_point(i), transform);
  }
}

void TransformReferenceLines(planning_msgs::msg::ReferenceLines* message,
                             const CoordinateTransformer& transform) {
  if (message == nullptr) return;
  for (int i = 0; i < message->reference_lines_size(); ++i) {
    auto* reference_line = message->mutable_reference_lines(i);
    for (int j = 0; j < reference_line->reference_points_size(); ++j) {
      TransformPoint(reference_line->mutable_reference_points(j), transform);
    }
    for (int j = 0; j < reference_line->overlape_points_size(); ++j) {
      TransformPoint(reference_line->mutable_overlape_points(j), transform);
    }
    if (reference_line->has_turn_point()) {
      TransformPoint(reference_line->mutable_turn_point(), transform);
    }
    if (reference_line->has_turn_theta()) {
      reference_line->set_turn_theta(
          transform.TransformHeading(reference_line->turn_theta()));
    }
  }
}

}  // namespace

class CoordinateNormalizerComponent
    : public apollo::os::computing::Component<> {
 public:
  ~CoordinateNormalizerComponent() override {
    routing_heartbeat_stop_.store(true);
    if (routing_heartbeat_thread_.joinable()) {
      routing_heartbeat_thread_.join();
    }
  }

  bool Init(const std::string&) {
    const char* mode_env = std::getenv("SAFETY_CLOSE_MODE");
    const std::string mode =
        mode_env != nullptr && mode_env[0] != '\0' ? mode_env : "hybrid";
    const bool full_mode = mode == "full";
    hybrid_mode_ = !full_mode;

    source_loc_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            "/safety_replay/localization/output", [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              replay_world_pose_ = BuildPose(*msg);
              if (!sim_origin_pose_.valid && replay_world_pose_.valid) {
                sim_origin_pose_ = replay_world_pose_;
                AINFO << "Safety close SimWorld origin set x="
                      << sim_origin_pose_.x << " y=" << sim_origin_pose_.y
                      << " heading=" << sim_origin_pose_.heading;
              }
            });
    target_loc_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            "/localization/output", [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              closed_world_pose_ = BuildPose(*msg);
            });

    AddTransformIo<perception_em_msgs::msg::PredictionObstacles>(
        "/safety_replay/perception/em/prediction", "/perception/em/prediction",
        [](auto* msg, const Pose2d& target,
           const CoordinateTransformer& transform) {
          TransformPrediction(msg, target, transform);
        });
    AddTransformIo<perception_em_msgs::msg::PredictionLeadVehicles>(
        "/safety_replay/perception/em/predictionleadervehicle",
        "/perception/em/predictionleadervehicle",
        [](auto* msg, const Pose2d& target,
           const CoordinateTransformer& transform) {
          TransformLeadVehicles(msg, target, transform);
        });
    AddTransformIo<perception_em_msgs::msg::EmLanes>(
        "/safety_replay/perception/em/lanes", "/perception/em/lanes",
        [](auto* msg, const Pose2d& target,
           const CoordinateTransformer& transform) {
          TransformEmLanes(msg, target, transform);
        });
    AddTransformIo<perception_em_msgs::msg::OccObstacles>(
        "/safety_replay/perception/em/occ_polygons",
        "/perception/em/occ_polygons",
        [](auto* msg, const Pose2d& target,
           const CoordinateTransformer& transform) {
          TransformOccObstacles(msg, target, transform);
        });
    // These inputs have stable world/discrete semantics.  They are isolated
    // in the ebag, then this gateway becomes their only standard-topic source.
    AddRoutingIo();
    AddTrafficLightIo();
    AddPassthroughIo<perception_nn_msgs::msg::TollAccess>(
        "/safety_replay/perception/nn/tan", "/perception/nn/tan");
    AddPassthroughIo<geometry_msgs::msg::PoseStamped>(
        "/safety_replay/pnc/panel_cmd", "/pnc/panel_cmd");
    AddPassthroughIo<platoon_control_msgs::msg::PlatoonState>(
        "/safety_replay/psc/state_output", "/psc/state_output");
    AddPassthroughIo<localization_msgs::msg::LocalizeOutput>(
        "/safety_replay/v2v/localization/output", "/v2v/localization/output");
    AddPassthroughIo<chassis_msgs::msg::ChassisInfo>(
        "/safety_replay/v2v/data_interface/chassis/chassis_info",
        "/v2v/data_interface/chassis/chassis_info");
    AddPassthroughIo<chassis_msgs::msg::VehicleBodyInfo>(
        "/safety_replay/v2v/data_interface/chassis/vehicle_body",
        "/v2v/data_interface/chassis/vehicle_body");
    AddPassthroughIo<perception_em_msgs::msg::TrailerDetection>(
        "/safety_replay/v2v/perception/em/inner/lidar_trailer_detection",
        "/v2v/perception/em/inner/lidar_trailer_detection");
    if (hybrid_mode_) {
      InitHybridPncIo();
      reset_sub_ =
          _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
              kDynamicModelResetTopic,
              [this](const auto&) { OnClosedLoopReset(); });
      AddTransformIo<planning_msgs::msg::Planning>(
          "/safety_replay/pnc/planning",
          deepway::pnc::SafetyClosePncTopic("/pnc/planning"),
          [](auto* msg, const Pose2d& target,
             const CoordinateTransformer& transform) {
            TransformPlanning(msg, target, transform);
          },
          true, [this](const auto& message) {
            return pnc_handoff_->OnReplay(message);
          });
      AddTransformIo<planning_msgs::msg::ReferenceLines>(
          "/safety_replay/pnc/ref_lines",
          deepway::pnc::SafetyClosePncTopic("/pnc/ref_lines"),
          [](auto* msg, const Pose2d&,
             const CoordinateTransformer& transform) {
            TransformReferenceLines(msg, transform);
          },
          true, [this](const auto& message) {
            return pnc_handoff_->OnReplay(message);
          });
      AddPassthroughIo<control_msgs::msg::Control>(
          "/safety_replay/pnc/control",
          deepway::pnc::SafetyClosePncTopic("/pnc/control"),
          [this](const auto& message) {
            return pnc_handoff_->OnReplay(message);
          });
      StartRoutingHeartbeat();
    }
    AINFO << "Coordinate normalizer mode=" << mode
          << " initialized with explicit "
          << "ReplayEgo -> SimWorld -> ClosedEgo transforms";
    return true;
  }

 private:
  template <typename MessageT>
  void AddTransformIo(
      const std::string& input_topic, const std::string& output_topic,
      std::function<void(MessageT*, const Pose2d&,
                         const CoordinateTransformer&)> transform_fn,
      bool publish_original_on_transform_gap = false,
      std::function<bool(const std::shared_ptr<MessageT>&)> publish = {}) {
    const bool replay_pnc_input = static_cast<bool>(publish);
    if (!publish) {
      auto publisher = _node->CreatePublisher<MessageT>(output_topic);
      publishers_.push_back(publisher);
      publish = [publisher](auto message) {
        publisher->Publish(message);
        return true;
      };
    }
    auto stats = std::make_shared<RelayStats>(input_topic, output_topic, true);
    auto subscriber = _node->CreateSubscriber<MessageT>(
        input_topic, [this, publish, stats, input_topic, replay_pnc_input,
                      transform_fn,
                      publish_original_on_transform_gap](
                         const std::shared_ptr<MessageT>& input) {
          stats->OnInput();
          if (replay_pnc_input && !pnc_handoff_->ReplayActive()) return;
          Pose2d replay_pose;
          Pose2d closed_pose;
          Pose2d closed_world_pose;
          if (!GetPosePair(&replay_pose, &closed_pose, &closed_world_pose)) {
            stats->OnPoseNotReadyDrop();
            if (publish_original_on_transform_gap) {
              auto fallback_output = std::make_shared<MessageT>(*input);
              if (publish(fallback_output)) stats->OnOutput();
            }
            return;
          }
          auto output = std::make_shared<MessageT>(*input);
          try {
            CoordinateTransformer transform(replay_pose, closed_pose);
            transform_fn(output.get(), closed_world_pose, transform);
          } catch (const std::exception& error) {
            stats->OnTransformFailure();
            AERROR << "close relay transform failed input=" << input_topic
                       << " error=" << error.what();
            if (publish_original_on_transform_gap) {
              auto fallback_output = std::make_shared<MessageT>(*input);
              if (publish(fallback_output)) stats->OnOutput();
            }
            return;
          }
          if (publish(output)) stats->OnOutput();
        });
    subscribers_.push_back(subscriber);
    relay_stats_.push_back(stats);
  }

  void AddTrafficLightIo() {
    const std::string input_topic = "/safety_replay/perception/nn/tlr";
    const std::string output_topic = "/perception/nn/tlr";
    auto publisher = _node->CreatePublisher<perception_nn_msgs::msg::Objects>(output_topic);
    auto stats = std::make_shared<RelayStats>(input_topic, output_topic, true);
    publishers_.push_back(publisher);
    auto subscriber = _node->CreateSubscriber<perception_nn_msgs::msg::Objects>(
        input_topic, [this, publisher, stats](const auto& input) {
          stats->OnInput();
          Pose2d replay_pose;
          Pose2d closed_pose;
          Pose2d closed_world_pose;
          if (!GetPosePair(&replay_pose, &closed_pose, &closed_world_pose)) {
            stats->OnPoseNotReadyDrop();
            return;
          }
          auto output = std::make_shared<perception_nn_msgs::msg::Objects>(*input);
          if (!CoordinateTransformer(replay_pose, closed_pose)
                   .TransformTrafficLights(output.get())) {
            stats->OnTransformFailure();
            return;
          }
          publisher->Publish(output);
          stats->OnOutput();
        });
    subscribers_.push_back(subscriber);
    relay_stats_.push_back(stats);
  }

  void AddRoutingIo() {
    const std::string input_topic = "/safety_replay/map/routing";
    const std::string output_topic = "/map/routing";
    routing_pub_ =
        _node->CreatePublisher<routing_msgs::msg::RoutingInfo>(output_topic);
    auto stats = std::make_shared<RelayStats>(input_topic, output_topic, false);
    publishers_.push_back(routing_pub_);
    auto subscriber = _node->CreateSubscriber<routing_msgs::msg::RoutingInfo>(
        input_topic, [this, stats](const auto& input) {
          stats->OnInput();
          auto output = std::make_shared<routing_msgs::msg::RoutingInfo>(*input);
          {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_routing_ = *output;
            has_latest_routing_ = true;
          }
          routing_pub_->Publish(output);
          stats->OnOutput();
        });
    subscribers_.push_back(subscriber);
    relay_stats_.push_back(stats);
  }

  bool GetPosePair(Pose2d* replay_pose, Pose2d* closed_pose,
                   Pose2d* closed_world_pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!sim_origin_pose_.valid || !replay_world_pose_.valid ||
        !closed_world_pose_.valid) {
      return false;
    }
    *replay_pose = ToSimWorldPose(sim_origin_pose_, replay_world_pose_);
    *closed_pose = ToSimWorldPose(sim_origin_pose_, closed_world_pose_);
    *closed_world_pose = closed_world_pose_;
    return replay_pose->valid && closed_pose->valid;
  }

  template <typename MessageT>
  void AddPassthroughIo(const std::string& input_topic,
                        const std::string& output_topic,
                        std::function<bool(const std::shared_ptr<MessageT>&)>
                            publish = {}) {
    const bool replay_pnc_input = static_cast<bool>(publish);
    if (!publish) {
      auto publisher = _node->CreatePublisher<MessageT>(output_topic);
      publishers_.push_back(publisher);
      publish = [publisher](auto message) {
        publisher->Publish(message);
        return true;
      };
    }
    auto stats = std::make_shared<RelayStats>(input_topic, output_topic, false);
    auto subscriber = _node->CreateSubscriber<MessageT>(
        input_topic, [this, publish, stats, replay_pnc_input](
                         const std::shared_ptr<MessageT>& input) {
          stats->OnInput();
          if (replay_pnc_input && !pnc_handoff_->ReplayActive()) return;
          auto output = std::make_shared<MessageT>(*input);
          if (publish(output)) stats->OnOutput();
        });
    subscribers_.push_back(subscriber);
    relay_stats_.push_back(stats);
  }

  template <typename MessageT>
  std::shared_ptr<apollo::os::computing::Publisher<MessageT>>
  CreateSelectedPublisher(const std::string& topic) {
    auto publisher = _node->CreatePublisher<MessageT>(
        deepway::pnc::SafetyClosePncTopic(topic));
    publishers_.push_back(publisher);
    return publisher;
  }

  template <typename MessageT>
  void AddLivePncIo(const std::string& topic) {
    auto subscriber = _node->CreateSubscriber<MessageT>(
        topic, [this](const auto& message) {
          pnc_handoff_->OnLive(message, pnc::Time::NowInSeconds());
        });
    subscribers_.push_back(subscriber);
  }

  void InitHybridPncIo() {
    const auto planning = CreateSelectedPublisher<HybridPncHandoff::Planning>(
        "/pnc/planning");
    const auto references =
        CreateSelectedPublisher<HybridPncHandoff::ReferenceLines>(
            "/pnc/ref_lines");
    const auto control = CreateSelectedPublisher<HybridPncHandoff::Control>(
        "/pnc/control");
    pnc_handoff_ = std::make_unique<HybridPncHandoff>(
        [planning](auto message) { planning->Publish(message); },
        [references](auto message) { references->Publish(message); },
        [control](auto message) { control->Publish(message); },
        []() { AWARN << "Safety close hybrid handed off all PNC inputs to "
                       "warmed-up live planning/control"; });
    AddLivePncIo<HybridPncHandoff::Planning>("/pnc/planning");
    AddLivePncIo<HybridPncHandoff::ReferenceLines>("/pnc/ref_lines");
    AddLivePncIo<HybridPncHandoff::Control>("/pnc/control");
    AINFO << "Safety close hybrid PNC gateway initialized; replay selected "
             "while live planning/control warm up";
  }

  void OnClosedLoopReset() {
    const double now = pnc::Time::NowInSeconds();
    pnc_handoff_->RequestHandoff(now);
    const auto reason = pnc_handoff_->WaitingReason(now);
    if (!reason.empty()) {
      AWARN << "Safety close hybrid handoff pending: " << reason
            << "; continuing transformed replay PNC inputs";
    }
  }

  void StartRoutingHeartbeat() {
    if (routing_pub_ == nullptr) {
      AWARN << "Safety close live PNC bootstrap has no routing publisher";
      return;
    }
    auto routing_pub = routing_pub_;
    routing_heartbeat_stop_.store(false);
    routing_heartbeat_thread_ = std::thread([this, routing_pub]() {
      while (!routing_heartbeat_stop_.load()) {
        usleep(200000);
        if (routing_heartbeat_stop_.load()) {
          break;
        }
        auto output = std::make_shared<routing_msgs::msg::RoutingInfo>();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          // Warm-up starts before bag playback. Pick up routing received later
          // rather than repeatedly publishing an initial empty/stale snapshot.
          if (has_latest_routing_) *output = latest_routing_;
          output->mutable_common_header()->set_sequence_num(
              ++routing_bootstrap_sequence_);
        }
        output->mutable_common_header()->set_module_name(
            "safety_coordinate_normalizer_bootstrap");
        output->mutable_common_header()->set_timestamp_sec(
            pnc::Time::NowInSeconds());
        routing_pub->Publish(output);
      }
    });
    AINFO << "Safety close live PNC continuous routing heartbeat scheduled";
  }

  std::mutex mutex_;
  Pose2d sim_origin_pose_;
  Pose2d replay_world_pose_;
  Pose2d closed_world_pose_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> source_loc_sub_, target_loc_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<
      localization_msgs::msg::LocalizeOutput>> reset_sub_;
  std::vector<std::shared_ptr<void>> publishers_;
  std::vector<std::shared_ptr<void>> subscribers_;
  std::vector<std::shared_ptr<RelayStats>> relay_stats_;
  std::shared_ptr<apollo::os::computing::Publisher<routing_msgs::msg::RoutingInfo>> routing_pub_;
  routing_msgs::msg::RoutingInfo latest_routing_;
  bool has_latest_routing_ = false;
  uint64_t routing_bootstrap_sequence_ = 0;
  std::atomic<bool> routing_heartbeat_stop_{true};
  std::thread routing_heartbeat_thread_;
  std::unique_ptr<HybridPncHandoff> pnc_handoff_;
  bool hybrid_mode_ = true;
};

APOLLO_REGISTER_COMPONENT(CoordinateNormalizerComponent)

}  // namespace simulator
}  // namespace deepway
