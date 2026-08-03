/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/procedural_lane_source.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/logger.h"
#include "common/math/line_segments.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace simulator {

namespace {
constexpr double kMinPointInterval = 0.2;
// 曲率小于该值按直线处理，避免 1/kappa 溢出
constexpr double kStraightCurvature = 1e-9;
// 末段终点回到起点多近算闭合成环
constexpr double kLoopClosureTol = 1.0;      // m
constexpr double kLoopHeadingTol = 0.02;     // rad
// 默认环道：直道长度与圆弧半径
constexpr double kOvalStraight = 1000.0;
constexpr double kOvalRadius = 500.0;
}  // namespace

std::vector<RoadSegment> ProceduralLaneSource::DefaultOval() {
  // 跑道形环线：直道 → 左半圆 → 直道 → 左半圆，正好首尾相接。
  // 半圆长 πR，曲率 1/R，两个半圆共转 2π，回到起点同朝向。
  std::vector<RoadSegment> segments;
  for (int i = 0; i < 2; ++i) {
    RoadSegment straight;
    straight.set_length(kOvalStraight);
    straight.set_curvature(0.0);
    segments.push_back(straight);

    RoadSegment arc;
    arc.set_length(M_PI * kOvalRadius);
    arc.set_curvature(1.0 / kOvalRadius);
    segments.push_back(arc);
  }
  return segments;
}

bool ProceduralLaneSource::Init(const LaneSourceConfig& config) {
  point_interval_ = std::max(kMinPointInterval, config.point_interval());
  lane_num_ = std::max(1, config.lane_num());
  lane_width_ = config.lane_width();
  max_speed_limit_ = config.max_speed_limit();
  min_speed_limit_ = config.min_speed_limit();

  std::vector<RoadSegment> raw(config.segment().begin(), config.segment().end());
  if (raw.empty()) {
    raw = DefaultOval();
  }

  // 预先算好各段起点位姿，之后求任意里程处的位姿就是 O(段数)
  segments_.clear();
  double s = 0.0;
  double x = config.origin_x();
  double y = config.origin_y();
  double theta = config.origin_heading();
  for (const auto& item : raw) {
    Segment seg;
    seg.start_s = s;
    seg.length = std::max(0.0, item.length());
    seg.curvature = item.curvature();
    seg.x = x;
    seg.y = y;
    seg.theta = theta;
    segments_.push_back(seg);
    Advance(x, y, theta, seg.curvature, seg.length, &x, &y, &theta);
    s += seg.length;
  }
  total_length_ = s;
  if (total_length_ < 2.0 * point_interval_) {
    AERROR << "procedural lane source: road too short, " << total_length_;
    return false;
  }

  // 末段终点(x, y, theta) 回到起点即为环道
  const auto& first = segments_.front();
  is_loop_ = std::hypot(x - first.x, y - first.y) < kLoopClosureTol &&
             std::fabs(pnc::NormalizeAngle(theta - first.theta)) <
                 kLoopHeadingTol;

  Build();
  if (road_center_.size() < 2) {
    AERROR << "procedural lane source: road polyline too short";
    return false;
  }

  AINFO << "procedural lane source inited: " << lane_num_ << " lanes, width "
        << lane_width_ << " m, " << (is_loop_ ? "loop" : "open") << " road "
        << total_length_ << " m, " << road_center_.size() << " points/line, "
        << "interval " << point_interval_ << " m";
  return true;
}

void ProceduralLaneSource::Advance(double x0, double y0, double theta0,
                                   double kappa, double length, double* x,
                                   double* y, double* theta) {
  if (std::fabs(kappa) < kStraightCurvature) {
    *x = x0 + length * std::cos(theta0);
    *y = y0 + length * std::sin(theta0);
    *theta = theta0;
    return;
  }
  const double theta1 = theta0 + kappa * length;
  *x = x0 + (std::sin(theta1) - std::sin(theta0)) / kappa;
  *y = y0 - (std::cos(theta1) - std::cos(theta0)) / kappa;
  *theta = theta1;
}

void ProceduralLaneSource::PoseAtRoadS(double s, double* x, double* y,
                                       double* theta) const {
  if (segments_.empty()) {
    *x = *y = *theta = 0.0;
    return;
  }
  s = is_loop_ ? WrapS(s, total_length_)
               : std::max(0.0, std::min(s, total_length_));

  for (auto it = segments_.rbegin(); it != segments_.rend(); ++it) {
    if (s >= it->start_s) {
      Advance(it->x, it->y, it->theta, it->curvature, s - it->start_s, x, y,
              theta);
      *theta = pnc::NormalizeAngle(*theta);
      return;
    }
  }
  *x = segments_.front().x;
  *y = segments_.front().y;
  *theta = segments_.front().theta;
}

void ProceduralLaneSource::Build() {
  const int count =
      static_cast<int>(std::floor(total_length_ / point_interval_)) + 1;

  road_center_.clear();
  road_heading_.clear();
  road_center_.reserve(count + 1);
  road_heading_.reserve(count + 1);
  for (int i = 0; i < count; ++i) {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    PoseAtRoadS(i * point_interval_, &x, &y, &theta);
    road_center_.emplace_back(x, y);
    road_heading_.push_back(theta);
  }
  // 收尾点：环道直接复用起点，保证每条车道线都精确闭合成环
  if (is_loop_) {
    road_center_.push_back(road_center_.front());
    road_heading_.push_back(road_heading_.front());
  } else {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    PoseAtRoadS(total_length_, &x, &y, &theta);
    road_center_.emplace_back(x, y);
    road_heading_.push_back(theta);
  }

  lanes_.clear();
  lanes_.reserve(lane_num_);
  for (int i = 0; i < lane_num_; ++i) {
    // i=0 为最右车道；正向偏移朝左
    const double center_offset =
        (static_cast<double>(i) + 0.5 - 0.5 * lane_num_) * lane_width_;

    SimLane lane;
    lane.id = i + 1;
    lane.lane_order = i + 1;
    lane.right_id = (i == 0) ? -1 : i;
    lane.left_id = (i == lane_num_ - 1) ? -1 : i + 2;
    lane.width = lane_width_;
    lane.max_speed_limit = max_speed_limit_;
    lane.min_speed_limit = min_speed_limit_;
    lane.is_loop = is_loop_;
    lane.center_line = OffsetLine(center_offset);
    lane.left_boundary = OffsetLine(center_offset + 0.5 * lane_width_);
    lane.right_boundary = OffsetLine(center_offset - 0.5 * lane_width_);
    lane.length = total_length_;
    lanes_.push_back(std::move(lane));
  }

  lane_segments_.clear();
  lane_segments_.reserve(lanes_.size());
  for (const auto& lane : lanes_) {
    lane_segments_.emplace_back(lane.center_line);
  }
}

std::vector<pnc::Vec2d> ProceduralLaneSource::OffsetLine(double lateral) const {
  std::vector<pnc::Vec2d> line;
  line.reserve(road_center_.size());
  for (size_t i = 0; i < road_center_.size(); ++i) {
    const double theta = road_heading_[i];
    line.emplace_back(road_center_[i].x() - lateral * std::sin(theta),
                      road_center_[i].y() + lateral * std::cos(theta));
  }
  return line;
}

const SimLane* ProceduralLaneSource::GetLane(int id) const {
  for (const auto& lane : lanes_) {
    if (lane.id == id) {
      return &lane;
    }
  }
  return nullptr;
}

int ProceduralLaneSource::GetNearestLaneId(double x, double y, double theta,
                                           int hint_id) const {
  (void)hint_id;
  int best_id = -1;
  double best_lateral = std::numeric_limits<double>::max();
  for (size_t i = 0; i < lanes_.size() && i < lane_segments_.size(); ++i) {
    double s = 0.0;
    double l = 0.0;
    if (!lane_segments_[i].GetProjection({x, y}, &s, &l)) {
      continue;
    }
    // 反向行驶的车道不参与匹配
    double px = 0.0;
    double py = 0.0;
    int index = 0;
    lane_segments_[i].GetXY(s, &px, &py, &index);
    if (index >= 0 && index < static_cast<int>(road_heading_.size())) {
      const double diff =
          std::fabs(pnc::NormalizeAngle(theta - road_heading_[index]));
      if (diff > M_PI_2) {
        continue;
      }
    }
    if (std::fabs(l) < best_lateral) {
      best_lateral = std::fabs(l);
      best_id = lanes_[i].id;
    }
  }
  return best_id;
}

std::vector<pnc::Vec2d> ProceduralLaneSource::GetContinuousLine(
    int id, int line_choice, double forward_length) const {
  (void)forward_length;
  const SimLane* lane = GetLane(id);
  if (lane == nullptr) {
    return {};
  }
  switch (line_choice) {
    case 0:
      return lane->right_boundary;
    case 2:
      return lane->left_boundary;
    case 1:
    default:
      return lane->center_line;
  }
}

}  // namespace simulator
}  // namespace deepway
