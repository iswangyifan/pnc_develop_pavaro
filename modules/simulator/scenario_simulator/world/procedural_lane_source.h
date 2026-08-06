/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_PROCEDURAL_LANE_SOURCE_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_PROCEDURAL_LANE_SOURCE_H_

#include <vector>

#include "common/math/line_segments.h"
#include "world/lane_source.h"

namespace deepway {
namespace simulator {

// 程序化车道：按 RoadSegment 序列（长度 + 曲率）解析求任意道路里程处的位姿，
// Init 时一次性实例化成折线，之后几何不再变。
// 末段终点与起点重合时判定为环道，折线闭合成环，s 走到尽头绕回 0，
// 车就能一直绕圈跑——这取代了原先"跟着自车滑动窗口"的无限延伸做法。
// 未配置 segment 时用默认环道（两段 1000m 直道 + 两段 R=500m 半圆）。
class ProceduralLaneSource : public LaneSource {
 public:
  bool Init(const LaneSourceConfig& config) override;

  const std::vector<SimLane>& lanes() const override { return lanes_; }

  const SimLane* GetLane(int id) const override;

  int GetNearestLaneId(double x, double y, double theta,
                       int hint_id = -1) const override;

  std::vector<pnc::Vec2d> GetContinuousLine(
      int id, int line_choice, double forward_length) const override;

 private:
  // 一段等曲率道路的起点位姿与里程
  struct Segment {
    double start_s = 0.0;
    double length = 0.0;
    double curvature = 0.0;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
  };

  // 道路里程 s 处的位姿；环道绕回，非环道钳在两端
  void PoseAtRoadS(double s, double* x, double* y, double* theta) const;
  // 从 (x0,y0,theta0) 沿等曲率 kappa 走 length
  static void Advance(double x0, double y0, double theta0, double kappa,
                      double length, double* x, double* y, double* theta);
  // 实例化整条道路的折线与各车道
  void Build();
  // 沿法向偏移道路中心线，正值向左
  std::vector<pnc::Vec2d> OffsetLine(double lateral) const;
  // 未配置 segment 时的默认几何：三车道环道
  static std::vector<RoadSegment> DefaultOval();

 private:
  std::vector<Segment> segments_;
  double total_length_ = 0.0;
  double point_interval_ = 1.0;
  bool is_loop_ = false;

  int lane_num_ = 3;
  double lane_width_ = 3.75;
  double max_speed_limit_ = 22.2;
  double min_speed_limit_ = 0.0;

  std::vector<pnc::Vec2d> road_center_;
  std::vector<double> road_heading_;
  std::vector<SimLane> lanes_;
  // 各车道中心线的 LineSegments，只在 Init 时构造。
  // mutable：LineSegments::GetXY/Length 非 const，而查询接口是 const 的。
  mutable std::vector<pnc::LineSegments> lane_segments_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_PROCEDURAL_LANE_SOURCE_H_
