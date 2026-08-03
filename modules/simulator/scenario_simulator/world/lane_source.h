/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_LANE_SOURCE_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_LANE_SOURCE_H_

#include <cmath>
#include <memory>
#include <vector>

#include "common/math/vec2d.h"
#include "sim_scenario.pb.h"

namespace deepway {
namespace simulator {

// 仿真车道：局部(local)坐标下的中心线与左右边界，附带邻接关系
struct SimLane {
  int id = -1;
  int left_id = -1;   // 左邻车道，无则 <=0
  int right_id = -1;  // 右邻车道，无则 <=0
  // lane_order：1 = 最右车道，向左递增（与 pnc::LaneOrder 一致）
  int lane_order = 1;
  double width = 3.75;
  double max_speed_limit = 22.2;  // m/s
  double min_speed_limit = 0.0;
  double length = 0.0;
  // 环道：折线首尾重合，s 走到尽头绕回 0，车可以一直跑
  bool is_loop = false;
  std::vector<pnc::Vec2d> center_line;
  std::vector<pnc::Vec2d> left_boundary;
  std::vector<pnc::Vec2d> right_boundary;
  std::vector<int> successor_ids;
  std::vector<int> predecessor_ids;
};

// 车道来源抽象：程序化生成 / OSM 地图，供 EmLanes 发布与障碍物沿车道行驶使用
class LaneSource {
 public:
  virtual ~LaneSource() = default;

  virtual bool Init(const LaneSourceConfig& config) = 0;

  virtual const std::vector<SimLane>& lanes() const = 0;

  // 找不到返回 nullptr
  virtual const SimLane* GetLane(int id) const = 0;

  // hint_id 为上一帧结果，用于加速与消歧；找不到返回 -1
  virtual int GetNearestLaneId(double x, double y, double theta,
                               int hint_id = -1) const = 0;

  // 拼接 id 车道的前驱 + 自身 + 后继中心线/边界，得到一条足够长的连续线
  // line_choice: 0=右边界 1=中心线 2=左边界
  virtual std::vector<pnc::Vec2d> GetContinuousLine(
      int id, int line_choice, double forward_length) const = 0;
};

// 把 s 折算到 [0, length)，环道上绕圈用
inline double WrapS(double s, double length) {
  if (length <= 0.0) {
    return 0.0;
  }
  const double r = std::fmod(s, length);
  return r < 0.0 ? r + length : r;
}

std::unique_ptr<LaneSource> CreateLaneSource(const LaneSourceConfig& config);

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_LANE_SOURCE_H_
