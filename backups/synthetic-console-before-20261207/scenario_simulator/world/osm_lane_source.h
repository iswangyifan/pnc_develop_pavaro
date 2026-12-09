/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_OSM_LANE_SOURCE_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_OSM_LANE_SOURCE_H_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "simulator/common/hdmap_interface/hdmap_interface.h"
#include "world/lane_source.h"

namespace deepway {
namespace simulator {

// OSM 车道：读 modules/configs/simulator/hdmap/Town0*.osm，复用
// simulator/common/hdmap_interface 解析。
//
// 与程序化车道的本质差别：OSM 的车道是一段段**短片段**，靠前驱/后继衔接成路网，
// 不是三条贯通的平行长线。所以 GetContinuousLine 必须真的去拼接——沿后继向前、
// 沿前驱向后各拼一段长度预算出来，agent 与 EmLanes 才有足够长的连续参考线可跟。
// 分叉口取第一个后继（不做路径规划），成环的路网靠 visited 集合防止无限拼接。
class OsmLaneSource : public LaneSource {
 public:
  bool Init(const LaneSourceConfig& config) override;

  const std::vector<SimLane>& lanes() const override { return lanes_; }

  const SimLane* GetLane(int id) const override;

  int GetNearestLaneId(double x, double y, double theta,
                       int hint_id = -1) const override;

  std::vector<pnc::Vec2d> GetContinuousLine(
      int id, int line_choice, double forward_length) const override;

 private:
  // line_choice: 0=右边界 1=中心线 2=左边界
  static const std::vector<pnc::Vec2d>& PickLine(const SimLane& lane,
                                                 int line_choice);
  // 在候选车道里找横向最近的一条；返回 -1 表示都投影不上
  int SearchNearest(const std::vector<int>& candidates, double x, double y,
                    double theta, double* best_lateral) const;
  // hint 的邻接集合（自身 + 前后继 + 左右邻），大图上避免每帧全量扫描
  std::vector<int> NeighborsOf(int id) const;

 private:
  std::shared_ptr<HDMapInterface> hdmap_;
  std::vector<SimLane> lanes_;
  // id → lanes_ 下标
  std::map<int, size_t> index_;
  // 拼接结果缓存：路网是静态的，(id, line_choice) 只需拼一次
  mutable std::map<std::pair<int, int>, std::vector<pnc::Vec2d>> stitch_cache_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_OSM_LANE_SOURCE_H_
