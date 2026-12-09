/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/osm_lane_source.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include "common/logger.h"
#include "common/math/line_segments.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace simulator {

namespace {
// 拼接长度预算：向前要够 EmLanes 的 forward 视距 + 障碍物 8s 预测，
// 向后留一点给自车身后的车道线
constexpr double kStitchForward = 400.0;
constexpr double kStitchBackward = 100.0;
// hint 邻接搜索的接受门槛：横向偏差在一个车道宽以内就认，否则退化为全量扫描
constexpr double kAcceptLateralRatio = 1.0;

double PolylineLength(const std::vector<pnc::Vec2d>& line) {
  double sum = 0.0;
  for (size_t i = 1; i < line.size(); ++i) {
    sum += line[i].DistanceTo(line[i - 1]);
  }
  return sum;
}
}  // namespace

bool OsmLaneSource::Init(const LaneSourceConfig& config) {
  if (config.osm_file().empty()) {
    AERROR << "osm lane source: osm_file not configured";
    return false;
  }

  hdmap_ = std::make_shared<HDMapInterface>();
  if (!hdmap_->InitHDMap(config.osm_file().c_str())) {
    AERROR << "osm lane source: load failed, " << config.osm_file();
    return false;
  }
  const auto map = hdmap_->GetHDMap();
  if (map == nullptr || map->hdmap_lanes.empty()) {
    AERROR << "osm lane source: empty map, " << config.osm_file();
    return false;
  }

  lanes_.clear();
  lanes_.reserve(map->hdmap_lanes.size());
  for (const auto& src : map->hdmap_lanes) {
    if (src.center_line.size() < 2) {
      continue;
    }
    SimLane lane;
    lane.id = src.id;
    lane.left_id = src.left_id;
    lane.right_id = src.right_id;
    lane.center_line = src.center_line;
    lane.left_boundary = src.left_boundary;
    lane.right_boundary = src.right_boundary;
    lane.successor_ids = src.successor_ids;
    lane.predecessor_ids = src.predecessor_ids;
    // HDMap 用 unordered_map 推导拓扑，后继插入顺序不稳定；排序后
    // GetContinuousLine 的“第一个后继”才是可复现的路线选择。
    std::sort(lane.successor_ids.begin(), lane.successor_ids.end());
    std::sort(lane.predecessor_ids.begin(), lane.predecessor_ids.end());
    lane.length = src.length > 0.0 ? src.length : PolylineLength(src.center_line);
    // 中心线是左右边界的逐点中点，所以宽度直接量同下标的两点距离
    const size_t n = std::min(src.left_boundary.size(), src.right_boundary.size());
    if (n > 0) {
      double sum = 0.0;
      for (size_t i = 0; i < n; ++i) {
        sum += src.left_boundary[i].DistanceTo(src.right_boundary[i]);
      }
      lane.width = sum / static_cast<double>(n);
    }
    lane.max_speed_limit = config.max_speed_limit();
    lane.min_speed_limit = config.min_speed_limit();
    // OSM 车道是有始有终的片段，不是环；跑到尽头靠 GetContinuousLine 接后继
    lane.is_loop = false;
    lanes_.push_back(std::move(lane));
  }
  if (lanes_.empty()) {
    AERROR << "osm lane source: no usable lane in " << config.osm_file();
    return false;
  }

  index_.clear();
  for (size_t i = 0; i < lanes_.size(); ++i) {
    index_[lanes_[i].id] = i;
  }

  // lane_order：一路向右数到最右车道，1 = 最右（与 pnc::LaneOrder 一致）
  for (auto& lane : lanes_) {
    int order = 1;
    int cur = lane.right_id;
    std::set<int> seen{lane.id};
    while (cur > 0 && seen.insert(cur).second) {
      ++order;
      auto it = index_.find(cur);
      if (it == index_.end()) {
        break;
      }
      cur = lanes_[it->second].right_id;
    }
    lane.lane_order = order;
  }

  double total = 0.0;
  for (const auto& lane : lanes_) {
    total += lane.length;
  }
  AINFO << "osm lane source inited: " << config.osm_file() << ", "
        << lanes_.size() << " lanes, total " << total << " m";
  return true;
}

const SimLane* OsmLaneSource::GetLane(int id) const {
  auto it = index_.find(id);
  return it == index_.end() ? nullptr : &lanes_[it->second];
}

const std::vector<pnc::Vec2d>& OsmLaneSource::PickLine(const SimLane& lane,
                                                       int line_choice) {
  switch (line_choice) {
    case 0:
      return lane.right_boundary;
    case 2:
      return lane.left_boundary;
    case 1:
    default:
      return lane.center_line;
  }
}

std::vector<int> OsmLaneSource::NeighborsOf(int id) const {
  std::vector<int> out{id};
  const SimLane* lane = GetLane(id);
  if (lane == nullptr) {
    return out;
  }
  out.insert(out.end(), lane->successor_ids.begin(), lane->successor_ids.end());
  out.insert(out.end(), lane->predecessor_ids.begin(),
             lane->predecessor_ids.end());
  if (lane->left_id > 0) out.push_back(lane->left_id);
  if (lane->right_id > 0) out.push_back(lane->right_id);
  return out;
}

int OsmLaneSource::SearchNearest(const std::vector<int>& candidates, double x,
                                 double y, double theta,
                                 double* best_lateral) const {
  int best_id = -1;
  double best_distance = std::numeric_limits<double>::max();
  *best_lateral = std::numeric_limits<double>::max();
  for (int id : candidates) {
    const SimLane* lane = GetLane(id);
    if (lane == nullptr || lane->center_line.size() < 2) {
      continue;
    }
    pnc::LineSegments segs(lane->center_line);
    double s = 0.0;
    double l = 0.0;
    double distance = 0.0;
    if (!segs.GetProjection({x, y}, &s, &l, &distance)) {
      continue;
    }
    // 反向车道不参与匹配：OSM 里对向车道就在旁边，不判朝向会选错
    double px = 0.0;
    double py = 0.0;
    int index = 0;
    segs.GetXY(s, &px, &py, &index);
    const int last = static_cast<int>(lane->center_line.size()) - 1;
    const int i0 = std::max(0, std::min(index, last));
    const int i1 = std::min(i0 + 1, last);
    if (i1 != i0) {
      const double heading =
          (lane->center_line[i1] - lane->center_line[i0]).Angle();
      if (std::fabs(pnc::NormalizeAngle(theta - heading)) > M_PI_2) {
        continue;
      }
    }
    // 多段共线车道在端点外的横向投影可能相同，必须按真实距离选车道；
    // 否则在 1100 上生成的目标会错误吸附到数百米外的 4100。
    if (distance < best_distance) {
      best_distance = distance;
      *best_lateral = std::fabs(l);
      best_id = lane->id;
    }
  }
  return best_id;
}

int OsmLaneSource::GetNearestLaneId(double x, double y, double theta,
                                    int hint_id) const {
  // 先在 hint 的邻接里找：Town04 有上千条车道，每帧全量扫描太贵
  if (hint_id > 0 && index_.count(hint_id) > 0) {
    double lateral = 0.0;
    const int id = SearchNearest(NeighborsOf(hint_id), x, y, theta, &lateral);
    if (id > 0) {
      const SimLane* lane = GetLane(id);
      if (lane != nullptr && lateral <= kAcceptLateralRatio * lane->width) {
        return id;
      }
    }
  }

  std::vector<int> all;
  all.reserve(lanes_.size());
  for (const auto& lane : lanes_) {
    all.push_back(lane.id);
  }
  double lateral = 0.0;
  return SearchNearest(all, x, y, theta, &lateral);
}

std::vector<pnc::Vec2d> OsmLaneSource::GetContinuousLine(
    int id, int line_choice, double forward_length) const {
  // 忽略 forward_length，一律按 kStitchForward 拼：结果是按 (车道, 线型) 缓存的，
  // 若按各调用方传的预算拼，先调用者就决定了长度，后来者会拿到过短的线
  // （EmLanes 传视距 150m，AgentManager 传 0 期望默认 400m）。
  (void)forward_length;
  const double forward = kStitchForward;
  const auto key = std::make_pair(id, line_choice);
  auto cached = stitch_cache_.find(key);
  if (cached != stitch_cache_.end()) {
    return cached->second;
  }

  const SimLane* self = GetLane(id);
  if (self == nullptr) {
    return {};
  }

  // 向后拼前驱：倒着走，每次取第一个前驱，成环时靠 visited 停下
  std::vector<const SimLane*> chain;
  {
    std::set<int> visited{id};
    double budget = kStitchBackward;
    const SimLane* cur = self;
    std::vector<const SimLane*> back;
    while (budget > 0.0 && !cur->predecessor_ids.empty()) {
      const SimLane* prev = nullptr;
      for (int pid : cur->predecessor_ids) {
        if (visited.count(pid) == 0) {
          prev = GetLane(pid);
          if (prev != nullptr) {
            visited.insert(pid);
            break;
          }
        }
      }
      if (prev == nullptr) {
        break;
      }
      back.push_back(prev);
      budget -= prev->length;
      cur = prev;
    }
    chain.assign(back.rbegin(), back.rend());
  }
  chain.push_back(self);

  // 向前拼后继：分叉口取第一个后继，不做路径规划
  {
    std::set<int> visited;
    for (const auto* lane : chain) {
      visited.insert(lane->id);
    }
    double budget = forward;
    const SimLane* cur = self;
    while (budget > 0.0 && !cur->successor_ids.empty()) {
      const SimLane* next = nullptr;
      for (int sid : cur->successor_ids) {
        if (visited.count(sid) == 0) {
          next = GetLane(sid);
          if (next != nullptr) {
            visited.insert(sid);
            break;
          }
        }
      }
      if (next == nullptr) {
        break;
      }
      chain.push_back(next);
      budget -= next->length;
      cur = next;
    }
  }

  std::vector<pnc::Vec2d> out;
  for (const auto* lane : chain) {
    const auto& line = PickLine(*lane, line_choice);
    for (const auto& p : line) {
      // 相邻片段的端点是重合的，去掉重复点，否则 LineSegments 里会出现零长段
      if (!out.empty() && out.back().DistanceTo(p) < 1e-3) {
        continue;
      }
      out.push_back(p);
    }
  }

  stitch_cache_[key] = out;
  return out;
}

}  // namespace simulator
}  // namespace deepway
