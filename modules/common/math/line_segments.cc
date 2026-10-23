/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/math/line_segments.h"

#include <algorithm>
#include <limits>

#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace pnc {

LineSegments::LineSegments(const std::vector<Vec2d>& points) {
  points_ = points;
  for (std::size_t i = 0; i < (int)points.size() - 1; i++) {
    std::vector<LineSegment2d>::emplace_back(points[i], points[i + 1]);
  }
  for (auto i = 0; i < points.size(); i++) {
    if (i == 0) {
      accumulated_s_.push_back(0.0);
    } else {
      accumulated_s_.push_back(accumulated_s_.back() +
                               points[i - 1].DistanceTo(points[i]));
    }
  }
  BuildIndex();
}

void LineSegments::clear() {
  std::vector<LineSegment2d>::clear();
  points_.clear();
  accumulated_s_.clear();
  index_.clear();
  index_leaf_base_ = 0;
  indexed_size_ = 0;
}

void LineSegments::BuildIndex() {
  index_.clear();
  index_leaf_base_ = 0;
  indexed_size_ = size();
  if (empty()) {
    return;
  }
  const int num_segs = static_cast<int>(size());
  const int num_leaves = (num_segs + kIndexLeafSize - 1) / kIndexLeafSize;
  int leaf_base = 1;
  while (leaf_base < num_leaves) {
    leaf_base <<= 1;
  }
  index_leaf_base_ = leaf_base;
  const double inf = std::numeric_limits<double>::infinity();
  IndexNode empty_node;
  empty_node.min_x = empty_node.min_y = inf;
  empty_node.max_x = empty_node.max_y = -inf;
  index_.assign(2 * leaf_base, empty_node);

  for (int k = 0; k < num_leaves; ++k) {
    IndexNode& node = index_[leaf_base + k];
    node.begin = k * kIndexLeafSize;
    node.end = std::min(num_segs, node.begin + kIndexLeafSize);
    for (int i = node.begin; i < node.end; ++i) {
      for (const Vec2d* p : {&data()[i].start(), &data()[i].end()}) {
        node.min_x = std::min(node.min_x, p->x());
        node.min_y = std::min(node.min_y, p->y());
        node.max_x = std::max(node.max_x, p->x());
        node.max_y = std::max(node.max_y, p->y());
      }
    }
    node.min_x -= kIndexBoxPadding;
    node.min_y -= kIndexBoxPadding;
    node.max_x += kIndexBoxPadding;
    node.max_y += kIndexBoxPadding;
  }
  for (int i = leaf_base - 1; i >= 1; --i) {
    const IndexNode& left = index_[2 * i];
    const IndexNode& right = index_[2 * i + 1];
    IndexNode& node = index_[i];
    node.min_x = std::min(left.min_x, right.min_x);
    node.min_y = std::min(left.min_y, right.min_y);
    node.max_x = std::max(left.max_x, right.max_x);
    node.max_y = std::max(left.max_y, right.max_y);
  }
}

double LineSegments::BoxDistanceSquare(const IndexNode& node,
                                       const Vec2d& point) {
  const double dx = point.x() < node.min_x   ? node.min_x - point.x()
                    : point.x() > node.max_x ? point.x() - node.max_x
                                             : 0.0;
  const double dy = point.y() < node.min_y   ? node.min_y - point.y()
                    : point.y() > node.max_y ? point.y() - node.max_y
                                             : 0.0;
  return dx * dx + dy * dy;
}

int LineSegments::NearestSegment(const Vec2d& point,
                                 double* min_distance_sqr) const {
  double best = std::numeric_limits<double>::infinity();
  int best_index = 0;
  if (indexed_size_ != size() || index_.empty()) {
    for (int i = 0; i < size(); ++i) {
      const double distance = data()[i].DistanceSquareTo(point);
      if (distance < best) {
        best_index = i;
        best = distance;
      }
    }
    *min_distance_sqr = best;
    return best_index;
  }

  // 先进离得近的子树；下界严格大于当前最优才剪，距离相等取下标小的，
  // 和逐段扫描取第一个最小值一致。深度不超过 31，栈够用。
  int stack[64];
  int top = 0;
  stack[top++] = 1;
  while (top > 0) {
    const int id = stack[--top];
    const IndexNode& node = index_[id];
    if (node.min_x > node.max_x || BoxDistanceSquare(node, point) > best) {
      continue;
    }
    if (id >= index_leaf_base_) {
      for (int i = node.begin; i < node.end; ++i) {
        const double distance = data()[i].DistanceSquareTo(point);
        if (distance < best || (distance == best && i < best_index)) {
          best_index = i;
          best = distance;
        }
      }
      continue;
    }
    const int left = 2 * id;
    const int right = left + 1;
    if (BoxDistanceSquare(index_[left], point) <=
        BoxDistanceSquare(index_[right], point)) {
      stack[top++] = right;
      stack[top++] = left;
    } else {
      stack[top++] = left;
      stack[top++] = right;
    }
  }
  *min_distance_sqr = best;
  return best_index;
}

void LineSegments::PushBack(const LineSegment2d& line_seg) {
  if (empty()) {
    points_.push_back(line_seg.start());
    points_.push_back(line_seg.end());
    accumulated_s_.push_back(0.0);
    accumulated_s_.push_back(line_seg.length());
  } else {
    points_.push_back(line_seg.end());
    accumulated_s_.push_back(accumulated_s_.back() + line_seg.length());
  }
  std::vector<LineSegment2d>::push_back(std::move(line_seg));
}

void LineSegments::EmplaceBack(const LineSegment2d& line_seg) {
  PushBack(line_seg);
}

void LineSegments::EmplaceBack(const Vec2d& start, const Vec2d& end) {
  if (empty()) {
    points_.push_back(start);
    points_.push_back(end);
    accumulated_s_.push_back(0.0);
    accumulated_s_.push_back(start.DistanceTo(end));
  } else {
    points_.push_back(end);
    accumulated_s_.push_back(accumulated_s_.back() + start.DistanceTo(end));
  }
  std::vector<LineSegment2d>::emplace_back(start, end);
}

std::vector<double> LineSegments::GetAccumulatedS() const {
  return accumulated_s_;
}

std::vector<Vec2d> LineSegments::GetPoints() const { return points_; }

bool LineSegments::GetProjection(const Vec2d& point, double* accumulate_s,
                                 double* lateral, double* min_distance) const {
  if (empty()) {
    return false;
  }
  if (accumulate_s == nullptr || lateral == nullptr ||
      min_distance == nullptr) {
    return false;
  }

  double min_distance_sqr = 0.0;
  const int min_index = NearestSegment(point, &min_distance_sqr);
  *min_distance = std::sqrt(min_distance_sqr);
  const auto& nearest_seg = data()[min_index];
  const auto prod = nearest_seg.ProductOntoUnit(point);
  const auto proj = nearest_seg.ProjectOntoUnit(point);

  if (min_index == 0) {
    *accumulate_s = std::min(proj, nearest_seg.length());
    if (proj < 0) {
      *lateral = prod;
    } else {
      *lateral = (prod > 0.0 ? 1 : -1) * *min_distance;
    }
  } else if (min_index == static_cast<int>(size()) - 1) {
    *accumulate_s = accumulated_s_[min_index] + std::max(0.0, proj);
    if (proj > 0) {
      *lateral = prod;
    } else {
      *lateral = (prod > 0.0 ? 1 : -1) * *min_distance;
    }
  } else {
    *accumulate_s = accumulated_s_[min_index] +
                    std::max(0.0, std::min(proj, nearest_seg.length()));
    *lateral = (prod > 0.0 ? 1 : -1) * *min_distance;
  }
  return true;
}

bool LineSegments::GetProjection(const Vec2d& point, double* accumulate_s,
                                 double* lateral) const {
  double distance = 0.0;
  return GetProjection(point, accumulate_s, lateral, &distance);
}

bool LineSegments::GetProjectionWithHint(const Vec2d& point, double s_hint,
                                         double* accumulate_s, double* lateral,
                                         int search_radius) const {
  if (empty()) {
    return false;
  }
  if (accumulate_s == nullptr || lateral == nullptr) {
    return false;
  }

  // 通过二分查找找到 s_hint 对应的线段索引
  int hint_index = 0;
  if (!accumulated_s_.empty()) {
    auto it = std::lower_bound(accumulated_s_.begin(), accumulated_s_.end(), s_hint);
    if (it == accumulated_s_.end()) {
      hint_index = static_cast<int>(accumulated_s_.size()) - 2;
    } else if (it == accumulated_s_.begin()) {
      hint_index = 0;
    } else {
      hint_index = static_cast<int>(std::distance(accumulated_s_.begin(), it)) - 1;
    }
  }

  // 在局部范围内搜索
  int start_idx = std::max(0, hint_index - search_radius);
  int end_idx = std::min(static_cast<int>(size()), hint_index + search_radius + 1);

  double min_distance = std::numeric_limits<double>::infinity();
  int min_index = start_idx;

  for (int i = start_idx; i < end_idx; ++i) {
    const double distance = data()[i].DistanceSquareTo(point);
    if (distance < min_distance) {
      min_index = i;
      min_distance = distance;
    }
  }

  min_distance = std::sqrt(min_distance);
  const auto& nearest_seg = data()[min_index];
  const auto prod = nearest_seg.ProductOntoUnit(point);
  const auto proj = nearest_seg.ProjectOntoUnit(point);

  if (min_index == 0) {
    *accumulate_s = std::min(proj, nearest_seg.length());
    if (proj < 0) {
      *lateral = prod;
    } else {
      *lateral = (prod > 0.0 ? 1 : -1) * min_distance;
    }
  } else if (min_index == static_cast<int>(size()) - 1) {
    *accumulate_s = accumulated_s_[min_index] + std::max(0.0, proj);
    if (proj > 0) {
      *lateral = prod;
    } else {
      *lateral = (prod > 0.0 ? 1 : -1) * min_distance;
    }
  } else {
    *accumulate_s = accumulated_s_[min_index] +
                    std::max(0.0, std::min(proj, nearest_seg.length()));
    *lateral = (prod > 0.0 ? 1 : -1) * min_distance;
  }
  return true;
}

bool LineSegments::GetXY(double s, double* x, double* y, int* index) {
  if (size() < 1) {
    return false;
  }
  if (s <= 0) {
    *x = points_.front().x();
    *y = points_.front().y();
    if (index) {
      *index = 0;
    }
  } else if (s >= Length()) {
    *x = points_.back().x();
    *y = points_.back().y();
    if (index) {
      *index = static_cast<int>(points_.size() - 1);
    }
  } else {
    int start_index = 0;
    for (int i = 0; i < accumulated_s_.size() - 1; i++) {
      if (s >= accumulated_s_[i] && s < accumulated_s_[i + 1]) {
        start_index = i;
        break;
      }
    }
    int end_index = start_index + 1;
    double ratio = (s - accumulated_s_[start_index]) /
                   (accumulated_s_[end_index] - accumulated_s_[start_index]);
    auto v = (points_[end_index] - points_[start_index]) * ratio +
             points_[start_index];
    *x = v.x();
    *y = v.y();
    if (index) {
      *index = start_index;
    }
  }
  return true;
}

double LineSegments::Length() {
  if (empty()) {
    return 0.0;
  }
  return accumulated_s_.back();
}

}  // namespace pnc
}  // namespace deepway