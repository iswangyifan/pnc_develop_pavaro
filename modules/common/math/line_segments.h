/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_LINE_SEGMENTS_H_
#define COMMON_MATH_LINE_SEGMENTS_H_

#include <vector>

#include "common/math/line_segment2d.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace pnc {

class LineSegments : public std::vector<LineSegment2d> {
 public:
  // reference to apollo/modules/map/pnc_map/path.h
  // Path::GetProjection
  LineSegments() = default;

  ~LineSegments() = default;

  LineSegments(const std::vector<Vec2d>& points);

  void PushBack(const LineSegment2d& line_seg);

  void EmplaceBack(const LineSegment2d& line_seg);

  void EmplaceBack(const Vec2d& start, const Vec2d& end);

  // 连同点、累计 s 和索引一起清空；std::vector::clear 只清线段。
  void clear();

  // 建最近段索引。构造函数会自动建；逐段 PushBack/EmplaceBack 之后要再调一次，
  // 否则投影退回逐段扫描。
  void BuildIndex();

  std::vector<double> GetAccumulatedS() const;

  std::vector<Vec2d> GetPoints() const;

  bool GetProjection(const Vec2d& point, double* accumulate_s,
                     double* lateral) const;

  bool GetProjection(const Vec2d& point, double* accumulate_s, double* lateral,
                     double* min_distance) const;

  // 增量搜索版本：利用上次的 s 值作为搜索起点，只在局部范围内搜索
  // search_radius: 搜索半径（线段数量），默认 10
  bool GetProjectionWithHint(const Vec2d& point, double s_hint,
                             double* accumulate_s, double* lateral,
                             int search_radius = 10) const;

  bool GetXY(double s, double* x, double* y, int* index = nullptr);

  double Length();

 private:
  // 包围盒树的节点；叶子管连续 kIndexLeafSize 段，空节点 min_x > max_x。
  struct IndexNode {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = -1.0;
    double max_y = -1.0;
    int begin = 0;
    int end = 0;
  };

  static constexpr int kIndexLeafSize = 8;
  // 包围盒外扩一点，舍入误差不会把真正最近的段剪掉。
  static constexpr double kIndexBoxPadding = 1e-6;

  static double BoxDistanceSquare(const IndexNode& node, const Vec2d& point);

  // 返回最近段下标，结果与逐段扫描逐位一致（距离相等取下标小的）。
  int NearestSegment(const Vec2d& point, double* min_distance_sqr) const;

  std::vector<Vec2d> points_;  // size()+1

  std::vector<double> accumulated_s_;  // size()+1

  // 隐式完全二叉树：节点 i 的子节点是 2i、2i+1，叶子从 index_leaf_base_ 开始。
  std::vector<IndexNode> index_;
  int index_leaf_base_ = 0;
  // 建索引时的段数，和 size() 对不上说明后来又加过段，查询退回逐段扫描。
  std::size_t indexed_size_ = 0;

 private:
  void push_back() = delete;

  void emplace_back() = delete;
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_LINE_SEGMENTS_H_