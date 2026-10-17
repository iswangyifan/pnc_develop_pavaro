/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "line_segments.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "common/math/vec2d.h"
#include "gtest/gtest.h"

namespace deepway {
namespace pnc {

class LineSegmentsTest : public ::testing::Test {
 public:
  virtual void SetUp() {
    std::vector<Vec2d> points;
    for (int i = 0; i < 10; i++) {
      points.emplace_back(i, i);
    }
    line_segs_ = LineSegments(points);
  }

 protected:
  LineSegments line_segs_;
};

TEST_F(LineSegmentsTest, Length) {
  auto length = line_segs_.Length();
  EXPECT_NEAR(length, std::hypot(9, 9), kMathEpsilon);
}

TEST_F(LineSegmentsTest, GetXY) {
  double s = 4.808326;
  double x, y;
  int index;
  auto res = line_segs_.GetXY(s, &x, &y, &index);
  EXPECT_TRUE(res);
  EXPECT_NEAR(x, 3.4, kMathEpsilon);
  EXPECT_NEAR(y, 3.4, kMathEpsilon);
  EXPECT_EQ(index, 3);
}

TEST_F(LineSegmentsTest, Size) {
  int size = line_segs_.GetAccumulatedS().size();
  EXPECT_EQ(size, 10);
}

TEST_F(LineSegmentsTest, GetProjection1) {
  Vec2d v(0.0, 9.0);
  double s, l;
  auto res = line_segs_.GetProjection(v, &s, &l);
  EXPECT_TRUE(res);
  EXPECT_NEAR(s, 4.5 * 1.4142135, kMathEpsilon);
  EXPECT_NEAR(l, 4.5 * 1.4142135, kMathEpsilon);
}

TEST_F(LineSegmentsTest, GetProjection2) {
  Vec2d v(4.0, 0.0);
  double s, l, dis;
  auto res = line_segs_.GetProjection(v, &s, &l, &dis);
  EXPECT_TRUE(res);
  EXPECT_NEAR(s, 2 * 1.4142135, kMathEpsilon);
  EXPECT_NEAR(l, -2 * 1.4142135, kMathEpsilon);
  EXPECT_NEAR(dis, 2 * 1.4142135, kMathEpsilon);
}

// 索引版投影要和逐段扫描逐位一致
class LineSegmentsIndexTest : public ::testing::Test {
 protected:
  // 原来的逐段扫描
  static void BruteForce(const LineSegments& segs, const Vec2d& point,
                         double* s, double* l, double* dis) {
    const std::vector<double> acc = segs.GetAccumulatedS();
    double best = std::numeric_limits<double>::infinity();
    int k = 0;
    for (int i = 0; i < static_cast<int>(segs.size()); ++i) {
      const double d = segs[i].DistanceSquareTo(point);
      if (d < best) {
        k = i;
        best = d;
      }
    }
    *dis = std::sqrt(best);
    const auto& seg = segs[k];
    const double prod = seg.ProductOntoUnit(point);
    const double proj = seg.ProjectOntoUnit(point);
    if (k == 0) {
      *s = std::min(proj, seg.length());
      *l = proj < 0 ? prod : (prod > 0.0 ? 1 : -1) * *dis;
    } else if (k == static_cast<int>(segs.size()) - 1) {
      *s = acc[k] + std::max(0.0, proj);
      *l = proj > 0 ? prod : (prod > 0.0 ? 1 : -1) * *dis;
    } else {
      *s = acc[k] + std::max(0.0, std::min(proj, seg.length()));
      *l = (prod > 0.0 ? 1 : -1) * *dis;
    }
  }

  // 包围盒外扩 30 m 的网格，加上所有顶点和边中点
  static std::vector<Vec2d> Queries(const std::vector<Vec2d>& pts) {
    double x0 = pts[0].x(), x1 = x0, y0 = pts[0].y(), y1 = y0;
    for (const auto& p : pts) {
      x0 = std::min(x0, p.x());
      x1 = std::max(x1, p.x());
      y0 = std::min(y0, p.y());
      y1 = std::max(y1, p.y());
    }
    std::vector<Vec2d> q;
    for (double x = x0 - 30.0; x <= x1 + 30.0; x += 1.37) {
      for (double y = y0 - 30.0; y <= y1 + 30.0; y += 0.91) {
        q.emplace_back(x, y);
      }
    }
    for (size_t i = 0; i < pts.size(); ++i) {
      q.push_back(pts[i]);
      if (i + 1 < pts.size()) {
        q.push_back((pts[i] + pts[i + 1]) * 0.5);
      }
    }
    return q;
  }

  static void ExpectSame(const LineSegments& segs,
                         const std::vector<Vec2d>& queries) {
    for (const auto& p : queries) {
      double s0, l0, d0, s1, l1, d1;
      BruteForce(segs, p, &s0, &l0, &d0);
      ASSERT_TRUE(segs.GetProjection(p, &s1, &l1, &d1));
      ASSERT_EQ(s0, s1) << p.DebugString();
      ASSERT_EQ(l0, l1) << p.DebugString();
      ASSERT_EQ(d0, d1) << p.DebugString();
    }
  }

  static std::vector<std::vector<Vec2d>> Lines() {
    std::vector<std::vector<Vec2d>> lines(6);
    for (int i = 0; i <= 500; ++i) {  // 直线 250 m
      lines[0].emplace_back(0.5 * i, 0.0);
    }
    for (int i = 0; i <= 400; ++i) {  // R=50 圆弧
      const double a = 0.005 * i;
      lines[1].emplace_back(50.0 * std::sin(a), 50.0 - 50.0 * std::cos(a));
    }
    for (int i = 0; i <= 100; ++i) {  // 掉头：去程、R=5 半圆、回程
      lines[2].emplace_back(0.5 * i, 0.0);
    }
    for (int i = 1; i <= 30; ++i) {
      const double a = M_PI * i / 30.0;
      lines[2].emplace_back(50.0 + 5.0 * std::sin(a), 5.0 - 5.0 * std::cos(a));
    }
    for (int i = 1; i <= 100; ++i) {
      lines[2].emplace_back(50.0 - 0.5 * i, 10.0);
    }
    for (int i = 0; i <= 60; ++i) {  // 含重复点（零长段）
      lines[3].emplace_back(0.5 * i, 0.02 * i * i);
      if (i % 7 == 0) {
        lines[3].emplace_back(0.5 * i, 0.02 * i * i);
      }
    }
    lines[4] = {Vec2d(0.0, 0.0), Vec2d(3.0, 1.0)};  // 单段
    for (int i = 0; i <= 5; ++i) {                   // 不足一个叶子
      lines[5].emplace_back(i, std::sin(i));
    }
    return lines;
  }
};

TEST_F(LineSegmentsIndexTest, MatchesBruteForce) {
  for (const auto& pts : Lines()) {
    ExpectSame(LineSegments(pts), Queries(pts));
  }
}

TEST_F(LineSegmentsIndexTest, FallbackAndRebuild) {
  for (const auto& pts : Lines()) {
    LineSegments segs;
    for (size_t i = 1; i < pts.size(); ++i) {
      segs.EmplaceBack(pts[i - 1], pts[i]);
    }
    const auto queries = Queries(pts);
    ExpectSame(segs, queries);  // 没建索引，走逐段扫描
    segs.BuildIndex();
    ExpectSame(segs, queries);
    const LineSegments copied = segs;
    ExpectSame(copied, queries);
  }
}

TEST_F(LineSegmentsIndexTest, ClearResetsAll) {
  const auto lines = Lines();
  LineSegments segs(lines[0]);
  segs.clear();
  EXPECT_TRUE(segs.empty());
  EXPECT_TRUE(segs.GetPoints().empty());
  EXPECT_TRUE(segs.GetAccumulatedS().empty());
  double s, l;
  EXPECT_FALSE(segs.GetProjection(Vec2d(1.0, 1.0), &s, &l));

  // 清空后重新逐段加入，累计 s 不能带着旧数据
  const auto& pts = lines[1];
  for (size_t i = 1; i < pts.size(); ++i) {
    segs.EmplaceBack(pts[i - 1], pts[i]);
  }
  segs.BuildIndex();
  EXPECT_EQ(segs.GetAccumulatedS().size(), pts.size());
  EXPECT_EQ(segs.GetPoints().size(), pts.size());
  ExpectSame(segs, Queries(pts));
}

}  // namespace pnc
}  // namespace deepway