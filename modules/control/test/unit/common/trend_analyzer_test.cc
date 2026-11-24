/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/trend_analyzer.h"

namespace deepway {
namespace control {
namespace test {

TEST(TrendAnalyzerTest, EmptyAndSingleValueBehavior) {
  TrendAnalyzer analyzer;
  EXPECT_EQ(analyzer.GetMean(), 0.0);
  EXPECT_EQ(analyzer.GetStdDev(), 0.0);
  EXPECT_EQ(analyzer.GetTrendSlope(), 0.0);

  analyzer.Push(5.0);
  EXPECT_EQ(analyzer.GetMean(), 5.0);
  EXPECT_EQ(analyzer.GetStdDev(), 0.0);
  EXPECT_EQ(analyzer.GetTrendSlope(), 0.0);
  EXPECT_EQ(analyzer.Buffer().size(), 1U);
}

TEST(TrendAnalyzerTest, BufferLimitMeanStddevAndSlope) {
  TrendAnalyzer analyzer;
  analyzer.SetMaxFrame(3);
  analyzer.Push(1.0);
  analyzer.Push(2.0);
  analyzer.Push(3.0);
  analyzer.Push(4.0);

  ASSERT_EQ(analyzer.Buffer().size(), 3U);
  EXPECT_EQ(analyzer.Buffer().front(), 2.0);
  EXPECT_EQ(analyzer.Buffer().back(), 4.0);
  EXPECT_DOUBLE_EQ(analyzer.GetMean(), 3.0);
  EXPECT_NEAR(analyzer.GetStdDev(), std::sqrt(2.0 / 3.0), 1e-12);
  EXPECT_DOUBLE_EQ(analyzer.GetTrendSlope(), 1.0);

  analyzer.Clear();
  EXPECT_TRUE(analyzer.Buffer().empty());
  EXPECT_EQ(analyzer.GetMean(), 0.0);
}

TEST(TrendAnalyzerTest, DecreasingAndConstantTrends) {
  TrendAnalyzer analyzer;
  analyzer.SetMaxFrame(4);
  analyzer.Push(4.0);
  analyzer.Push(3.0);
  analyzer.Push(2.0);
  analyzer.Push(1.0);
  EXPECT_DOUBLE_EQ(analyzer.GetTrendSlope(), -1.0);

  analyzer.Clear();
  analyzer.Push(7.0);
  analyzer.Push(7.0);
  EXPECT_DOUBLE_EQ(analyzer.GetTrendSlope(), 0.0);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
