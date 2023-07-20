
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "debug_tool.h"

namespace deepway {
namespace simulator {

void DebugTool::DebugInfoCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  const auto& charts = msg->debug.charts;
  int size = charts.size();
  if (size == 0) {
    return;
  }
  if (!flag) {
    plt::figure_size(400, 400 * size);
    flag = true;
  }
  plt::clf();
  for (int i = 0; i < size; i++) {
    plt::subplot(size, 1, i + 1);
    plt::subplots_adjust({{"hspace", 0.4}});
    plt::title(charts[i].title);
    plt::xlim(charts[i].options.x.min, charts[i].options.x.max);
    plt::ylim(charts[i].options.y.min, charts[i].options.y.max);
    // plt::axis("square");
    if (charts[i].options.legend_display) {
      plt::legend();
    }
    plt::xlabel(charts[i].options.x.label_string);
    plt::ylabel(charts[i].options.y.label_string);
    for (const auto& line : charts[i].lines) {
      std::vector<double> xx, yy;
      for (const auto& point : line.point) {
        xx.push_back(point.x);
        yy.push_back(point.y);
      }
      if (i == 0)
        plt::plot(xx, yy, "r--");
      else
        plt::plot(xx, yy, "b");
    }
  }
  plt::draw();
  plt::pause(0.0001);
}

}  // namespace simulator
}  // namespace deepway