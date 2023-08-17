
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "simulator/debug_tool/planning_debug/planning_debug_tool.h"

#include "common/time/time.h"

namespace deepway {
namespace simulator {

void DebugTool::OpenDebugCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  if (msg->header.frame_id == "planning_chart") {
    ADEBUG << "Receive open debug msg: " << msg->header.frame_id << "  "
           << msg->pose.covariance[0];
    if (msg->pose.covariance[0] > 0) {
      open_debug = true;
    } else {
      open_debug = false;
      plt::close();
      flag = false;
    }
  }
}

void DebugTool::DebugInfoCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  if (!open_debug) {
    return;
  }
  const auto& charts = msg->debug.charts;
  int size = charts.size();
  if (size == 0) {
    return;
  } else {
    if (size <= 4) {
      row_num = size;
      col_num = 1;
    } else if (size == 5 || size == 6) {
      row_num = 3;
      col_num = 2;
    } else if (size == 7 || size == 8) {
      row_num = 4;
      col_num = 2;
    } else if (size == 9) {
      row_num = 3;
      col_num = 3;
    } else {
      row_num = 4;
      if ((size % 4) != 0) {
        col_num = int(size / 4) + 1;
      } else {
        col_num = int(size / 4);
      }
    }
  }
  if (!flag) {
    plt::figure_size("Planning Debug Charts", 400 * col_num, 400 * row_num);
    plt::ioff();
    flag = true;
  }
  plt::clf();
  plt::figtext(0, 0, pnc::Time::NowInDateWithSec(msg->header.timestamp_sec));
  for (int i = 0; i < size; i++) {
    plt::subplot(row_num, col_num, i + 1);
    // plt::subplots_adjust({{"hspace", 0.4}});
    plt::title(charts[i].title);
    plt::xlim(charts[i].options.x.min, charts[i].options.x.max);
    plt::ylim(charts[i].options.y.min, charts[i].options.y.max);
    if(charts[i].title == "x-y"){
      plt::axis("equal");
    }
    // plt::axis("square");
    plt::xlabel(charts[i].options.x.label_string);
    plt::ylabel(charts[i].options.y.label_string);
    // lines
    for (const auto& line : charts[i].lines) {
      std::vector<double> xx, yy;
      for (const auto& point : line.point) {
        xx.push_back(point.x);
        yy.push_back(point.y);
      }
      auto color = ToColorKeyWord(line.color.r, line.color.g, line.color.b);
      auto line_type = ToLineTypeKeyWord(line.line_type);
      plt::plot(
          xx, yy,
          {{"color", color}, {"linestyle", line_type}, {"label", line.label}});
      if (!line.hide_label_in_legend) {
        plt::legend();
      }
    }
    // polygons
    for (const auto& polygon : charts[i].polygons) {
      std::vector<double> xx, yy;
      for (const auto& point : polygon.point) {
        xx.push_back(point.x);
        yy.push_back(point.y);
      }
      if (!xx.empty()) {
        xx.push_back(xx.front());
        yy.push_back(yy.front());
      }
      auto color =
          ToColorKeyWord(polygon.color.r, polygon.color.g, polygon.color.b);
      plt::plot(xx, yy, {{"color", color}, {"label", polygon.label}});
      if (!polygon.hide_label_in_legend) {
        plt::legend();
      }
    }
  }

  plt::tight_layout();
  // plt::draw();
  plt::pause(0.000011);
}

std::string DebugTool::ToColorKeyWord(const float r, const float g,
                                      const float b) {
  if (r < 1e-3 && g < 1e-3 && b < 1e-3) {
    return "black";
  }
  if (r > 1e-3) {
    return "red";
  }
  if (g > 1e-3) {
    return "green";
  }
  if (b > 1e-3) {
    return "blue";
  }
  return "black";
}

std::string DebugTool::ToLineTypeKeyWord(const uint val) {
  if (val == 0) {
    return "solid";
  }
  if (val == 1) {
    return "dashed";
  }
  if (val == 2) {
    return "dotted";
  }
  return "solid";
}

}  // namespace simulator
}  // namespace deepway