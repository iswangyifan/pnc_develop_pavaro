
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "debug_tool.h"

namespace deepway {
namespace simulator {

void DebugTool::CommandCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << msg->header.frame_id << "   " << msg->pose.covariance[0];
  if (msg->header.frame_id == "chart_x_y") {
    chart_map_["chart_x_y"] = msg->pose.covariance[0] > 0 ? true : false;
  } else if (msg->header.frame_id == "chart_t_theta") {
    chart_map_["chart_t_theta"] = msg->pose.covariance[0] > 0 ? true : false;
  }

  realtime_plot_->Clear();

  int num = 0;
  for (const auto& it : chart_map_) {
    if (it.second) {
      num++;
    }
  }

  int new_col;
  if (num <= 4) {
    new_col = 1;
  } else if (num <= 8) {
    new_col = 2;
  } else {
    new_col = 3;
  }

  if (new_col != default_col_) {
    realtime_plot_->Clear();
    realtime_plot_->Close();
    realtime_plot_->NewFigure(new_col * 400, default_row_ * 300);
    default_col_ = new_col;
  }
}

void DebugTool::DebugInfoCallback(const nav_msgs::msg::Path::SharedPtr msg) {
  if (!realtime_plot_->Refresh(2)) {
    return;
  }

  std::vector<double> xx, yy;
  std::vector<double> tt, thetas;
  for (const auto& it : msg->poses) {
    xx.push_back(it.pose.position.x);
    yy.push_back(it.pose.position.y);
    tt.push_back(it.pose.orientation.x);
    thetas.push_back(it.pose.orientation.y);
  }

  int num = 1;
  for (const auto& it : chart_map_) {
    if (!it.second) {
      continue;
    }
    if (it.first == "chart_x_y") {
      realtime_plot_->SubPlot(default_row_, default_col_, num, 0, 30000, 0,
                              30000);
      realtime_plot_->UpdateLine("xy-path", xx, yy, true, "ro");  // update data
      realtime_plot_->SetXYlim();
      realtime_plot_->ResetXYlim();
      realtime_plot_->SetAxis("square");
      realtime_plot_->SetTitle("xy-path");
      realtime_plot_->SetXLabel("m");
      realtime_plot_->SetYLabel("m");
    } else if (it.first == "chart_t_theta") {
      realtime_plot_->SubPlot(default_row_, default_col_, num, 0, 30000, 0,
                              30000);
      realtime_plot_->UpdateLine("tt-theta", tt, thetas, true);  // update data
      realtime_plot_->SetXYlim();
      realtime_plot_->ResetXYlim();
      realtime_plot_->SetTitle("t-theta");
      realtime_plot_->SetXLabel("seconds");
      realtime_plot_->SetYLabel("rad");
    }
    num++;
  }
}

}  // namespace simulator
}  // namespace deepway