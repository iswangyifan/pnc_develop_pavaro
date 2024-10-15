
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "simulator/debug_tool/control_debug/control_debug_tool.h"

#include "common/time/time.h"

namespace deepway {
namespace simulator {
namespace control {
namespace plt = matplotlibcpp;

void DebugTool::OpenDebugCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  if (msg->header.frame_id == "control_chart") {
    ADEBUG << "Receive open debug msg: " << msg->header.frame_id << "  "
           << msg->pose.covariance[0];
    if (msg->pose.covariance[0] > 0) {
      open_debug = true;
    } else {
      open_debug = false;
      flag = false;
      plt::close();
    }
  }
}

void DebugTool::DebugInfoCallback(
    const control_msgs::msg::Control::SharedPtr msg) {
  if (!control_command_) {
    control_command_ = std::make_unique<control_msgs::msg::Control>(*msg);
  } else {
    *control_command_ = *msg;
  }

  PublishControlDebugInfo();
  //
  PublishControlOverlayText();
}

void DebugTool::PublishControlDebugInfo() {
  if (!open_debug) {
    return;
  }
  if (!control_command_) {
    return;
  }

  const auto& charts = control_command_->visualization_debug.charts;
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
    plt::figure_size("Control Debug Charts", 400 * col_num, 400 * row_num);
    flag = true;
  }
  plt::clf();
  for (int i = 0; i < size; i++) {
    plt::subplot(row_num, col_num, i + 1);
    // plt::subplots_adjust({{"hspace", 0.4}});
    plt::title(charts[i].title);
    plt::xlim(charts[i].options.x.min, charts[i].options.x.max);
    plt::ylim(charts[i].options.y.min, charts[i].options.y.max);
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

void DebugTool::PublishControlOverlayText() {
  rviz_2d_overlay_msgs::msg::OverlayText control_overlay_msg;
  std::stringstream control_ss;
  control_ss << std::fixed;
  if (control_command_) {
    control_ss << "wheel_torque: " << control_command_->wheel_torque << "\n";
    control_ss << "accelerate: " << control_command_->acceleration << "\n";
    control_ss << "decelerate: " << control_command_->decelerate << "\n";
    control_ss << "steering: " << control_command_->steering << "\n";
    control_ss << "estimated mass: " << control_command_->vehicle_mass << "\n";

    control_ss << "sl lon err: "
               << control_command_->debug.mpc_sl_debug.mpc_s_error << "\n";
    control_ss << "lateral err: "
               << control_command_->debug.mpc_sl_debug.mpc_l_error << "\n";
    control_ss << "speed err: "
               << control_command_->debug.mpc_sl_debug.speed_error << "\n";
    control_ss << "heading err: "
               << control_command_->debug.mpc_sl_debug.heading_error << "\n";
    control_ss << "matched kappa: "
               << control_command_->debug.mpc_sl_debug.matched_position_point
                      .path_point.kappa
               << "\n";
    control_ss << "matched acc: "
               << control_command_->debug.mpc_sl_debug.matched_position_point.a
               << "\n";
    // control_ss << "solver status: " <<
    // control_command_->debug.mpc_sl_debug.solve_status
    //            << "\n";
    control_ss << "sequence number: "
               << control_command_->common_header.sequence_num << "\n";
    // control_ss << "record_time: "
    //            << control_command_->debug.relative_record_time << "\n";

    control_ss << "Version: " << control_command_->common_header.version
               << "\n";
  }
  control_overlay_msg.text = control_ss.str();
  control_overlay_msg.fg_color.a = 1.0;
  control_overlay_msg.fg_color.r = 0.96f;
  control_overlay_msg.fg_color.g = 0.22f;
  control_overlay_msg.fg_color.b = 0.06f;
  control_overlay_msg.width = 200;
  control_overlay_msg.height = 20;
  control_overlay_msg.text_size = 12;
  control_overlay_pub_->publish(control_overlay_msg);
}
}  // namespace control
}  // namespace simulator
}  // namespace deepway

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(deepway::simulator::control::DebugTool)