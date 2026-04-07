
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "simulator/debug_tool/control_debug/control_debug_tool.h"

#include "common/time/time.h"

#include "common/math/math_utils.h"

namespace deepway {
namespace simulator {
namespace control {
namespace plt = matplotlibcpp;

void DebugTool::OpenDebugCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  plt::backend("TkAgg");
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
  // PublishControlOverlayText();
}

void DebugTool::ControlDebugInfoCallback(
    const control_msgs::msg::ControlDebug::SharedPtr msg) {
  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  if (localization_) {
    if (std::fabs(msg->position_match_point.x) > 1e-6 && 
        std::fabs(msg->position_match_point.y) > 1e-6) {
      visualization_msgs::msg::Marker matched_point_marker;
      matched_point_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        matched_point_marker.header.frame_id = "local";
      }
      matched_point_marker.ns = "matched_position_point_marker";
      matched_point_marker.type = visualization_msgs::msg::Marker::POINTS;
      matched_point_marker.action = visualization_msgs::msg::Marker::ADD;
      if (debug_marker.markers.empty()) {
        matched_point_marker.id = 0;
      } else {
        matched_point_marker.id = debug_marker.markers.size();
      }

      matched_point_marker.scale.x = 0.2;
      matched_point_marker.scale.y = 0.2;
      matched_point_marker.scale.z = 0.2;

      matched_point_marker.color.r = 0.0f;
      matched_point_marker.color.g = 1.0f;
      matched_point_marker.color.b = 0.0f;
      matched_point_marker.color.a = 1.0;

      geometry_msgs::msg::Point matched_position_point;
      matched_position_point.x = msg->position_match_point.x - x_;
      matched_position_point.y = msg->position_match_point.y - y_;

      matched_point_marker.points.push_back(matched_position_point);
      debug_marker.markers.push_back(matched_point_marker);
    }

    if (std::fabs(msg->time_match_point.x) > 1e-6 && 
        std::fabs(msg->time_match_point.y) > 1e-6) {
      visualization_msgs::msg::Marker matched_marker;

      matched_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        matched_marker.header.frame_id = "local";
      }
      matched_marker.ns = "matched_point_marker";
      matched_marker.type = visualization_msgs::msg::Marker::POINTS;
      matched_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        matched_marker.id = 0;
      } else {
        matched_marker.id = debug_marker.markers.size();
      }

      matched_marker.scale.x = 0.2;
      matched_marker.scale.y = 0.2;
      matched_marker.scale.z = 0.2;

      matched_marker.color.r = 0.0f;
      matched_marker.color.g = 1.0f;
      matched_marker.color.b = 1.0f;
      matched_marker.color.a = 1.0;

      geometry_msgs::msg::Point matched_point;
      matched_point.x = msg->position_match_point.x - x_;
      matched_point.y = msg->position_match_point.y - y_;

      matched_marker.points.push_back(matched_point);
      debug_marker.markers.push_back(matched_marker);
    }

    if (!msg->planning_trajectory.empty()) {
      visualization_msgs::msg::Marker planning_marker;
      planning_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        planning_marker.header.frame_id = "local";
      }
      planning_marker.ns = "planning_trajectory";
      planning_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      planning_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        planning_marker.id = 0;
      } else {
        planning_marker.id = debug_marker.markers.size();
      }

      planning_marker.scale.x = 0.1;
      planning_marker.scale.y = 0.1;
      planning_marker.scale.z = 0.1;

      planning_marker.color.r = 0.0f;
      planning_marker.color.g = 1.0f;
      planning_marker.color.b = 0.0f;
      planning_marker.color.a = 1.0;

      for (const auto& point : msg->planning_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_;
        pt.y = point.y - y_;
        planning_marker.points.push_back(std::move(pt));
      }
      // debug_marker.markers.push_back(planning_marker);
    }

    if (!msg->resample_trajectory.empty()) {
      visualization_msgs::msg::Marker resample_marker;
      resample_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        resample_marker.header.frame_id = "local";
      }
      resample_marker.ns = "resample_trajectory";
      resample_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      resample_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        resample_marker.id = 0;
      } else {
        resample_marker.id = debug_marker.markers.size();
      }

      resample_marker.scale.x = 0.5;
      resample_marker.scale.y = 0.5;
      resample_marker.scale.z = 0.1;

      resample_marker.color.r = 1.0f;
      resample_marker.color.g = 0.0f;
      resample_marker.color.b = 0.0f;
      resample_marker.color.a = 1.0;

      resample_marker.pose.orientation.x = 0.0;
      resample_marker.pose.orientation.y = 0.0;
      resample_marker.pose.orientation.z = 0.0;
      resample_marker.pose.orientation.w = 1.0;

      for (const auto& point : msg->resample_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_;
        pt.y = point.y - y_;
        resample_marker.points.push_back(std::move(pt));
      }
      // debug_marker.markers.push_back(resample_marker);
    }

    if (!msg->predicted_trajectory.empty()) {
      visualization_msgs::msg::Marker predicted_marker;
      predicted_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        predicted_marker.header.frame_id = "local";
      }
      predicted_marker.ns = "predicted_trajectory";
      predicted_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      predicted_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        predicted_marker.id = 0;
      } else {
        predicted_marker.id = debug_marker.markers.size();
      }

      predicted_marker.scale.x = 0.5;
      predicted_marker.scale.y = 0.1;
      predicted_marker.scale.z = 0.2;

      predicted_marker.color.r = 1.0f;
      predicted_marker.color.g = 1.0f;
      predicted_marker.color.b = 1.0f;
      predicted_marker.color.a = 1.0;

      predicted_marker.pose.orientation.x = 0.0;
      predicted_marker.pose.orientation.y = 0.0;
      predicted_marker.pose.orientation.z = 0.0;
      predicted_marker.pose.orientation.w = 1.0;

      for (const auto& point : msg->predicted_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_;
        pt.y = point.y - y_;
        predicted_marker.points.push_back(std::move(pt));
      }
      debug_marker.markers.push_back(predicted_marker);
    }
  }
  control_debug_marker_pub_->publish(std::move(debug_marker));
}

void DebugTool::LocalizationCallback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  if (!localization_) {
    localization_ =
        std::make_unique<localization_msgs::msg::LocalizeOutput>(*msg);
  } else {
    *localization_ = *msg;
    if (FLAGS_use_utm_coordinate) {
      x_ = localization_->global_localize_result.global_level.mercator_x;
      y_ = localization_->global_localize_result.global_level.mercator_y;
      theta_ = pnc::NormalizeAngle(localization_->global_localize_result.global_level.yaw + M_PI_2);
    } else {
      x_ = 0.0;
      y_ = 0.0;
      theta_ = 0.0;
    }
    roll_ = localization_->global_localize_result.global_level.roll;
  }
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
    plt::figure_size("Control Debug Charts", 800 * col_num, 400 * row_num);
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
    auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    control_ss << "wheel_torque: " << roundAndFormat(control_command_->wheel_torque) << "\n";
    control_ss << "accelerate: " << control_command_->acceleration << "\n";
    control_ss << "decelerate: " << control_command_->decelerate << "\n";
    control_ss << "steering: control_debug" << control_command_->steering << "\n";
    control_ss << "roll: " << roll_*57.3 << "\n";
    control_ss << "steer_offset: "
               << control_command_->debug.lateral_debug.steering_offset << "° \n";
    control_ss << "estimated mass: " << control_command_->vehicle_mass << "\n";

    control_ss << "sl lon err: "
               << control_command_->debug.mpc_sl_debug.mpc_s_error << "\n";
    control_ss << "lateral err: "
               << control_command_->debug.mpc_sl_debug.mpc_l_error << "\n";
    control_ss << "speed err: "
               << control_command_->debug.mpc_sl_debug.speed_error << "\n";
    control_ss << "heading err: "
               << control_command_->debug.mpc_sl_debug.heading_error << "\n";
    control_ss
        << "matched kappa: "
        << control_command_->debug.mpc_sl_debug.matched_point.path_point.kappa
        << "\n";
    control_ss << "matched acc: "
               << control_command_->debug.mpc_sl_debug.matched_point.a << "\n";
    control_ss << "solver status: " << std::fixed << std::setprecision(0)
               << control_command_->debug.mpc_sl_debug.solve_status << "\n";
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