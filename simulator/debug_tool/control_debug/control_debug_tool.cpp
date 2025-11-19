
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
//#include "simulator/debug_tool/control_debug/control_debug_tool.h"
#include "control_debug_tool.h"
#include "common/time/time.h"

#include "common/math/math_utils.h"

namespace deepway {
namespace simulator {
namespace control {
namespace plt = matplotlibcpp;

void DebugTool::OpenDebugCallback(
    const std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped>& msg) {
  if (msg->header().frame_id() == "control_chart") {
    ADEBUG << "Receive open debug msg: " << msg->header().frame_id() << "  "
           << msg->pose().covariance(0);
    if (msg->pose().covariance(0) > 0) {
      open_debug = true;
    } else {
      open_debug = false;
      flag = false;
      plt::close();
    }
  }
}

void DebugTool::DebugInfoCallback(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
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
    const std::shared_ptr<control_msgs::msg::ControlDebug>& msg) {
  //visualization_msgs::msg::MarkerArray debug_marker;
  auto debug_marker = std::make_shared<visualization_msgs::msg::MarkerArray>();
  visualization_msgs::msg::Marker* clear_marker = debug_marker->add_markers();
  clear_marker->set_action(visualization_msgs::msg::Marker::DELETEALL);
  //debug_marker.markers.push_back(clear_marker);

  if (localization_) {
    if (std::fabs(msg->position_match_point().x()) > 1e-6 && 
        std::fabs(msg->position_match_point().y()) > 1e-6) {
      visualization_msgs::msg::Marker* matched_point_marker = debug_marker->add_markers();
      matched_point_marker->mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        matched_point_marker->mutable_header()->set_frame_id("local");
      }
      matched_point_marker->set_ns("matched_position_point_marker");
      matched_point_marker->set_type(visualization_msgs::msg::Marker::POINTS);
      matched_point_marker->set_action(visualization_msgs::msg::Marker::ADD);
      if (debug_marker->markers_size() == 0) {
        matched_point_marker->set_id(0);
      } else {
        matched_point_marker->set_id(debug_marker->markers_size());
      }

      matched_point_marker->mutable_scale()->set_x(0.2);
      matched_point_marker->mutable_scale()->set_y(0.2);
      matched_point_marker->mutable_scale()->set_z(0.2);

      matched_point_marker->mutable_color()->set_r(0.0f);
      matched_point_marker->mutable_color()->set_g(1.0f);
      matched_point_marker->mutable_color()->set_b(0.0f);
      matched_point_marker->mutable_color()->set_a(1.0);

      geometry_msgs::msg::Point* matched_position_point = matched_point_marker->add_points();
      matched_position_point->set_x(msg->position_match_point().x() - x_);
      matched_position_point->set_y(msg->position_match_point().y() - y_);

      //matched_point_marker.points.push_back(matched_position_point);
      //debug_marker.markers.push_back(matched_point_marker);
    }

    if (std::fabs(msg->time_match_point().x()) > 1e-6 && 
        std::fabs(msg->time_match_point().y()) > 1e-6) {
      visualization_msgs::msg::Marker* matched_marker = debug_marker->add_markers();

      matched_marker->mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        matched_marker->mutable_header()->set_frame_id("local");
      }
      matched_marker->set_ns("matched_point_marker");
      matched_marker->set_type(visualization_msgs::msg::Marker::POINTS);
      matched_marker->set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        matched_marker->set_id(0);
      } else {
        matched_marker->set_id(debug_marker->markers_size());
      }

      matched_marker->mutable_scale()->set_x(0.2);
      matched_marker->mutable_scale()->set_y(0.2);
      matched_marker->mutable_scale()->set_z(0.2);

      matched_marker->mutable_color()->set_r(0.0f);
      matched_marker->mutable_color()->set_g(1.0f);
      matched_marker->mutable_color()->set_b(1.0f);
      matched_marker->mutable_color()->set_a(1.0);

      geometry_msgs::msg::Point* matched_point = matched_marker->add_points();
      matched_point->set_x(msg->position_match_point().x() - x_);
      matched_point->set_y(msg->position_match_point().y() - y_);

      //matched_marker.points.push_back(matched_point);
      //debug_marker.markers.push_back(matched_marker);
    }

    if (!msg->planning_trajectory_size() == 0) {
      visualization_msgs::msg::Marker* planning_marker = debug_marker->add_markers();
      planning_marker->mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        planning_marker->mutable_header()->set_frame_id("local");
      }
      planning_marker->set_ns("planning_trajectory");
      planning_marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      planning_marker->set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        planning_marker->set_id(0);
      } else {
        planning_marker->set_id(debug_marker->markers_size());
      }

      planning_marker->mutable_scale()->set_x(0.1);
      planning_marker->mutable_scale()->set_y(0.1);
      planning_marker->mutable_scale()->set_z(0.1);

      planning_marker->mutable_color()->set_r(0.0f);
      planning_marker->mutable_color()->set_g(1.0f);
      planning_marker->mutable_color()->set_b(0.0f);
      planning_marker->mutable_color()->set_a(1.0);

      for (const auto& point : msg->planning_trajectory()) {
        geometry_msgs::msg::Point* pt = planning_marker->add_points();
        pt->set_x(point.x() - x_);
        pt->set_y(point.y() - y_);
        //planning_marker.points.push_back(std::move(pt));
      }
      //debug_marker.markers.push_back(planning_marker);
    }

    if (!msg->resample_trajectory_size() == 0) {
      visualization_msgs::msg::Marker* resample_marker = debug_marker->add_markers();
      resample_marker->mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        resample_marker->mutable_header()->set_frame_id("local");
      }
      resample_marker->set_ns("resample_trajectory");
      resample_marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      resample_marker->set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        resample_marker->set_id(0);
      } else {
        resample_marker->set_id(debug_marker->markers_size());
      }

      resample_marker->mutable_scale()->set_x(0.1);
      resample_marker->mutable_scale()->set_y(0.1);
      resample_marker->mutable_scale()->set_z(0.1);

      resample_marker->mutable_color()->set_r(1.0f);
      resample_marker->mutable_color()->set_g(0.0f);
      resample_marker->mutable_color()->set_b(0.0f);
      resample_marker->mutable_color()->set_a(1.0);

      resample_marker->mutable_pose()->mutable_orientation()->set_x(0.0);
      resample_marker->mutable_pose()->mutable_orientation()->set_y(0.0);
      resample_marker->mutable_pose()->mutable_orientation()->set_z(0.0);
      resample_marker->mutable_pose()->mutable_orientation()->set_w(1.0);

      for (const auto& point : msg->resample_trajectory()) {
        geometry_msgs::msg::Point* pt = resample_marker->add_points();
        pt->set_x(point.x() - x_);
        pt->set_y(point.y() - y_);
        //resample_marker.points.push_back(std::move(pt));
      }
      //debug_marker.markers.push_back(resample_marker);
    }

    if (!msg->predicted_trajectory_size() == 0) {
      visualization_msgs::msg::Marker* predicted_marker = debug_marker->add_markers();
      predicted_marker->mutable_header()->set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        predicted_marker->mutable_header()->set_frame_id("local");
      }
      predicted_marker->set_ns("predicted_trajectory");
      predicted_marker->set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      predicted_marker->set_action(visualization_msgs::msg::Marker::ADD);

      if (debug_marker->markers_size() == 0) {
        predicted_marker->set_id(0);
      } else {
        predicted_marker->set_id(debug_marker->markers_size());
      }

      predicted_marker->mutable_scale()->set_x(0.1);
      predicted_marker->mutable_scale()->set_y(0.1);
      predicted_marker->mutable_scale()->set_z(0.1);

      predicted_marker->mutable_color()->set_r(0.0f);
      predicted_marker->mutable_color()->set_g(0.0f);
      predicted_marker->mutable_color()->set_b(1.0f);
      predicted_marker->mutable_color()->set_a(1.0);

      predicted_marker->mutable_pose()->mutable_orientation()->set_x(0.0);
      predicted_marker->mutable_pose()->mutable_orientation()->set_y(0.0);
      predicted_marker->mutable_pose()->mutable_orientation()->set_z(0.0);
      predicted_marker->mutable_pose()->mutable_orientation()->set_w(1.0);

      for (const auto& point : msg->predicted_trajectory()) {
        geometry_msgs::msg::Point* pt = predicted_marker->add_points();
        pt->set_x(point.x() - x_);
        pt->set_y(point.y() - y_);
        //predicted_marker.points.push_back(std::move(pt));
      }
      //debug_marker.markers.push_back(predicted_marker);
    }
  }
  control_debug_marker_pub_->Publish(debug_marker);
}

void DebugTool::LocalizationCallback(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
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
  }
}

void DebugTool::PublishControlDebugInfo() {
  if (!open_debug) {
    return;
  }
  if (!control_command_) {
    return;
  }

  //const auto& charts = control_command_->visualization_debug.charts;
  int size = control_command_->visualization_debug().charts_size();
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
  //for (int i = 0; i < size; i++) {
  int i = 0;
  for (const auto& charts : control_command_->visualization_debug().charts()) {
    plt::subplot(row_num, col_num, i + 1);
    i++;
    // plt::subplots_adjust({{"hspace", 0.4}});
    plt::title(charts.title());
    plt::xlim(charts.options().x().min(), charts.options().x().max());
    plt::ylim(charts.options().y().min(), charts.options().y().max());
    // plt::axis("square");
    plt::xlabel(charts.options().x().label_string());
    plt::ylabel(charts.options().y().label_string());
    // lines
    for (const auto& line : charts.lines()) {
      std::vector<double> xx, yy;
      for (const auto& point : line.point()) {
        xx.push_back(point.x());
        yy.push_back(point.y());
      }
      auto color = ToColorKeyWord(line.color().r(), line.color().g(), line.color().b());
      auto line_type = ToLineTypeKeyWord(line.line_type());
      plt::plot(
          xx, yy,
          {{"color", color}, {"linestyle", line_type}, {"label", line.label()}});
      if (!line.hide_label_in_legend()) {
        plt::legend();
      }
    }
    // polygons
    for (const auto& polygon : charts.polygons()) {
      std::vector<double> xx, yy;
      for (const auto& point : polygon.point()) {
        xx.push_back(point.x());
        yy.push_back(point.y());
      }
      if (!xx.empty()) {
        xx.push_back(xx.front());
        yy.push_back(yy.front());
      }
      auto color =
          ToColorKeyWord(polygon.color().r(), polygon.color().g(), polygon.color().b());
      plt::plot(xx, yy, {{"color", color}, {"label", polygon.label()}});
      if (!polygon.hide_label_in_legend()) {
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
  //rviz_2d_overlay_msgs::msg::OverlayText control_overlay_msg;
  auto control_overlay_msg = std::make_shared<rviz_2d_overlay_msgs::msg::OverlayText>();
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
    control_ss << "steering: " << control_command_->steering << "\n";
    control_ss << "steer_offset: "
               << control_command_->debug.lateral_debug.steering_offset << "° \n";
    control_ss << "estimated mass: " << control_command_->vehicle_mass << "\n";

    control_ss << "sl lon err: "
               << control_command_->debug().mpc_sl_debug().mpc_s_error() << "\n";
    control_ss << "lateral err: "
               << control_command_->debug().mpc_sl_debug().mpc_l_error() << "\n";
    control_ss << "speed err: "
               << control_command_->debug().mpc_sl_debug().speed_error() << "\n";
    control_ss << "heading err: "
               << control_command_->debug().mpc_sl_debug().heading_error() << "\n";
    control_ss
        << "matched kappa: "
        << control_command_->debug().mpc_sl_debug().matched_point().path_point().kappa()
        << "\n";
    control_ss << "matched acc: "
               << control_command_->debug.mpc_sl_debug.matched_point.a << "\n";
    control_ss << "solver status: " << std::fixed << std::setprecision(0)
               << control_command_->debug.mpc_sl_debug.solve_status << "\n";
    control_ss << "sequence number: "
               << control_command_->common_header().sequence_num() << "\n";
    // control_ss << "record_time: "
    //            << control_command_->debug.relative_record_time << "\n";

    control_ss << "Version: " << control_command_->common_header().version()
               << "\n";
  }
  control_overlay_msg->set_text(control_ss.str());
  control_overlay_msg->mutable_fg_color()->set_a(1.0);
  control_overlay_msg->mutable_fg_color()->set_r(0.96f);
  control_overlay_msg->mutable_fg_color()->set_g(0.22f);
  control_overlay_msg->mutable_fg_color()->set_b(0.06f);
  control_overlay_msg->set_width(200);
  control_overlay_msg->set_height(20);
  control_overlay_msg->set_text_size(12);
  control_overlay_pub_->Publish(control_overlay_msg);
}
}  // namespace control
}  // namespace simulator
}  // namespace deepway

APOLLO_REGISTER_COMPONENT(deepway::simulator::control::DebugTool)