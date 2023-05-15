/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "realtime_plot.h"

#include "common/logger/logger.h"

namespace deepway {
namespace simulator {

namespace {
static constexpr double kDoubleEpsilon = 1.0e-6;
}

RealtimePlot::RealtimePlot(const bool& isequal, std::string tittle) {
  NewFigure(400, 1200, isequal, tittle);
  ResetXYlim();
}

bool RealtimePlot::Refresh(const unsigned int& n) {
  if (timecycle_ >= n || isdatastop_) {
    matplotlibcpp::tight_layout();
    matplotlibcpp::pause(kDoubleEpsilon);
    timecycle_ = 1;
    return true;
  }
  timecycle_++;
  return false;
}

void RealtimePlot::Show() { matplotlibcpp::show(); }

void RealtimePlot::Clear() {
  for (auto& it : dynamic_plot_datamap_) {
    const std::string& name = it.first;
    // it.second->clear();
    it.second->remove();
  }
  dynamic_plot_line_.clear();
  dynamic_plot_datamap_.clear();
  Clf();
}

void RealtimePlot::UpdateLine(const std::string& name,
                              const std::vector<pnc::Vec2d>& line,
                              const std::string& format) {
  std::vector<double> x, y;
  LinetoVector(line, x, y);
  UpdateLine(name, x, y, false, format);
}

void RealtimePlot::UpdateLine(const std::string& name,
                              const std::vector<double>& x,
                              const std::vector<double>& y,
                              const bool& is_legend,
                              const std::string& format) {
  if (!dynamic_plot_datamap_[name]) {
    dynamic_plot_datamap_[name] =
        std::make_shared<matplotlibcpp::Plot>(name, format);
    if (is_legend) {
      matplotlibcpp::legend();
    }
  }
  dynamic_plot_line_[name] = {x, y};
  dynamic_plot_datamap_[name]->update(dynamic_plot_line_[name][0],
                                      dynamic_plot_line_[name][1]);
  AutoAdjustSize(x, y);
}

void RealtimePlot::UpdateBox(const std::string& name,
                             const std::vector<double>& points_x,
                             const std::vector<double>& points_y,
                             const std::string& format) {
  if (!dynamic_plot_datamap_[name]) {
    dynamic_plot_datamap_[name] =
        std::make_shared<matplotlibcpp::Plot>(name, format);
  }
  auto tmp_x = points_x, tmp_y = points_y;
  tmp_x.push_back(tmp_x.front());
  tmp_y.push_back(tmp_y.front());
  dynamic_plot_datamap_[name]->update(tmp_x, tmp_y);
}

void RealtimePlot::UpdateBox(const std::string& name, const pnc::Box2d& box,
                             const std::string& format) {
  std::vector<double> corner_x;
  std::vector<double> corner_y;
  for (size_t i = 0; i < 4; i++) {
    corner_x.push_back(box.corners().at(i).x());
    corner_y.push_back(box.corners().at(i).y());
  }
  UpdateBox(name, corner_x, corner_y, format);
}

void RealtimePlot::UpdateBox(const std::string& name,
                             const std::vector<pnc::Box2d>& boxs,
                             const std::string& format) {
  for (size_t i = 0; i < boxs.size(); ++i) {
    std::vector<double> corner_x;
    std::vector<double> corner_y;
    for (size_t j = 0; j < 4; j++) {
      corner_x.push_back(boxs[i].corners().at(j).x());
      corner_y.push_back(boxs[i].corners().at(j).y());
    }
    UpdateBox(name + std::to_string(i), corner_x, corner_y, format);
  }
}

void RealtimePlot::PlotLine(const std::string& name,
                            const std::vector<double>& x,
                            const std::vector<double>& y,
                            const std::string& format, const bool& is_clf,
                            const bool& is_legend) {
  if (is_clf) {
    matplotlibcpp::cla();
    solid_plot_datamap_.clear();
  }
  if (isequal_) {
    matplotlibcpp::axis("equal");
  }
  if (!solid_plot_datamap_[name]) {
    solid_plot_datamap_[name] = true;
    if (is_legend) {
      matplotlibcpp::named_plot(name, x, y, format);
      matplotlibcpp::legend();
    } else {
      matplotlibcpp::plot(x, y, format);
    }
  }
}

void RealtimePlot::PlotLine(const std::string& name,
                            const std::vector<pnc::Vec2d>& line,
                            const std::string& format, const bool& is_clf,
                            const bool& is_legend) {
  std::vector<double> x, y;
  LinetoVector(line, x, y);
  PlotLine(name, x, y, format, is_clf, is_legend);
}

void RealtimePlot::PlotText(const std::string& name, const double& x,
                            const double& y, const std::string& content) {
  if (!solid_plot_datamap_[name]) {
    solid_plot_datamap_[name] = true;
    matplotlibcpp::text(x, y, content);
    matplotlibcpp::legend();
  }
}

void RealtimePlot::PlotBox(const std::string& name,
                           const std::vector<double>& points_x,
                           const std::vector<double>& points_y,
                           const std::string& format, const bool& is_legend) {
  if (!solid_plot_datamap_[name]) {
    solid_plot_datamap_[name] = true;
    auto tmp_x = points_x, tmp_y = points_y;
    tmp_x.push_back(tmp_x.front());
    tmp_y.push_back(tmp_y.front());
    if (is_legend) {
      matplotlibcpp::named_plot(name, tmp_x, tmp_y, format);
      matplotlibcpp::legend();
    } else {
      matplotlibcpp::plot(tmp_x, tmp_y, format);
    }
  }
}

void RealtimePlot::PlotBox(const std::string& name, const pnc::Box2d& box,
                           const std::string& format, const bool& is_legend) {
  std::vector<double> corner_x;
  std::vector<double> corner_y;
  for (size_t i = 0; i < 4; i++) {
    (corner_x.push_back(box.corners().at(i).x()));
    corner_y.push_back(box.corners().at(i).y());
  }
  PlotBox(name, corner_x, corner_y, format, is_legend);
}

void RealtimePlot::PlotBox(const std::string& name,
                           const std::vector<pnc::Box2d>& boxs,
                           const std::string& format, const bool& is_legend) {
  for (size_t i = 0; i < boxs.size(); ++i) {
    std::vector<double> corner_x;
    std::vector<double> corner_y;
    // for (const auto& corner : boxs[i].GetAllCorners()) {
    //   corner_x.push_back(corner.x());
    //   corner_y.push_back(corner.y());
    // }
    PlotBox(name + std::to_string(i), corner_x, corner_y, format, is_legend);
  }
}

void RealtimePlot::PlotPoint(const double& y, const std::string& name,
                             const std::string& format,
                             const double& timestamp) {
  std::vector<double> tmpy = {y};

  if (solid_plot_point_[name].empty()) {
    solid_plot_point_[name] = {0, -1};
    std::map<std::string, std::string> keywords;
    keywords["color"] = "black";

    matplotlibcpp::named_plot(name, {solid_plot_point_[name][0]}, tmpy, format);
    matplotlibcpp::xlabel("Time/s", keywords);
    matplotlibcpp::legend();
  } else {
    if (solid_plot_point_[name][1] < 0 ||
        timestamp > solid_plot_point_[name][1]) {
      solid_plot_point_[name][0] += 0.1;
      matplotlibcpp::plot({solid_plot_point_[name][0]}, tmpy, format);
      isdatastop_ = false;
    } else {
      isdatastop_ = true;
    }
  }
  solid_plot_point_[name][1] = timestamp;
}

void RealtimePlot::PlotPoint(const double& x, const double& y,
                             const std::string& name,
                             const std::string& format) {
  std::vector<double> tmpx = {x}, tmpy = {y};
  if (solid_plot_point_[name].empty()) {
    matplotlibcpp::named_plot(name, tmpx, tmpy, format);
    matplotlibcpp::legend();
  } else {
    static bool equalflag = false;
    if (x == solid_plot_point_[name][0] && y == solid_plot_point_[name][1]) {
      isdatastop_ = true;
      if (isequal_ && !equalflag) {
        matplotlibcpp::axis("equal");
        equalflag = true;
      }
    } else {
      matplotlibcpp::plot(tmpx, tmpy, format);
      isdatastop_ = false;
      equalflag = false;
    }
  }
  solid_plot_point_[name] = {x, y};
}

void RealtimePlot::Bar(const std::vector<double>& y) {
  matplotlibcpp::cla();
  matplotlibcpp::bar(y);
}

void RealtimePlot::SubPlot(const long& nrows, const long& ncols,
                           const long& plot_number, const double& x_left,
                           const double& x_right, const double& y_bottom,
                           const double& y_top) {
  matplotlibcpp::subplot(nrows, ncols, plot_number);
  if (x_left != 0 || x_right != 0 || y_bottom != 0 || y_top != 0) {
    matplotlibcpp::xlim(x_left, x_right);
    matplotlibcpp::ylim(y_bottom, y_top);
  }
}

void RealtimePlot::SubPlot(long nrows, long ncols, long rowid, long colid,
                           long rowspan, long colspan) {
  matplotlibcpp::subplot2grid(nrows, ncols, rowid, colid, rowspan, colspan);
}

void RealtimePlot::LinetoVector(const std::vector<pnc::Vec2d>& line,
                                std::vector<double>& x,
                                std::vector<double>& y) {
  x.clear();
  y.clear();
  for (const auto& p : line) {
    x.push_back(p.x());
    y.push_back(p.y());
  }
}

void RealtimePlot::AutoAdjustSize(const std::vector<double>& x,
                                  const std::vector<double>& y) {
  if (x.empty() || y.empty()) {
    xylim[0] = 0.0;
    xylim[1] = 10.0;
    xylim[2] = 0.0;
    xylim[3] = 10.0;
  } else {
    double x_max = *std::max_element(x.begin(), x.end());
    double x_min = *std::min_element(x.begin(), x.end());
    double y_max = *std::max_element(y.begin(), y.end());
    double y_min = *std::min_element(y.begin(), y.end());
    xylim[0] = std::min(xylim[0], x_min);
    xylim[1] = std::max(xylim[1], x_max);
    xylim[2] = std::min(xylim[2], y_min);
    xylim[3] = std::max(xylim[3], y_max);
  }
}

void RealtimePlot::ResetXYlim() { xylim = {{99999, -99999, 99999, -99999}}; }

void RealtimePlot::SetXYlim() {
  matplotlibcpp::ylim(xylim[2], xylim[3]);
  matplotlibcpp::xlim(xylim[0], xylim[1]);
}

void RealtimePlot::SetXYlim(double x_min, double x_max, double y_min,
                            double y_max) {
  matplotlibcpp::xlim(x_min, x_max);
  matplotlibcpp::ylim(y_min, y_max);
}

void RealtimePlot::SetAxis(const std::string& str) { matplotlibcpp::axis(str); }

void RealtimePlot::SetTitle(const std::string& str) {
  matplotlibcpp::title(str);
}

void RealtimePlot::SetXLabel(const std::string& str) {
  matplotlibcpp::xlabel(str);
}

void RealtimePlot::SetYLabel(const std::string& str) {
  matplotlibcpp::ylabel(str);
}

void RealtimePlot::Cla() { matplotlibcpp::cla(); }

void RealtimePlot::Clf() { matplotlibcpp::clf(); }

void RealtimePlot::NewFigure(int row_resolution, int col_resolution,
                             bool isequal, std::string tittle) {
  matplotlibcpp::figure_size(row_resolution, col_resolution);
  isequal_ = isequal;
  if (isequal) {
    matplotlibcpp::axis("equal");
  }
  if (tittle.size()) {
    matplotlibcpp::suptitle(tittle);
  }
}

void RealtimePlot::Close() { matplotlibcpp::close(); }

}  // namespace simulator
}  // namespace deepway