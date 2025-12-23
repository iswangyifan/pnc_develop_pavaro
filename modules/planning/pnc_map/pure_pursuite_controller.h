/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_PURE_PURSUITE_CONTROLLER_H_
#define PNC_MAP_PURE_PURSUITE_CONTROLLER_H_

#include <vector>
#include <cmath>

#include "pnc_map_config.pb.h"
#include "pnc_point.pb.h"
#include "common/filter/mean_filter.h"
#include "common/math/vec2d.h"
#include "common/design_pattern/singleton.h"

namespace deepway {
namespace planning {

class Trajectory1d: public std::vector<pnc::Vec2d> {
 public:
  using Vec2d = pnc::Vec2d;
  using BaseType = std::vector<pnc::Vec2d>;
  Trajectory1d(): BaseType() {}
  explicit Trajectory1d(size_t len): BaseType(len) {}
  Trajectory1d(const std::vector<double> &xs, const std::vector<double> &ys);

  /**
   * Generate constant y
   * @param xs
   * @param y
   */
  Trajectory1d(const std::vector<double> &xs, double y);

  std::vector<double> GetY() {
    std::vector<double> ys;
    for(auto &pt: *this) ys.push_back(pt.y());
    return ys;
  }

  double Evaluate(double x) const;

  Trajectory1d Interpolate1d(const std::vector<double> &xi) const;
};

class PurePursuitController {
 public:
  using PathPoint = pnc::PathPoint;

 public:
  // PurePursuitController() = default;

  // PurePursuitController(const PurePursuiteControllerConfig& config) 
  //     : config_(config) {
  //   Init(config);
  // }

  void Init(const PurePursuiteControllerConfig& config);

  bool Track(std::vector<PathPoint>* const path_points);

 private:
  inline double distance_to_path(const int i, const double x, const double y) {
    return std::hypot(followed_path_[i].x() - x, followed_path_[i].y() - y);
  }

  inline std::vector<double> LinSpaced(double start, double end, int count) {
    std::vector<double> res(count, 0);
    double step = (end - start) / (count - 1);

    for(int i = 0; i < count; i++) {
      res[i] = start + step * i;
    }

    return res;
  }

  std::vector<double> ToContinuousAngle(const std::vector<double>& angle) {
    std::vector<double> ret;
    ret = angle;
    for (size_t i = 1; i < ret.size(); i++) {
      while(ret[i] - ret[i-1] > M_PI + 0.001) {
        ret[i] = ret[i] - 2 * M_PI;
      }

      while(ret[i] - ret[i-1] < -M_PI- 0.001) {
        ret[i] = ret[i] + 2 * M_PI;
      }
    }
    return ret;
  }

  void GetLookaheadIndex();

  void ImprovedController(std::vector<PathPoint>* const smooth_path);
  
  void UpdateVehicleState(
      const double delta, const double dt, PathPoint* const state);

  // void UpdateVehicleState(const double delta);

  // double Controller();

  void Reset();

  void Resample(
      const std::vector<PathPoint>& path,
      std::vector<PathPoint>* const smooth_path);

  void Resample(
      std::vector<PathPoint>* const path);

 private:
  PurePursuiteControllerConfig config_;
  
  double nominal_v_;
  int intergrate_n_;
  double dt_;
  double max_rollout_time_;
  double cur_time_ = 0.0;
  double lookahead_distance_;

  double wheel_base_;
  double max_steer_angle_rate_;
  double max_steer_angle_;

  int last_index_ = 0;
  int car_index_ = 0;
  int lookahead_index_ = 0;
  int last_lookahead_index_ = -1;
  double pre_delta_ = 0.0;
  double intergrate_s_ = 0.0;

  std::vector<PathPoint> followed_path_;
  PathPoint cur_state_;
  std::vector<std::pair<int, int>> ranges_;

  pnc::MeanFilter mean_filter_;

 private:
  PurePursuitController() {}
  DECLARE_SINGLETON(PurePursuitController)

};

} // namespace planning
} // namespace deepway

#endif // PNC_MAP_PURE_PURSUITE_CONTROLLER_H_