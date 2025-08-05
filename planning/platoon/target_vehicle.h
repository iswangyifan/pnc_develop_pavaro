/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_TARGET_VEHICLE_H_
#define PLANNING_PLATOON_TARGET_VEHICLE_H_

#include <vector>
#include <string>
#include <list>
#include <memory>

#include "Eigen/Core"

#include "pnc_point.pb.h"
#include "localization_pose.pb.h"

#include "common/design_pattern/singleton.h"
#include "common/planning_internal/planning_internal.h"
#include "common/obstacle/obstacle.h"
#include "common/truck_state/truck_state_provider.h"
#include "pnc_map/reference_line.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/math/smoothness/cubic_spline_smoother.h"

namespace deepway {
namespace planning {

class TargetVehicle {
 public:
  struct SXYPoint {
    double x;
    double y;
    double s;
  };

  enum Method {
    NO_METHOD = 0,
    LV_HISTORY = 1,
    QUINTIC_POLYNOMIAL = 2,
    DUBINS = 3,
    CUBIC_POLYNOMIAL = 4,
    MAX_RADIUS_DUBINS = 5,
  };

 public:
  void Init(const std::shared_ptr<PlanningInternal>& internal) {
    internal_ = internal;
  }

  void UpdateInfo(std::list<ReferenceLine>& reference_lines,
                  const std::vector<const Obstacle*>& obstacles);

  void Reset();

  bool has_target_vehicle() { return has_target_vehicle_; }

  const Obstacle* target_vehicle_obstacle() const {
    return target_vehicle_;
  }

 private:
  bool ChooseTargetVehicle(const std::list<ReferenceLine>& reference_lines);

  bool FindEgoReferenceLine(const std::list<ReferenceLine>& reference_lines);

  void FindTargetVehicleByPosition();

  void FindTargetVehicleByLane();

  void set_target_vehicle();

  void set_history_trajectory();

  void set_prediction_trajectory();

  bool IsTargetVehicleLegal();

  bool GenerateReferenceLine(std::list<ReferenceLine>* const reference_lines);

  bool ConditionSatisfiedForPolyPathOnFrenet();

  void PolynomialPathFromCartesian();

  void PolynomialPathByDubins();

  void PolynomialPathByCubicCurve(const double& target_x,
                                  const double& target_y,
                                  const double& target_heading);

  void PolynomialPathFromFrenet(const ReferenceLine* const reference_line);

  bool GenerateReferencePoints(
      std::vector<pnc::PathPoint>* const smoothed_path_points);

  void SmoothPointsSample(const double seg_length,
                          const std::vector<SXYPoint>& points,
                          std::vector<double>* const s_vec,
                          std::vector<double>* const x_vec,
                          std::vector<double>* const y_vec,
                          double* const sampled_end_s);

  void ConstructPointFromSpline(const double s,
                                pnc::CubicSplineSmoother* const spline_xs,
                                pnc::CubicSplineSmoother* const spline_ys,
                                pnc::PathPoint* const point);

  void SetReferenceLineProperties(ReferenceLine* const reference_line,
                                  const bool has_map);

  double Distance(const pnc::LocalizationPose& pt1,
                  const pnc::LocalizationPose& pt2) {
    return std::hypot(pt1.x() - pt2.x(), pt1.y() - pt2.y());
  }

  double Distance(const pnc::Vec2d& pt1, const pnc::LocalizationPose& pt2) {
    return std::hypot(pt1.x() - pt2.x(), pt1.y() - pt2.y());
  }

  double Distance(const double x, const double y,
                  const pnc::LocalizationPose& pt2) {
    return std::hypot(x - pt2.x(), y - pt2.y());
  }

  double Distance(const pnc::Vec2d& pt1, const SXYPoint& pt2) {
    return std::hypot(pt1.x() - pt2.x, pt1.y() - pt2.y);
  }

  Eigen::VectorXd CubicPolynomialCurve(const double x0, const double dx0,
                                       const double x1, const double dx1,
                                       const double p);

  Eigen::VectorXd QuinticPolynomialCurve(const double x0, const double dx0,
                                         const double ddx0, const double x1,
                                         const double dx1, const double ddx1,
                                         const double p);

  double QuinticPolynomialEvaluate(const int& order, const double& p,
                                   const Eigen::VectorXd& coef);

  SXYPoint MatchPointInSupplementPath();

  void CheckIsOnHighway();

  bool IsNeedUseHistoryData();

  bool EgoInHistoryPath();

  void ChangeFitParams(double* const weight, double* const seg_length);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<const Obstacle*> obstacles_;
  
  pnc::Vec2d ego_pos_;  // ego position
  double ego_heading_;
  const ReferenceLine* ego_ref_line_ = nullptr;
  pnc::LocalizePose ego_localize_pose_;

  const Obstacle* target_vehicle_ = nullptr;
  std::string target_id_; // target obstacle id
  pnc::LocalizationPose target_localize_; // target vehicle localization
  bool has_target_vehicle_ = false;
  std::vector<pnc::TrajectoryPoint> prediction_trajectroy_;
  ReferenceLine reference_line_;

  int virtual_lane_id_ = 9998;

  std::vector<SXYPoint> supplement_points_;
  Eigen::VectorXd last_supplement_coeffs_;
  double last_retain_s_;
  Method last_supplement_method_;
  std::string last_ego_ref_line_id_;

  std::string last_target_id_;
  std::vector<SXYPoint> history_points_;
  bool use_history_data_ = false; 

  bool is_on_highway_;


 private:
  TargetVehicle() {}
  DECLARE_SINGLETON(TargetVehicle)
};

}  // namespace planning
} // namespace deepway



#endif // PLANNING_PLATOON_TARGET_VEHICLE_H