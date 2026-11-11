/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/control/lateral_tracker.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "common/config/safety_guardian_config_loader.h"
#include "common/filter/mean_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/math/interpolation_1d.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kLateralErrorIntegralRange = 0.25;

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > geom::kEpsilon ? value : fallback;
}

bool InitLimitTable(const deepway::control::GainScheduler& scheduler,
                    const char* name,
                    std::unique_ptr<pnc::Interpolation1DLinear>* table) {
  pnc::Interpolation1DLinear::DataType data;
  double previous_speed = -1.0;
  for (const auto& knot : scheduler.scheduler()) {
    if (!knot.has_speed() || !knot.has_ratio() ||
        !std::isfinite(knot.speed()) || knot.speed() < 0.0 ||
        knot.speed() <= previous_speed || !std::isfinite(knot.ratio()) ||
        knot.ratio() < 0.0) {
      AERROR << "Invalid limit scheduler: " << name;
      return false;
    }
    previous_speed = knot.speed();
    data.emplace_back(knot.speed(), knot.ratio());
  }
  if (data.size() < 2) {
    AERROR << "Limit scheduler needs at least two knots: " << name;
    return false;
  }
  table->reset(new pnc::Interpolation1DLinear);
  return (*table)->Init(data);
}

// -1 in debug means this optional per-term limit is disabled (legacy config).
double SteeringTermLimitDeg(const pnc::Interpolation1DLinear* table,
                            double speed_kph) {
  return table == nullptr ? -1.0 : std::max(0.0, table->Interpolate(speed_kph));
}

double LimitSteeringTermDeg(double raw_deg, double limit_deg) {
  return limit_deg < 0.0 ? raw_deg : pnc::Clamp(raw_deg, -limit_deg, limit_deg);
}

double MeasuredSteeringWheelDeg(const Frame& frame) {
  if (!frame.ego_model().HasChassis()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return frame.ego_model().Chassis().steer_angle_rad * kRadToDeg;
}

struct PathSample {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double kappa = 0.0;
  std::size_t index = 0;
};

PathSample ToSample(const ResponseTrajectoryPoint& point, std::size_t index) {
  PathSample sample;
  sample.x = point.x;
  sample.y = point.y;
  sample.theta = point.theta;
  sample.kappa = point.curvature;
  sample.index = index;
  return sample;
}

PathSample InterpolatePathSample(const PathSample& start,
                                 const PathSample& end, double ratio) {
  PathSample sample;
  sample.x = start.x + ratio * (end.x - start.x);
  sample.y = start.y + ratio * (end.y - start.y);
  sample.theta = geom::NormalizeAngle(
      start.theta + ratio * geom::NormalizeAngle(end.theta - start.theta));
  sample.kappa = start.kappa + ratio * (end.kappa - start.kappa);
  // For an interpolated point, record the segment's starting vertex.
  sample.index = ratio < 1.0 ? start.index : end.index;
  return sample;
}

PathSample QueryNearestPointByPosition(
    const std::vector<ResponseTrajectoryPoint>& trajectory, double x,
    double y) {
  PathSample nearest = ToSample(trajectory.front(), 0);
  double nearest_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < trajectory.size(); ++i) {
    const auto start = ToSample(trajectory[i], i);
    const auto end = ToSample(trajectory[i + 1], i + 1);
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    const double ratio = length_sq > geom::kEpsilon * geom::kEpsilon
        ? pnc::Clamp(((x - start.x) * dx + (y - start.y) * dy) / length_sq,
                     0.0, 1.0)
        : 0.0;
    const auto projected = InterpolatePathSample(start, end, ratio);
    const double d2 = (projected.x - x) * (projected.x - x) +
                      (projected.y - y) * (projected.y - y);
    if (d2 < nearest_d2) {
      nearest_d2 = d2;
      nearest = projected;
    }
  }
  return nearest;
}

// Walk the path geometry from the ego projection. Neither trajectory timing nor
// point.s is required: preview distance is based on the current ego speed.
PathSample QueryPointByPathDistance(
    const std::vector<ResponseTrajectoryPoint>& trajectory,
    const PathSample& start, double distance_m, bool* complete = nullptr) {
  if (complete != nullptr) *complete = false;
  PathSample current = start;
  double remaining_m = std::max(0.0, distance_m);
  if (remaining_m <= geom::kEpsilon) {
    if (complete != nullptr) *complete = true;
    return current;
  }
  for (std::size_t i = start.index + 1; i < trajectory.size(); ++i) {
    const auto next = ToSample(trajectory[i], i);
    const double length_m = std::hypot(next.x - current.x, next.y - current.y);
    if (length_m > geom::kEpsilon) {
      if (remaining_m <= length_m) {
        if (complete != nullptr) *complete = true;
        return InterpolatePathSample(current, next, remaining_m / length_m);
      }
      remaining_m -= length_m;
    }
    current = next;
  }
  return current;
}

double MaxSteerDeg(const Frame& frame, const LateralEscapeConfig& escape_config) {
  (void)escape_config;
  const auto& limits = frame.ego_model().CapabilityLimitsOr(
      frame.ego_model().capability_limits);
  double max_deg = PositiveOr(limits.max_abs_steering_deg, 540.0);
  const auto& tractor =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (tractor.has_max_steer_angle() && tractor.max_steer_angle() > 0.0) {
    max_deg = tractor.max_steer_angle();
    if (max_deg < 2.0 * kPi + 1.0) {
      max_deg *= kRadToDeg;
    }
  }
  return PositiveOr(max_deg, 540.0);
}

void ResolveVehicleParams(const Frame& frame,
                          const LateralEscapeConfig& escape_config,
                          double* wheelbase_m, double* steer_ratio,
                          double* max_steer_deg) {
  *wheelbase_m = PositiveOr(escape_config.tractor_wheel_base_m, 5.0);
  *max_steer_deg = MaxSteerDeg(frame, escape_config);
  const auto& tractor =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (tractor.has_wheel_base() && tractor.wheel_base() > 0.0) {
    *wheelbase_m = tractor.wheel_base();
  }
  *steer_ratio = tractor.steer_ratio();
}

double ResolveVehicleMassKg(const Frame& frame) {
  const auto& control_snapshot = frame.input_snapshot().control_snapshot;
  if (control_snapshot.has_message &&
      std::isfinite(control_snapshot.vehicle_mass_kg) &&
      control_snapshot.vehicle_mass_kg > geom::kEpsilon) {
    return control_snapshot.vehicle_mass_kg;
  }
  if (frame.ego_model().HasChassis() &&
      std::isfinite(frame.ego_model().Chassis().ebs_vehicle_mass_kg) &&
      frame.ego_model().Chassis().ebs_vehicle_mass_kg > geom::kEpsilon) {
    return frame.ego_model().Chassis().ebs_vehicle_mass_kg;
  }
  return 0.0;
}

}  // namespace

bool LateralTracker::Init(
    const deepway::control::StanleyControllerConf& conf) {
  if (initialized_) {
    return true;
  }
  if (!LoadGainSchedulers(conf)) {
    return false;
  }
  conf_ = conf;
  ts_ = conf.ts() > geom::kEpsilon ? conf.ts() : 0.01;
  minimum_speed_protection_ =
      conf.minimum_speed_protection() > geom::kEpsilon
          ? conf.minimum_speed_protection()
          : 3.0;
  cutoff_freq_ = conf.cutoff_freq() > 0 ? conf.cutoff_freq() : 10;
  if (conf.has_default_lateral_pid_conf()) {
    const auto& pid = conf.default_lateral_pid_conf();
    integrator_enabled_ = pid.integrator_enable();
    kp_ = pid.kp();
    ki_ = pid.ki();
    kd_ = pid.kd();
    integrator_saturation_ = std::fabs(pid.integrator_saturation_level());
  }
  InitFilters();
  enable_yaw_rate_feedback_ = conf.enable_yaw_rate_feedback();
  enable_curvature_feedforward_ = conf.enable_curvature_feedforward();
  curvature_feedforward_preview_time_ =
      std::max(0.0, conf.curvature_feedforward_preview_time());
  curvature_feedforward_wheel_base_ =
      conf.curvature_feedforward_wheel_base() > geom::kEpsilon
          ? conf.curvature_feedforward_wheel_base()
          : 0.0;
  yaw_rate_error_filter_ = pnc::MeanFilter(static_cast<std::uint_fast8_t>(10));
  yaw_rate_integrator_enabled_ = true;
  yaw_rate_kp_ = 0.7;
  yaw_rate_ki_ = 0.3;
  yaw_rate_kd_ = 0.0;
  yaw_rate_integrator_saturation_ = 0.006;
  if (conf.has_yaw_rate_pid_conf()) {
    const auto& pid = conf.yaw_rate_pid_conf();
    yaw_rate_integrator_enabled_ = pid.integrator_enable();
    yaw_rate_kp_ = pid.kp();
    yaw_rate_ki_ = pid.ki();
    yaw_rate_kd_ = pid.kd();
    yaw_rate_integrator_saturation_ =
        std::fabs(pid.integrator_saturation_level());
  }
  kd_steer_ = conf.kd_steer();
  steer_angle_not_move_threshold_ = conf.steer_angle_not_move_threshold();
  Reset();
  initialized_ = true;
  return true;
}

void LateralTracker::InitFilters() {
  std::vector<double> den(3, 0.0);
  std::vector<double> num(3, 0.0);
  pnc::LpfCoefficients(ts_, static_cast<double>(cutoff_freq_), &den, &num);
  digital_filter_.set_coefficients(den, num);
}

bool LateralTracker::LoadGainSchedulers(
    const deepway::control::StanleyControllerConf& conf) {
  heading_steer_limit_table_.reset();
  lateral_error_input_limit_table_.reset();
  steer_derivative_limit_table_.reset();
  if (conf.has_heading_steer_limit_scheduler()) {
    if (!std::isfinite(conf.heading_steer_limit_curvature_scale()) ||
        conf.heading_steer_limit_curvature_scale() < 0.0 ||
        !InitLimitTable(conf.heading_steer_limit_scheduler(),
                        "heading_steer_limit_scheduler",
                        &heading_steer_limit_table_)) {
      AERROR << "Invalid heading steering limit configuration";
      return false;
    }
  }
  if (conf.has_lateral_error_input_limit_scheduler() &&
      !InitLimitTable(conf.lateral_error_input_limit_scheduler(),
                      "lateral_error_input_limit_scheduler",
                      &lateral_error_input_limit_table_)) {
    return false;
  }
  if (conf.has_steer_derivative_limit_scheduler() &&
      !InitLimitTable(conf.steer_derivative_limit_scheduler(),
                      "steer_derivative_limit_scheduler",
                      &steer_derivative_limit_table_)) {
    return false;
  }

  pnc::Interpolation2D::DataType lat_err_table;
  pnc::Interpolation2D::DataType preview_table;
  pnc::Interpolation1D::DataType heading_gain_table;

  for (const auto& scheduler : conf.lat_err_k_scheduler().scheduler()) {
    lat_err_table.emplace_back(scheduler.speed(), scheduler.error(),
                               scheduler.ratio());
  }
  for (const auto& scheduler : conf.preview_time_scheduler().scheduler()) {
    preview_table.emplace_back(scheduler.speed(), scheduler.curve(),
                               scheduler.time());
  }
  for (const auto& scheduler : conf.heading_err_gain_scheduler().scheduler()) {
    heading_gain_table.emplace_back(scheduler.speed(), scheduler.ratio());
  }
  pnc::Interpolation1DLinear::DataType steer_angle_table;
  pnc::Interpolation1DLinear::DataType steer_rate_table;
  for (const auto& scheduler : conf.steer_gain_scheduler().scheduler()) {
    steer_angle_table.emplace_back(scheduler.speed(), scheduler.ratio());
  }
  for (const auto& scheduler : conf.steer_rate_gain_scheduler().scheduler()) {
    steer_rate_table.emplace_back(scheduler.speed(), scheduler.ratio());
  }
  pnc::Interpolation1DLinear::DataType yaw_rate_gain_table;
  pnc::Interpolation1DLinear::DataType yaw_rate_limit_table;
  pnc::Interpolation1DLinear::DataType k_delta_table;
  for (const auto& scheduler :
       conf.yaw_rate_err_gain_scheduler().scheduler()) {
    yaw_rate_gain_table.emplace_back(scheduler.speed(), scheduler.ratio());
  }
  for (const auto& scheduler :
       conf.yaw_rate_steer_limit_scheduler().scheduler()) {
    yaw_rate_limit_table.emplace_back(scheduler.speed(), scheduler.ratio());
  }
  for (const auto& scheduler : conf.k_delta_gain_scheduler().scheduler()) {
    k_delta_table.emplace_back(scheduler.mass_kg(), scheduler.ratio());
  }
  if (k_delta_table.empty()) {
    k_delta_table.emplace_back(17000.0, 0.001);
    k_delta_table.emplace_back(49000.0, 0.003);
  }

  lat_err_interpolation_.reset(new pnc::Interpolation2D);
  preview_time_interpolation_.reset(new pnc::Interpolation2D);
  heading_err_interpolation_.reset(new pnc::Interpolation1D);
  steer_angle_limit_table_.reset(new pnc::Interpolation1DLinear);
  steer_rate_limit_table_.reset(new pnc::Interpolation1DLinear);
  if (!lat_err_interpolation_->Init(lat_err_table)) {
    AERROR << "Fail to load lateral error gain scheduler";
    return false;
  }
  if (!preview_time_interpolation_->Init(preview_table)) {
    AERROR << "Fail to load preview time scheduler";
    return false;
  }
  if (!heading_err_interpolation_->Init(heading_gain_table)) {
    AERROR << "Fail to load heading error gain scheduler";
    return false;
  }
  if (!steer_angle_limit_table_->Init(steer_angle_table)) {
    AERROR << "Fail to load steer_gain_scheduler";
    return false;
  }
  if (!steer_rate_limit_table_->Init(steer_rate_table)) {
    AERROR << "Fail to load steer_rate_gain_scheduler";
    return false;
  }
  k_delta_table_.reset(new pnc::Interpolation1DLinear);
  if (!k_delta_table_->Init(k_delta_table)) {
    AERROR << "Fail to load k_delta_gain_scheduler";
    return false;
  }
  if (conf.enable_yaw_rate_feedback()) {
    yaw_rate_err_gain_table_.reset(new pnc::Interpolation1DLinear);
    yaw_rate_steer_limit_table_.reset(new pnc::Interpolation1DLinear);
    if (!yaw_rate_err_gain_table_->Init(yaw_rate_gain_table)) {
      AERROR << "Fail to load yaw_rate_err_gain_scheduler";
      return false;
    }
    if (!yaw_rate_steer_limit_table_->Init(yaw_rate_limit_table)) {
      AERROR << "Fail to load yaw_rate_steer_limit_scheduler";
      return false;
    }
  }
  return true;
}

bool LateralTracker::EnsureInitialized(
    const Frame& frame, const LateralEscapeConfig& escape_config) {
  (void)frame;
  if (initialized_) {
    return true;
  }
  deepway::control::StanleyControllerConf conf;
  std::string error;
  if (!LoadStanleyControllerConf("", escape_config.stanley_controller_conf_file,
                                 &conf, &error)) {
    AERROR << error;
    return false;
  }
  return Init(conf);
}

double LateralTracker::PidControl(double error) {
  if (ts_ <= 0.0) {
    return previous_pid_output_;
  }
  double diff = 0.0;
  if (first_pid_hit_) {
    first_pid_hit_ = false;
  } else {
    diff = (error - previous_pid_error_) / ts_;
  }
  if (!integrator_enabled_) {
    integral_ = 0.0;
  } else {
    integral_ += error * ts_ * ki_;
    if (integral_ > integrator_saturation_) {
      integral_ = integrator_saturation_;
    } else if (integral_ < -integrator_saturation_) {
      integral_ = -integrator_saturation_;
    }
  }
  previous_pid_error_ = error;
  previous_pid_output_ = error * kp_ + integral_ + diff * kd_;
  return previous_pid_output_;
}

void LateralTracker::ResetPid() {
  previous_pid_error_ = 0.0;
  previous_pid_output_ = 0.0;
  integral_ = 0.0;
  first_pid_hit_ = true;
}

double LateralTracker::YawRatePidControl(double error) {
  if (ts_ <= 0.0) {
    return yaw_rate_previous_output_;
  }
  double diff = 0.0;
  if (yaw_rate_first_pid_hit_) {
    yaw_rate_first_pid_hit_ = false;
  } else {
    diff = (error - yaw_rate_previous_error_) / ts_;
  }
  if (!yaw_rate_integrator_enabled_) {
    yaw_rate_integral_ = 0.0;
  } else {
    yaw_rate_integral_ += error * ts_ * yaw_rate_ki_;
    if (yaw_rate_integral_ > yaw_rate_integrator_saturation_) {
      yaw_rate_integral_ = yaw_rate_integrator_saturation_;
    } else if (yaw_rate_integral_ < -yaw_rate_integrator_saturation_) {
      yaw_rate_integral_ = -yaw_rate_integrator_saturation_;
    }
  }
  yaw_rate_previous_error_ = error;
  yaw_rate_previous_output_ =
      error * yaw_rate_kp_ + yaw_rate_integral_ + diff * yaw_rate_kd_;
  return yaw_rate_previous_output_;
}

void LateralTracker::ResetYawRatePid() {
  yaw_rate_previous_error_ = 0.0;
  yaw_rate_previous_output_ = 0.0;
  yaw_rate_integral_ = 0.0;
  yaw_rate_first_pid_hit_ = true;
}

double LateralTracker::ComputeYawRateFeedbackDeg(
    double speed_mps, double speed_kph, double yaw_rate_radps, double kappa,
    double max_abs_kappa, double wheelbase_m, double steer_ratio,
    double current_steer_deg, double vehicle_mass_kg,
    TrajectoryTrackingControl* debug) {
  if (!enable_yaw_rate_feedback_ || yaw_rate_err_gain_table_ == nullptr ||
      yaw_rate_steer_limit_table_ == nullptr) {
    yaw_rate_blend_weight_ = 0.0;
    return 0.0;
  }
  if (!std::isfinite(yaw_rate_radps) || !std::isfinite(kappa) ||
      !std::isfinite(max_abs_kappa) || !std::isfinite(current_steer_deg) ||
      wheelbase_m <= geom::kEpsilon || steer_ratio <= geom::kEpsilon) {
    return 0.0;
  }

  const double v = std::max(0.0, speed_mps);
  const double yaw_rate_traj_ref = kappa * v;
  const double front_wheel_rad =
      current_steer_deg / steer_ratio / kRadToDeg;
  const double yaw_rate_cmd_ref = front_wheel_rad * v / wheelbase_m;
  double yaw_rate_error =
      (yaw_rate_radps - yaw_rate_traj_ref) -
      0.5 * (yaw_rate_cmd_ref - yaw_rate_traj_ref);
  yaw_rate_error = yaw_rate_error_filter_.Update(yaw_rate_error);
  if (v <= 40.0 / 3.6) {
    yaw_rate_error = pnc::Clamp(yaw_rate_error, -0.025, 0.025);
  } else {
    yaw_rate_error = pnc::Clamp(yaw_rate_error, -0.05, 0.05);
  }

  double vehicle_mass_curr = std::min(vehicle_mass_kg, 40000.0);
  if (!std::isfinite(vehicle_mass_curr)) {
    vehicle_mass_curr = 0.0;
  }
  double vehicle_mass_factor =
      std::max(vehicle_mass_curr - 17000.0, 0.0) / (40000.0 - 17000.0);
  vehicle_mass_factor = pnc::Clamp(vehicle_mass_factor, 0.3, 1.0);
  vehicle_mass_factor = std::round(vehicle_mass_factor * 10.0) / 10.0;
  yaw_rate_kp_ = vehicle_mass_factor;

  double steer_angle_yaw_rate = -YawRatePidControl(yaw_rate_error);
  steer_angle_yaw_rate = pnc::Clamp(steer_angle_yaw_rate, -5.0, 5.0);
  const double yaw_rate_pid_output = steer_angle_yaw_rate;

  const double gain =
      yaw_rate_err_gain_table_->Interpolate(std::fabs(speed_kph));
  const double v_temp = pnc::Clamp(v, 1.0, 20.0);
  steer_angle_yaw_rate *=
      gain * pnc::Clamp(wheelbase_m / v_temp, 0.3, 1.0);

  double max_kappa_factor = -100.0 * std::fabs(max_abs_kappa) + 1.0;
  max_kappa_factor = pnc::Clamp(max_kappa_factor, 0.0, 1.0);
  steer_angle_yaw_rate *= max_kappa_factor;

  double steer_yaw_deg = steer_angle_yaw_rate * kRadToDeg * steer_ratio;
  const double yaw_rate_steer_limit =
      std::max(0.0, yaw_rate_steer_limit_table_->Interpolate(
                        std::fabs(speed_kph)));
  steer_yaw_deg =
      pnc::Clamp(steer_yaw_deg, -yaw_rate_steer_limit, yaw_rate_steer_limit);

  double target_weight = 1.0;
  if (std::fabs(max_abs_kappa) >= 1.0 / 250.0 || v < 10.0) {
    target_weight = 0.0;
  }
  const double dt = ts_ > geom::kEpsilon ? ts_ : 0.1;
  const double time_constant = 2.0;
  const double alpha = dt / (time_constant + dt);
  yaw_rate_blend_weight_ += alpha * (target_weight - yaw_rate_blend_weight_);
  yaw_rate_blend_weight_ = pnc::Clamp(yaw_rate_blend_weight_, 0.0, 1.0);
  const double blended_deg = yaw_rate_blend_weight_ * steer_yaw_deg;
  if (debug != nullptr) {
    debug->yaw_rate_error = yaw_rate_error;
    debug->yaw_rate_kp = yaw_rate_kp_;
    debug->yaw_rate_err_gain = gain;
    debug->yaw_rate_pid_output = yaw_rate_pid_output;
    debug->yaw_rate_feedback_raw_deg = steer_yaw_deg;
    debug->yaw_rate_feedback_deg = blended_deg;
    debug->yaw_rate_blend_weight = yaw_rate_blend_weight_;
  }
  return blended_deg;
}

double LateralTracker::ComputeSteerDerivativeFeedbackDeg(const Frame& frame) {
  if (std::fabs(kd_steer_) <= geom::kEpsilon || !frame.ego_model().HasChassis()) {
    has_previous_measured_steer_ = false;
    previous_measured_steer_deg_ = 0.0;
    return 0.0;
  }
  const double measured_steer_deg =
      frame.ego_model().Chassis().steer_angle_rad * kRadToDeg;
  if (!std::isfinite(measured_steer_deg)) {
    return 0.0;
  }
  double steer_d_term_deg = 0.0;
  if (has_previous_measured_steer_) {
    // Paper: kd_steer * (delta_meas(i) - delta_meas(i+1)), i=prev, i+1=curr.
    // Opposes measured steer motion to damp EPS delay/overshoot.
    steer_d_term_deg =
        kd_steer_ * (previous_measured_steer_deg_ - measured_steer_deg);
  }
  has_previous_measured_steer_ = true;
  previous_measured_steer_deg_ = measured_steer_deg;
  return steer_d_term_deg;
}

double LateralTracker::ComputeEffectiveWheelbaseM(
    double geometric_wheelbase_m, double speed_mps,
    double vehicle_mass_kg) const {
  const double l0 = curvature_feedforward_wheel_base_ > geom::kEpsilon
                        ? curvature_feedforward_wheel_base_
                        : geometric_wheelbase_m;
  if (l0 <= geom::kEpsilon || k_delta_table_ == nullptr) {
    return l0;
  }
  const double mass = std::isfinite(vehicle_mass_kg) ? vehicle_mass_kg : 0.0;
  const double v = pnc::Clamp(std::fabs(speed_mps), 1.0, 20.0);
  return l0 * (1.0 + k_delta_table_->Interpolate(mass) * v * v);
}

TrajectoryTrackingControl LateralTracker::Evaluate(
    const Frame& frame, const SelectedTrajectory& plan,
    const LateralEscapeConfig& escape_config,
    const ElkaConfig& elka_config) {
  TrajectoryTrackingControl control;
  control.timestamp_sec = frame.timestamp_sec();
  control.trajectory_id = plan.trajectory_id;

  if (!plan.valid) {
    Reset();
    control.rejection_reason = "no valid selected trajectory";
    return control;
  }
  control.evaluated = true;
  // ELKA is the only road-departure override; it gets its own heading gain
  // scale and published-command smoothing without changing other maneuvers.
  const bool is_elka = plan.source == RiskType::EGO_ROAD_DEPARTURE;
  if (plan.points.size() < 2) {
    Reset();
    control.rejection_reason = "insufficient maneuver trajectory";
    return control;
  }
  if (!frame.ego_model().HasState()) {
    Reset();
    control.rejection_reason = "ego localization unavailable";
    return control;
  }
  if (frame.ego_model().HasChassis() &&
      frame.ego_model().Chassis().steer_fault) {
    Reset();
    control.rejection_reason = "steering system fault";
    return control;
  }
  if (!EnsureInitialized(frame, escape_config)) {
    Reset();
    control.rejection_reason = "stanley controller conf unavailable";
    return control;
  }

  double wheelbase_m = 5.0;
  double steer_ratio = 0.0;
  double max_steer_deg = 540.0;
  ResolveVehicleParams(frame, escape_config, &wheelbase_m, &steer_ratio,
                       &max_steer_deg);
  if (!std::isfinite(steer_ratio) || steer_ratio <= geom::kEpsilon) {
    Reset();
    control.rejection_reason = "invalid truck_config steer_ratio";
    return control;
  }
  const double vehicle_mass_kg = ResolveVehicleMassKg(frame);

  const EgoState& ego = frame.ego_model().State();
  const double speed_mps =
      std::max(0.0, frame.ego_model().SpeedMpsOr(ego.speed_mps));
  const PathSample target = QueryNearestPointByPosition(plan.points, ego.loc_x,
                                                        ego.loc_y);
  const double dx = ego.loc_x - target.x;
  const double dy = ego.loc_y - target.y;
  const double cos_target = std::cos(target.theta);
  const double sin_target = std::sin(target.theta);
  const double lateral_error = cos_target * dy - sin_target * dx;
  const double heading_error =
      geom::NormalizeAngle(ego.loc_heading - target.theta);

  const double preview_lookup_time =
      preview_time_interpolation_->Interpolate(std::make_pair(
          std::fabs(speed_mps * 3.6), std::fabs(target.kappa)));
  const double lookahead_m = speed_mps * std::max(0.0, preview_lookup_time);
  bool preview_complete = false;
  const PathSample lookahead =
      QueryPointByPathDistance(plan.points, target, lookahead_m, &preview_complete);
  const auto& end = plan.points.back();
  const double forward_end =
      (end.x - ego.loc_x) * std::cos(ego.loc_heading) +
      (end.y - ego.loc_y) * std::sin(ego.loc_heading);
  if (!preview_complete || forward_end <= geom::kEpsilon) {
    Reset();
    control.rejection_reason = "maneuver trajectory has insufficient forward coverage";
    return control;
  }
  // Heading feedback: ego heading vs preview reference heading, not the
  // path-heading difference between the nearest and preview points.
  const double preview_heading_error =
      geom::NormalizeAngle(ego.loc_heading - lookahead.theta);

  const double current_speed_kph = speed_mps * 3.6;
  const double lateral_error_input_limit_m =
      lateral_error_input_limit_table_ == nullptr
          ? -1.0
          : std::max(0.0, lateral_error_input_limit_table_->Interpolate(
                              current_speed_kph));
  const double lateral_error_input_m =
      lateral_error_input_limit_m < 0.0
          ? lateral_error
          : pnc::Clamp(lateral_error, -lateral_error_input_limit_m,
                       lateral_error_input_limit_m);
  const double error_lookup_k =
      lat_err_interpolation_->Interpolate(std::make_pair(
          std::fabs(current_speed_kph), std::fabs(lateral_error_input_m)));
  const double current_v_mps = pnc::Clamp(std::fabs(speed_mps),
                                          minimum_speed_protection_, 100.0);
  double heading_err_gain = heading_err_interpolation_->Interpolate(
      std::fabs(current_speed_kph));
  if (is_elka && std::isfinite(elka_config.heading_err_gain_scale) &&
      elka_config.heading_err_gain_scale > geom::kEpsilon) {
    heading_err_gain *= elka_config.heading_err_gain_scale;
  }

  const double percent_scale = steer_ratio / max_steer_deg * 100.0;
  const double steer_angle_feedback =
      std::atan2(-error_lookup_k * lateral_error_input_m, current_v_mps) *
      kRadToDeg * percent_scale;

  // Keep the measured-error reset and separate integral feedback unchanged.
  if (std::fabs(lateral_error) > kLateralErrorIntegralRange) {
    ResetPid();
  }
  const double lateral_integral_cmd = -PidControl(lateral_error);

  const double heading_error_combine = preview_heading_error;
  const double heading_raw_deg =
      -heading_err_gain * preview_heading_error * kRadToDeg * steer_ratio;
  double max_abs_kappa = std::fabs(target.kappa);
  for (const auto& point : plan.points) {
    max_abs_kappa = std::max(max_abs_kappa, std::fabs(point.curvature));
  }
  double heading_limit_deg =
      SteeringTermLimitDeg(heading_steer_limit_table_.get(), current_speed_kph);
  if (heading_steer_limit_table_ != nullptr) {
    const double reference_curvature_steer_deg =
        std::atan(wheelbase_m * max_abs_kappa) * kRadToDeg * steer_ratio;
    heading_limit_deg += conf_.heading_steer_limit_curvature_scale() *
                         reference_curvature_steer_deg;
  }
  const double heading_steering_deg =
      LimitSteeringTermDeg(heading_raw_deg, heading_limit_deg);
  const double heading_feedback_percent =
      heading_steering_deg / max_steer_deg * 100.0;

  double curvature_ff_kappa = 0.0;
  double curvature_feedforward_percent = 0.0;
  const double curvature_ff_wheelbase_m = ComputeEffectiveWheelbaseM(
      wheelbase_m, speed_mps, vehicle_mass_kg);
  if (enable_curvature_feedforward_) {
    const double kappa_lookahead_m =
        speed_mps * curvature_feedforward_preview_time_;
    const PathSample kappa_sample =
        QueryPointByPathDistance(plan.points, target, kappa_lookahead_m);
    curvature_ff_kappa = kappa_sample.kappa;
    if (std::isfinite(curvature_ff_kappa)) {
      curvature_feedforward_percent =
          std::atan(curvature_ff_wheelbase_m * curvature_ff_kappa) *
          kRadToDeg * percent_scale;
    }
  }

  // Roll/pitch compensation disabled: Guardian ego has no pitch, and this
  // term is not needed for escape tracking.
  double steer_angle = steer_angle_feedback + heading_feedback_percent +
                       curvature_feedforward_percent + lateral_integral_cmd;

  steer_angle = pnc::Clamp(steer_angle, -100.0, 100.0);
  const double stanley_steering_deg = steer_angle / 100.0 * max_steer_deg;
  const auto& control_snapshot = frame.input_snapshot().control_snapshot;
  const double yaw_rate_feedback_deg = ComputeYawRateFeedbackDeg(
      speed_mps, current_speed_kph, ego.yaw_rate, target.kappa, max_abs_kappa,
      wheelbase_m, steer_ratio, stanley_steering_deg, vehicle_mass_kg,
      &control);
  const double steer_d_term_raw_deg = ComputeSteerDerivativeFeedbackDeg(frame);
  const double steer_d_term_limit_deg = SteeringTermLimitDeg(
      steer_derivative_limit_table_.get(), current_speed_kph);
  const double steer_d_term_deg =
      LimitSteeringTermDeg(steer_d_term_raw_deg, steer_d_term_limit_deg);
  const double requested_steering_deg =
      stanley_steering_deg + yaw_rate_feedback_deg + steer_d_term_deg;

  const double max_abs_steer_deg =
      std::max(0.0, steer_angle_limit_table_->Interpolate(current_speed_kph));
  double limited_steering_deg =
      pnc::Clamp(requested_steering_deg, -max_abs_steer_deg, max_abs_steer_deg);
  control.steering_clamped =
      std::fabs(limited_steering_deg - requested_steering_deg) > geom::kEpsilon;

  const double measured_steer_deg = MeasuredSteeringWheelDeg(frame);
  bool activation_seeded = false;
  // First command after activate/Reset: rate-limit from the current wheel,
  // not from 0, so the first published steer does not jump.
  if (!has_previous_command_ && std::isfinite(measured_steer_deg)) {
    previous_steering_deg_ = measured_steer_deg;
    activation_seeded = true;
  }

  const bool stop_flg =
      steer_angle_not_move_threshold_ > geom::kEpsilon &&
      speed_mps < steer_angle_not_move_threshold_;
  // Same source as STEER_ANGLE_OPTIMIZER: ControlCommand.debug.lateral_debug
  // .steering_offset is already in steering-wheel deg. Skip while stopped.
  double steering_offset_deg = 0.0;
  if (!stop_flg && control_snapshot.has_message &&
      std::isfinite(control_snapshot.lateral_steering_offset) &&
      speed_mps >= 0.5) {
    steering_offset_deg = control_snapshot.lateral_steering_offset;
  }
  if (stop_flg) {
    limited_steering_deg = previous_steering_deg_;
  } else {
    limited_steering_deg += steering_offset_deg;
  }

  const double max_steer_rate_degps =
      std::max(0.0, steer_rate_limit_table_->Interpolate(current_speed_kph));
  const double rate_dt = ts_ > geom::kEpsilon ? ts_ : 0.1;
  const double rate_limit_origin_deg = previous_steering_deg_;
  const double rate_limited = pnc::Clamp(
      limited_steering_deg,
      rate_limit_origin_deg - max_steer_rate_degps * rate_dt,
      rate_limit_origin_deg + max_steer_rate_degps * rate_dt);
  control.steering_rate_clamped =
      std::fabs(rate_limited - limited_steering_deg) > geom::kEpsilon;
  limited_steering_deg = rate_limited;
  const double steering_rate_degps =
      (limited_steering_deg - rate_limit_origin_deg) / rate_dt;

  control.nearest_point_index = target.index;
  control.target_point_index = lookahead.index;
  control.lookahead_m = lookahead_m;
  control.speed_mps = speed_mps;
  control.speed_kph = current_speed_kph;
  control.yaw_rate_radps = ego.yaw_rate;
  control.measured_steer_deg = measured_steer_deg;
  control.vehicle_mass_kg = vehicle_mass_kg;
  control.cross_track_error_m = lateral_error;
  control.heading_error_rad = heading_error;
  control.heading_error_deg = heading_error * kRadToDeg;
  control.preview_heading_error_rad = preview_heading_error;
  control.preview_heading_error_deg = preview_heading_error * kRadToDeg;
  control.heading_error_combine_rad = heading_error_combine;
  control.heading_error_combine_deg = heading_error_combine * kRadToDeg;
  control.preview_time_sec = preview_lookup_time;
  control.lat_err_k = error_lookup_k;
  control.heading_err_gain = heading_err_gain;
  control.target_x = lookahead.x;
  control.target_y = lookahead.y;
  control.target_heading = lookahead.theta;
  control.target_curvature = target.kappa;
  control.curvature_feedforward_preview_time_sec =
      curvature_feedforward_preview_time_;
  control.curvature_feedforward_kappa = curvature_ff_kappa;
  control.curvature_feedforward_wheelbase_m = curvature_ff_wheelbase_m;
  control.lateral_integral_deg =
      lateral_integral_cmd / 100.0 * max_steer_deg;
  control.feedforward_steering_deg = heading_steering_deg;
  control.heading_steering_raw_deg = heading_raw_deg;
  control.heading_steering_limit_deg = heading_limit_deg;
  control.lateral_error_input_m = lateral_error_input_m;
  control.lateral_error_input_limit_m = lateral_error_input_limit_m;
  control.curvature_feedforward_steering_deg =
      curvature_feedforward_percent / 100.0 * max_steer_deg;
  control.feedback_steering_deg =
      steer_angle_feedback / 100.0 * max_steer_deg;
  control.stanley_steering_deg = stanley_steering_deg;
  control.steer_d_term_deg = steer_d_term_deg;
  control.steer_d_term_raw_deg = steer_d_term_raw_deg;
  control.steer_d_term_limit_deg = steer_d_term_limit_deg;
  control.steering_offset_deg = steering_offset_deg;
  control.requested_steering_deg = requested_steering_deg;
  control.max_abs_steer_deg = max_abs_steer_deg;
  control.max_steer_rate_degps = max_steer_rate_degps;
  control.rate_limit_origin_deg = rate_limit_origin_deg;
  control.limited_steering_deg = limited_steering_deg;
  control.steering_rate_degps = steering_rate_degps;
  control.stop_flg = stop_flg;
  control.activation_seeded = activation_seeded;
  control.tracking_valid = true;
  control.rejection_reason = "tracking valid";

  has_previous_command_ = true;
  previous_timestamp_sec_ = frame.timestamp_sec();
  previous_steering_deg_ = limited_steering_deg;
  pre_steer_percentage_ = steer_angle;
  return control;
}

void LateralTracker::Reset() {
  has_previous_command_ = false;
  previous_timestamp_sec_ = 0.0;
  previous_steering_deg_ = 0.0;
  pre_steer_percentage_ = 0.0;
  has_previous_measured_steer_ = false;
  previous_measured_steer_deg_ = 0.0;
  yaw_rate_blend_weight_ = 0.0;
  yaw_rate_error_filter_.Clear();
  ResetYawRatePid();
  ResetPid();
  digital_filter_.Reset();
}

}  // namespace safety_guardian
}  // namespace deepway
