/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/math/math_utils.h"

#include <cmath>
#include <algorithm>

namespace deepway {
namespace planning {

void ConstraintProjection::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const MultiCandiTrajOptimizerConfig& config) {
  internal_ = internal;
  target_directions_.clear();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  
  double acc_min = FLAGS_longitudinal_acceleration_lower_bound - 0.5;
  double acc_max = pnc::TruckStateProvider::GetMaxAcceleration() + 0.5;;
  ADEBUG << "ConstraintProjection Init: acc_min=" << acc_min
         << ", acc_max=" << acc_max;
  double steer_ratio = truck_config_.tractor_config().steer_ratio();
  double steer_limit = 950.0 / 180.0 * M_PI / steer_ratio;
  ADEBUG << "ConstraintProjection Init: steer_limit=" << steer_limit << " rad ("
         << steer_limit * steer_ratio * 180.0 / M_PI
         << " deg at wheel), equivalent kappa: "
         << std::tan(steer_limit) /
                truck_config_.tractor_config().wheel_base();

  u_min_ << acc_min, -steer_limit;
  u_max_ << acc_max, steer_limit;
}

bool ConstraintProjection::ProjectControl(const std::vector<Control>& U_traj,
                                          AdmmData* const admm_data) {
  if (admm_data == nullptr || admm_data->sigma <= 0) {
    return false;
  }
  if (U_traj.size() != horizon_ || admm_data->lambda_u.size() != horizon_) {
    return false;
  }
  admm_data->z_u.resize(horizon_);
  double sigma = admm_data->sigma;

  // Per-dimension clipping counters & residuals for diagnostics.
  // int acc_hit_max = 0, acc_hit_min = 0;
  // int steer_hit_max = 0, steer_hit_min = 0;
  // double res_acc = 0.0, res_steer = 0.0;
  // int worst_acc_idx = -1, worst_steer_idx = -1;
  // double worst_acc_violation = 0.0, worst_steer_violation = 0.0;

  for (int i = 0; i < horizon_; ++i) {
    Control u_target = U_traj[i] + admm_data->lambda_u[i] / sigma;
    Control z_u = u_target.cwiseMax(u_min_).cwiseMin(u_max_);
    admm_data->z_u[i] = z_u;

    // Diagnostics: detect which dimension is bound-active at this step.
    // const double acc_diff = U_traj[i](0) - z_u(0);     // acc residual at i
    // const double steer_diff = U_traj[i](1) - z_u(1);   // steer residual at i
    // res_acc += std::abs(acc_diff);
    // res_steer += std::abs(steer_diff);

    // if (u_target(0) > u_max_(0)) ++acc_hit_max;
    // else if (u_target(0) < u_min_(0)) ++acc_hit_min;
    // if (u_target(1) > u_max_(1)) ++steer_hit_max;
    // else if (u_target(1) < u_min_(1)) ++steer_hit_min;

    // if (std::abs(acc_diff) > std::abs(worst_acc_violation)) {
    //   worst_acc_violation = acc_diff;
    //   worst_acc_idx = i;
    // }
    // if (std::abs(steer_diff) > std::abs(worst_steer_violation)) {
    //   worst_steer_violation = steer_diff;
    //   worst_steer_idx = i;
    // }

    // // Per-step detail only when this step is actively clipped on any dim.
    // const bool clipped_acc = (u_target(0) > u_max_(0)) || (u_target(0) < u_min_(0));
    // const bool clipped_steer = (u_target(1) > u_max_(1)) || (u_target(1) < u_min_(1));
    // if (clipped_acc || clipped_steer) {
    //   ADEBUG << "ProjectControl step " << i
    //          << ": U=(" << U_traj[i](0) << "," << U_traj[i](1) << ")"
    //          << ", lambda_u=(" << admm_data->lambda_u[i](0) << ","
    //          << admm_data->lambda_u[i](1) << ")"
    //          << ", u_target=(" << u_target(0) << "," << u_target(1) << ")"
    //          << ", z_u=(" << z_u(0) << "," << z_u(1) << ")"
    //          << ", clipped_acc=" << clipped_acc
    //          << ", clipped_steer=" << clipped_steer;
    // }
  }

  // ADEBUG << "ProjectControl summary: horizon=" << horizon_
  //        << ", bounds acc=[" << u_min_(0) << "," << u_max_(0) << "]"
  //        << ", steer=[" << u_min_(1) << "," << u_max_(1) << "]"
  //        << ", acc_clip(min/max)=" << acc_hit_min << "/" << acc_hit_max
  //        << ", steer_clip(min/max)=" << steer_hit_min << "/" << steer_hit_max
  //        << ", res_acc=" << res_acc << ", res_steer=" << res_steer
  //        << ", worst_acc@" << worst_acc_idx << "=" << worst_acc_violation
  //        << ", worst_steer@" << worst_steer_idx << "=" << worst_steer_violation;

  return true;
}

bool ConstraintProjection::ProjectState(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_traj, const std::vector<State>& X_ref,
    AdmmData* const admm_data) {
  if (X_traj.size() != horizon_ + 1 || X_ref.size() != horizon_ + 1) {
    return false;
  }
  if (admm_data == nullptr || admm_data->sigma <= 0 ||
      admm_data->lambda_x.size() != horizon_ + 1) {
    return false;
  }

  // Start with augmented target state
  admm_data->z_x.resize(horizon_ + 1);
  std::vector<Position> XY_targets(horizon_ + 1);
  // k=0: X[0] is the fixed initial state (boundary condition), it never changes.
  // z_x[0] must equal X[0] to prevent lambda_x[0] from accumulating divergently.
  admm_data->z_x[0] = X_traj[0];
  XY_targets[0] = X_traj[0].head<2>();
  for (int i = 1; i <= horizon_; ++i) {
    State x_target = X_traj[i] + admm_data->lambda_x[i] / admm_data->sigma;
    XY_targets[i] = x_target.head<2>();
    admm_data->z_x[i] = x_target;
  }

  // 1. Project out of obstacles (Collision Avoidance) - only affects x,y
  if (!obstacle_ellipses_.empty()) {
    ProjectObstacles(reference_line_info, X_ref, XY_targets, admm_data);
  }

  // 2. Project onto road boundaries (Hard constraint) - only affects x,y
  ProjectRoadBound(frame, reference_line_info, admm_data);

  // 3. Project theta and velocity constraints
  ProjectThetaAndVelocity(X_ref, admm_data);

  return true;
}

void ConstraintProjection::ProjectRoadBound(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    AdmmData* const admm_data) {
  if (reference_line_info == nullptr || admm_data == nullptr) {
    return;
  }
  const auto& reference_line = reference_line_info->reference_line();
  double half_width = truck_config_.tractor_config().width() * 0.5;

  auto lead_ref_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  std::shared_ptr<ReferenceLineInfo> cur_reference_line_info = nullptr;
  bool using_lead_ref_line = false;
  if (lead_ref_line_info != nullptr &&
      reference_line_info->path_id() == lead_ref_line_info->path_id()) {
    using_lead_ref_line = true;
    cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
  }


  for (int i = 0; i <= horizon_; ++i) {
    pnc::Vec2d xy_point(admm_data->z_x[i](0), admm_data->z_x[i](1));
    pnc::SLPoint sl_point;
    if (!reference_line.XYToSL(xy_point, &sl_point)) {
      continue;
    }

    double left_width = 0.0;
    double right_width = 0.0;
    if (!reference_line.GetRoadWidth(sl_point.s(), &left_width, &right_width)) {
      continue;
    }

    if (using_lead_ref_line && cur_reference_line_info != nullptr) {
      double cur_left_width = 0.0;
      double cur_right_width = 0.0;
      if (cur_reference_line_info->reference_line().GetRoadWidth(
              sl_point.s(), &cur_left_width, &cur_right_width)) {
        pnc::PathPoint projection_point =
            reference_line_info->reference_line().GetReferencePoint(
                xy_point.x(), xy_point.y());
        pnc::Vec2d proj_xy(projection_point.x(), projection_point.y());
        pnc::SLPoint proj_on_cur_sl;
        if (cur_reference_line_info->reference_line().XYToSL(proj_xy,
                                                             &proj_on_cur_sl)) {
          double ref_line_offset_l = proj_on_cur_sl.l();
          // ADEBUG << "ConstraintProjection: Step " << i
          //        << ": ref_line_offset_l = " << ref_line_offset_l
          //        << ", cur_left_width = " << cur_left_width
          //        << ", cur_right_width = " << cur_right_width 
          //        << ", lead_left_width = " << left_width
          //        << ", lead_right_width = " << right_width;
          left_width = std::max(cur_left_width - ref_line_offset_l, left_width);
          right_width =
              std::max(cur_right_width + ref_line_offset_l, right_width);
        }
      }
    }
    // ADEBUG << "Final left_width = " << left_width
    //        << ", right_width = " << right_width;
    left_width = std::max(left_width, 4.0);
    right_width = std::max(right_width, 4.0);

    constexpr double kRoadBoundsLimitBuffer = 0.2;
    double max_l = left_width - half_width - kRoadBoundsLimitBuffer;
    double min_l = -right_width + half_width + kRoadBoundsLimitBuffer;

    if (max_l < min_l) {
      double mid = (max_l + min_l) * 0.5;
      max_l = mid;
      min_l = mid;
    }

    double constrained_l = pnc::Clamp(sl_point.l(), min_l, max_l);

    if (std::fabs(constrained_l - sl_point.l()) > 1e-4) {
      // ADEBUG << "ConstraintProjection: i = :" << i << ", Projected L from "
      //        << sl_point.l() << " to " << constrained_l << " at s "
      //        << sl_point.s() << ", min_l " << min_l << ", max_l " << max_l
      //        << ", xy_point:  " << xy_point.x() << ", " << xy_point.y();
      pnc::SLPoint new_sl;
      new_sl.set_s(sl_point.s());
      new_sl.set_l(constrained_l);
      pnc::Vec2d new_xy;
      if (reference_line.SLToXY(new_sl, &new_xy)) {
        admm_data->z_x[i](0) = new_xy.x();
        admm_data->z_x[i](1) = new_xy.y();
      }
    }
  }
}

bool ConstraintProjection::ProjectObstacles(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref, const std::vector<Position>& X_targets,
    AdmmData* const admm_data) {
  if (admm_data == nullptr || admm_data->z_x.size() != horizon_ + 1) {
    AERROR << "Invalid admm_data in ProjectObstacles.";
    return false;
  }
  if (config_.constraint_config().use_polygon_projection()) {
    return ProjectObstaclesPolygon(reference_line_info, X_ref, X_targets,
                                   admm_data);
  }
  Eigen::MatrixXd tx_ref(1, horizon_ + 1), ty_ref(1, horizon_ + 1),
      nx_ref(1, horizon_ + 1), ny_ref(1, horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    double theta = X_ref[i](2);
    tx_ref(0, i) = std::cos(theta);
    ty_ref(0, i) = std::sin(theta);
    nx_ref(0, i) = -ty_ref(0, i);
    ny_ref(0, i) = tx_ref(0, i);
  }

  // Calculate truck dimensions for dynamic projection
  double truck_length = truck_config_.tractor_config().length();
  // if (pnc::TruckStateProvider::is_trailer_jointed()) {
  //   truck_length = truck_config_.tractor_config().length() -
  //                  truck_config_.tractor_config().back_overhang_length() +
  //                  truck_config_.trailer_config().length() -
  //                  truck_config_.trailer_config().front_overhang_length();
  // }
  double truck_width = truck_config_.tractor_config().width();
  const double lon_safety_margin = config_.constraint_config().lon_safety_margin();
  const double lat_safety_margin = SpeedDependentLatMargin(X_ref[0](3));
  const double truck_l_half_default = 0.5 * truck_length + lon_safety_margin;
  const double truck_w_half_default = 0.5 * truck_width + lat_safety_margin;

  constexpr double kLonSafetyMarginOcc = 1.0;
  constexpr double kLatSafetyMarginOcc = 0.2;

  // Per-step per-direction extreme shift scalars along n_curr.
  // Using extrema (max/min) instead of accumulation avoids over-shifting when
  // multiple co-located obstacles are on the same side of the reference line:
  // N identical overlapping obstacles should produce the same shift as one.
  std::vector<double> t_pos_max(horizon_ + 1, 0.0);  // max t for left-evade (direction > 0)
  std::vector<double> t_neg_min(horizon_ + 1, 0.0);  // min t for right-evade (direction < 0)
  std::vector<Position> n_curr_arr(horizon_ + 1, Position::Zero());
  for (const auto& obs_ellipse : obstacle_ellipses_) {
    // Per-obstacle margins: OCC obstacles use dedicated (smaller) margins.
    // Computed as locals so they never leak into subsequent obstacles.
    const bool is_occ = obs_ellipse.obstacle_ptr != nullptr &&
                        obs_ellipse.obstacle_ptr->is_occ();
    const double truck_l_half =
        is_occ ? 0.5 * truck_length + kLonSafetyMarginOcc : truck_l_half_default;
    const double truck_w_half =
        is_occ ? 0.5 * truck_width + kLatSafetyMarginOcc : truck_w_half_default;
    double obs_a = obs_ellipse.a;
    double obs_b = obs_ellipse.b;
    if (obs_a < 1e-6 || obs_b < 1e-6) {
      continue;
    }
    // Determine which side of reference trajectory the obstacle is on, and
    // set target passing side
    DetermineObstaclePassDirection(reference_line_info, obs_ellipse, X_ref,
                                   tx_ref, ty_ref, truck_w_half);

    for (int i = 0; i <= horizon_; ++i) {
      // 1. Get ellipse parameters at step i
      Position center;
      center << obs_ellipse.prediction[i](0), obs_ellipse.prediction[i](1);
      double cos_theta = std::cos(obs_ellipse.prediction[i](2));
      double sin_theta = std::sin(obs_ellipse.prediction[i](2));

      Eigen::Matrix2d rotation;
      rotation << cos_theta, -sin_theta,
                  sin_theta,  cos_theta;

      // 2. Collision check using dual support-function tests (lateral + longitudinal).
      //
      // Background: the support function of an ellipse along a unit direction d is
      //   support(d) = max_{x in ellipse} d^T x = sqrt((d_local[0]*a)^2 + (d_local[1]*b)^2)
      // where d_local = R^T * d is d expressed in the ellipse's own frame.
      // This gives the exact half-width of the ellipse when projected onto d.
      //
      // We decompose the vehicle-obstacle gap into road-frame lateral (n_curr) and
      // longitudinal (t_curr) components and check each independently:
      //   - Lateral gap   > lat_support   + truck_w_half  => no lateral overlap
      //   - Longitudinal gap > longi_support + truck_l_half => no longitudinal overlap
      //
      // This replaces the previous Mahalanobis check on an angle-expanded ellipse
      // (a = obs_a + truck_l_half*|cos| + truck_w_half*|sin|), which mixed the two
      // dimensions and caused severe over-triggering for angled/perpendicular
      // obstacles (e.g. at delta_theta=90 deg, the expanded b-axis reached
      // truck_l_half + obs_b ~7 m, falsely flagging many longitudinally distant
      // time steps as collisions).
      Position n_curr;
      n_curr << nx_ref(0,i), ny_ref(0,i);
      if (n_curr.norm() < 1e-3) {
        n_curr << -sin_theta, cos_theta;
      }
      n_curr.normalize();

      Position t_curr;
      t_curr << tx_ref(0,i), ty_ref(0,i);
      t_curr.normalize();

      Position to_center = center - X_targets[i];

      // lat_support: half-width of the obstacle ellipse projected onto the road
      // normal (n_curr). Equals obs_a when the obstacle faces perpendicular to the
      // road, obs_b when parallel, and interpolates smoothly in between.
      Position n_local = rotation.transpose() * n_curr;
      double lat_support = std::sqrt(n_local(0) * n_local(0) * obs_a * obs_a +
                                     n_local(1) * n_local(1) * obs_b * obs_b);
      if (std::abs(n_curr.dot(to_center)) > lat_support + truck_w_half) {
        continue; // Lateral gap is sufficient; no collision in this direction
      }

      // longi_support: half-length of the obstacle ellipse projected onto the road
      // tangent (t_curr). Equals obs_a when the obstacle faces along the road,
      // obs_b when perpendicular, and interpolates smoothly in between.
      Position t_local = rotation.transpose() * t_curr;
      double longi_support = std::sqrt(t_local(0) * t_local(0) * obs_a * obs_a +
                                       t_local(1) * t_local(1) * obs_b * obs_b);
      if (std::abs(t_curr.dot(to_center)) > longi_support + truck_l_half) {
        continue; // Longitudinal gap is sufficient; no collision in this direction
      }

      if (target_directions_.find(obs_ellipse.obstacle_ptr->id()) == 
          target_directions_.end()) {
        continue;
      }

      // 4. Compute the required lateral shift to move the vehicle just outside
      // the obstacle + safety margin.
      //
      // Formula:  t = dot(center - p_i, n_curr) + d * (lat_support + truck_w_half)
      //
      //   dot(center - p_i, n_curr)  -- signed lateral distance from vehicle to
      //                                 obstacle center along n_curr (positive = left)
      //   lat_support                -- half-width of obstacle ellipse along n_curr
      //                                 (already computed above, reused here)
      //   truck_w_half               -- vehicle half-width + lateral safety margin
      //   d = +1 / -1                -- evade left / right per target_directions_
      //
      // n_curr, n_local, lat_support and to_center are reused from the collision
      // check above; no redundant computation.
      double center_proj = n_curr.dot(to_center);
      double direction_sign =
          (target_directions_[obs_ellipse.obstacle_ptr->id()] > 0) ? 1.0 : -1.0;
      double t_selected = center_proj + direction_sign * (lat_support + truck_w_half);

      // Store n_curr for this step (shared across all obstacles at step i)
      if (n_curr_arr[i].norm() < 1e-6) {
        n_curr_arr[i] = n_curr;
      }
      // Track per-direction extrema so that N co-located same-side obstacles
      // produce the same shift as a single obstacle (not N× accumulation).
      if (target_directions_[obs_ellipse.obstacle_ptr->id()] > 0) {
        t_pos_max[i] = std::max(t_pos_max[i], t_selected);
      } else {
        t_neg_min[i] = std::min(t_neg_min[i], t_selected);
      }
      // ADEBUG << "Step " << i << ": t_selected=" << t_selected
      //        << " (center_proj=" << center_proj
      //        << ", lat_support=" << lat_support
      //        << ") for obstacle " << obs_ellipse.obstacle_ptr->id()
      //        << " (direction=" << direction_sign << ")";
    }
  }
  for (int i = 0; i <= horizon_; ++i) {
    // Combine left and right extrema: each is 0 when no obstacle triggered that side
    double t_total = t_pos_max[i] + t_neg_min[i];
    Position new_pos = X_targets[i] + t_total * n_curr_arr[i];
    admm_data->z_x[i](0) = new_pos(0);
    admm_data->z_x[i](1) = new_pos(1);
  }

  return true;
}

bool ConstraintProjection::GenerateObstacleEllipse(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (frame == nullptr) {
    return false;
  }
  target_directions_.clear();
  obstacle_ellipses_.clear();

  constexpr double kMinVehicleLengtn = 4.5;
  constexpr double kMinVehicleWidth = 1.8;

  const auto& cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (cur_ref_line_info == nullptr) {
    return false;
  }
  const auto& obstacles =
      cur_ref_line_info->path_decision()->obstacles().Items();
  for (const auto& obs_ptr : obstacles) {
    if (obs_ptr == nullptr || obs_ptr->is_virtual()) {
      continue;
    }

    // need to refine the obstacle filtering logic
    // trick for prediction uncertainty
    SLBoundary sl_boundary = obs_ptr->sl_boundary();
    bool is_in_current_lane =
        cur_ref_line_info->reference_line().IsCompletelyInsideLane(sl_boundary,
                                                                   0.8);
    if (cur_ref_line_info->reference_line().id() ==
        reference_line_info->reference_line().id()) {
      if (sl_boundary.end_s() <
          cur_ref_line_info->tractor_sl_boundary().start_s()) {
        ADEBUG << "obstacle[" << obs_ptr->id() << "] is behind ego, skip";
        continue;
      }
    } else {
      if (is_in_current_lane &&
          sl_boundary.end_s() <
              cur_ref_line_info->tractor_sl_boundary().start_s()) {
        ADEBUG << "obstacle[" << obs_ptr->id() << "] is behind ego, skip";
        continue;
      }
    }
    if ((cur_ref_line_info->tractor_sl_boundary().start_l() - sl_boundary.end_l() > 4.0 ||
         sl_boundary.start_l() - cur_ref_line_info->tractor_sl_boundary().end_l() > 4.0) &&
        !is_in_current_lane) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is far from ego laterally, skip";
      continue;
    }

    if (!obs_ptr->is_static() &&
        sl_boundary.end_s() <
            cur_ref_line_info->tractor_sl_boundary().end_s() &&
        (cur_ref_line_info->tractor_sl_boundary().start_l() -
                 sl_boundary.end_l() > 2.0 ||
         sl_boundary.start_l() -
                 cur_ref_line_info->tractor_sl_boundary().end_l() >  2.0)) {
      continue;
    }

    // oncoming obst
    if (obs_ptr->speed() *
            cos(obs_ptr->perception_obstacle().heading()) <
        -1.0) {
      if (obs_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE &&
          obs_ptr->perception_obstacle().position().x() >=
              FLAGS_longitudinal_range_oncoming_vehicle) {
        ADEBUG << "obstacle is oncoming vehicle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      } else if (obs_ptr->perception_obstacle().type() ==
                     pnc::PerceptionObstacle::BICYCLE &&
                 obs_ptr->perception_obstacle().position().x() >=
                     (FLAGS_longitudinal_range_oncoming_vehicle / 2)) {
        ADEBUG << "obstacle is oncoming bicycle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      }
    }

    ObstacleEllipse obs_ellipse;
    obs_ellipse.obstacle_ptr = obs_ptr;
    
    double obst_length = obs_ptr->perception_obstacle().length();
    double obst_width = obs_ptr->perception_obstacle().width();

    if (obs_ptr->perception_obstacle().type() ==
        pnc::PerceptionObstacle::VEHICLE) {
      // trick for prediction uncertainty
      obst_length = std::max(obst_length, kMinVehicleLengtn);
      obst_width = std::max(obst_width, kMinVehicleWidth);
    }
    obs_ellipse.a = 0.5 * obst_length;
    obs_ellipse.b = 0.5 * obst_width;
    // ADEBUG << "Obstacle ID: " << obs_ellipse.obstacle_ptr->id()
    //        << ", length: " << obst_length << ", width: " << obst_width
    //        << ", a: " << obs_ellipse.a << ", b: " << obs_ellipse.b
    //        << ", theta: " << obs_ptr->perception_obstacle().heading();

    for (int i = 0; i <= horizon_; ++i) {
      State pred_state;
      double time = i * dt_;
      if (time > horizon_ * dt_ * 0.7) {
        // trick for prediction uncertainty
        time = horizon_ * dt_ * 0.7;  // Cap prediction time to reduce uncertainty in far future
      }
      const pnc::TrajectoryPoint point = obs_ptr->GetPointAtTime(time);
      pred_state << point.path_point().x(),
                    point.path_point().y(),
                    point.path_point().theta(),
                    point.v();
      obs_ellipse.prediction.emplace_back(pred_state);
    }
    // ADEBUG << "Generated ellipse for obstacle " << obs_ellipse.obstacle_ptr->id()
    //        << " with a: " << obs_ellipse.a << ", b: " << obs_ellipse.b;
    obstacle_ellipses_.push_back(obs_ellipse);
  }

  return true;
}

bool ConstraintProjection::GenerateObstacleEllipsePlatoon(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (frame == nullptr) {
    return false;
  }
  target_directions_.clear();
  obstacle_ellipses_.clear();

  constexpr double kMinVehicleLengtn = 4.5;
  constexpr double kMinVehicleWidth = 1.8;

  if (reference_line_info == nullptr) {
    return false;
  }
  const auto& obstacles =
      reference_line_info->path_decision()->obstacles().Items();
  // double ego_start_s = reference_line_info->trailer_sl_boundary_vailed() ?
  //                        reference_line_info->trailer_sl_boundary().start_s() :
  //                        reference_line_info->tractor_sl_boundary().start_s();
  double ego_start_s = reference_line_info->tractor_sl_boundary().start_s();
  for (const auto& obs_ptr : obstacles) {
    if (obs_ptr == nullptr || obs_ptr->is_virtual()) {
      continue;
    }

    if (obs_ptr->is_occ()) {
      if (obs_ptr->is_lead_vehicle() || !obs_ptr->is_static()) {
        continue;
      }
      if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE) {
        continue;
      }
    }

    // need to refine the obstacle filtering logic
    // trick for prediction uncertainty
    SLBoundary sl_boundary = obs_ptr->sl_boundary();
    bool is_in_current_lane =
        reference_line_info->reference_line().IsCompletelyInsideLane(
            sl_boundary, 1.2);

    if (sl_boundary.end_s() < ego_start_s) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is behind ego, skip";
      continue;
    }
    if (is_in_current_lane) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is in current lane, skip";
      continue;
    }
    ADEBUG << "obstacle[" << obs_ptr->id()
           << "], has_follow: " << obs_ptr->longitudinal_decision().has_follow()
           << ", has_stop: " << obs_ptr->longitudinal_decision().has_stop()
           << ", has_ignore: " << obs_ptr->longitudinal_decision().has_ignore();
    if (obs_ptr->longitudinal_decision().has_stop() ||
        obs_ptr->longitudinal_decision().has_ignore()) {
      ADEBUG << "obstacle[" << obs_ptr->id() << "] is stopped/ignored, skip";
      continue;
    }
    if (obs_ptr->longitudinal_decision().has_follow() &&
        sl_boundary.start_s() >
            reference_line_info->tractor_sl_boundary().end_s() &&
        (sl_boundary.start_l() < 1.5 && sl_boundary.end_l() > -1.5)) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is followed and in front of ego, skip";
      continue;
    }

    if ((reference_line_info->tractor_sl_boundary().start_l() -
                 sl_boundary.end_l() >
             4.0 ||
         sl_boundary.start_l() -
                 reference_line_info->tractor_sl_boundary().end_l() >
             4.0) &&
        !is_in_current_lane) {
      ADEBUG << "obstacle[" << obs_ptr->id()
             << "] is far from ego laterally, skip";
      continue;
    }

    if (!obs_ptr->is_static() &&
        sl_boundary.end_s() <
            reference_line_info->tractor_sl_boundary().end_s() &&
        (reference_line_info->tractor_sl_boundary().start_l() -
                 sl_boundary.end_l() >
             2.0 ||
         sl_boundary.start_l() -
                 reference_line_info->tractor_sl_boundary().end_l() >
             2.0)) {
      continue;
    }

    // oncoming obst
    if (obs_ptr->speed() * cos(obs_ptr->perception_obstacle().heading()) <
        -1.0) {
      if (obs_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE &&
          obs_ptr->perception_obstacle().position().x() >=
              FLAGS_longitudinal_range_oncoming_vehicle) {
        ADEBUG << "obstacle is oncoming vehicle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      } else if (obs_ptr->perception_obstacle().type() ==
                     pnc::PerceptionObstacle::BICYCLE &&
                 obs_ptr->perception_obstacle().position().x() >=
                     (FLAGS_longitudinal_range_oncoming_vehicle / 2)) {
        ADEBUG << "obstacle is oncoming bicycle, x: "
               << obs_ptr->perception_obstacle().position().x();
        continue;
      }
    }

    ObstacleEllipse obs_ellipse;
    obs_ellipse.obstacle_ptr = obs_ptr;

    double obst_length = obs_ptr->perception_obstacle().length();
    double obst_width = obs_ptr->perception_obstacle().width();

    if (obs_ptr->perception_obstacle().type() ==
        pnc::PerceptionObstacle::VEHICLE) {
      // trick for prediction uncertainty
      obst_length = std::max(obst_length, kMinVehicleLengtn);
      obst_width = std::max(obst_width, kMinVehicleWidth);
    }
    obs_ellipse.a = 0.5 * obst_length;
    obs_ellipse.b = 0.5 * obst_width;
    // ADEBUG << "Obstacle ID: " << obs_ellipse.obstacle_ptr->id()
    //        << ", length: " << obst_length << ", width: " << obst_width
    //        << ", a: " << obs_ellipse.a << ", b: " << obs_ellipse.b
    //        << ", theta: " << obs_ptr->perception_obstacle().heading();

    for (int i = 0; i <= horizon_; ++i) {
      State pred_state;
      double time = i * dt_;
      if (time > horizon_ * dt_ * 0.7) {
        // trick for prediction uncertainty
        time = horizon_ * dt_ *
               0.7;  // Cap prediction time to reduce uncertainty in far future
      }
      const pnc::TrajectoryPoint point = obs_ptr->GetPointAtTime(time);
      pred_state << point.path_point().x(), point.path_point().y(),
          point.path_point().theta(), point.v();
      obs_ellipse.prediction.emplace_back(pred_state);
    }
    // ADEBUG << "Generated ellipse for obstacle " <<
    // obs_ellipse.obstacle_ptr->id()
    //        << " with a: " << obs_ellipse.a << ", b: " << obs_ellipse.b;
    obstacle_ellipses_.push_back(obs_ellipse);
  }

  return true;
}

void ConstraintProjection::DetermineObstaclePassDirection(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const ObstacleEllipse& obs, const std::vector<State>& X_ref,
    const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref,
    double truck_width_half) {
  if (target_directions_.find(obs.obstacle_ptr->id()) !=
      target_directions_.end()) {
    // ADEBUG << "Obstacle " << obs.obstacle_ptr->id()
    //        << " already has target direction: "
    //        << target_directions_[obs.obstacle_ptr->id()];
    return;
  }
  Position obs_center;
  obs_center << obs.prediction[0](0), obs.prediction[0](1);

  constexpr double min_dist_threshold = 20.0;
  int closest_idx = 0;
  double min_dist = std::numeric_limits<double>::infinity();
  for (int j = 0; j <= horizon_; ++j) {
    Position ref_pt_j = X_ref[j].head<2>();
    double dist = (ref_pt_j - obs_center).norm();
    if (dist < min_dist) {
      min_dist = dist;
      closest_idx = j;
    }
  }
  if (closest_idx == X_ref.size() - 1 && min_dist > min_dist_threshold) {
    return;
  }

  // Get tangent direction and vector to obstacle at closest point
  Position ref_pt = X_ref[closest_idx].head<2>();
  Position ref_to_obs = obs_center - ref_pt;

  double tx_tangent = tx_ref(0, closest_idx);
  double ty_tangent = ty_ref(0, closest_idx);

  // Cross product to determine side: >0 left (evade right), <0 right (evade left)
  double cross_val = tx_tangent * ref_to_obs(1) - ty_tangent * ref_to_obs(0);

  double direction = 0.0;
  if (cross_val > 0) {
    direction = -1.0;  // Obstacle on left, evade right
  } else {
    direction = 1.0;  // Obstacle on right, evade left
  }

  double left_road_width = 0.0;
  double right_road_width = 0.0;
  pnc::Vec2d obs_point(obs_center(0), obs_center(1));
  pnc::SLPoint obs_sl;
  reference_line_info->reference_line().XYToSL(obs_point, &obs_sl);
  reference_line_info->reference_line().GetRoadWidth(
      obs_sl.s(), &left_road_width, &right_road_width);
  auto obs_on_ref_line =
      reference_line_info->path_decision()->Find(obs.obstacle_ptr->id());
  if (obs_on_ref_line == nullptr) {
    return;
  }
  SLBoundary sl_boundary = obs_on_ref_line->sl_boundary();
  // ADEBUG << "Obstacle " << obs.obstacle_ptr->id()
  //        << " SL Boundary: [" << sl_boundary.start_l() << ", " <<
  //        sl_boundary.end_l()
  //        << "], Road Widths: Left=" << left_road_width
  //        << ", Right=" << right_road_width;

  // Check road boundaries and adjust direction if needed
  if (direction > 0.0 &&
      sl_boundary.end_l() + truck_width_half > left_road_width) {
    direction = -1.0;
  } else if (direction < 0.0 &&
             sl_boundary.start_l() - truck_width_half < -right_road_width) {
    direction = 1.0;
  }

  target_directions_[obs.obstacle_ptr->id()] = direction;

  // ADEBUG << "Obstacle " << obs.obstacle_ptr->id()
  //        << " target direction: " << target_directions_[obs.obstacle_ptr->id()];
}

void ConstraintProjection::ProjectThetaAndVelocity(
    const std::vector<State>& X_ref,
    AdmmData* const admm_data) {
  if (admm_data == nullptr || X_ref.size() != horizon_ + 1) {
    return;
  }

  // Velocity constraints
  double v_min = 0.0;
  double v_max = 30.0;

  // Heading constraints
  constexpr double kMaxThetaDeviation = M_PI / 10.0;
  // Base rate limit per step. The actual limit is dynamically raised to at
  // least 1.2x the reference's own heading change rate, so that z_x[theta] can
  // always track curves without falling behind and causing lambda divergence.
  constexpr double kAyLimit = 2.0; // m/s2
  double theta_delta_base =
      kAyLimit / (X_ref[0](3) > 3.0 ? X_ref[0](3) : 1.0) * config_.time_step();
  // ADEBUG << "Theta delta base limit: " << theta_delta_base;

  for (int i = 0; i <= horizon_; ++i) {
    // 1. Velocity projection: clamp to [v_min, v_max]
    double v_target = admm_data->z_x[i](3);
    admm_data->z_x[i](3) = pnc::Clamp(v_target, v_min, v_max);

    // 2. Heading projection
    double theta_target = admm_data->z_x[i](2);
    double theta_ref = X_ref[i](2);
    
    // Limit deviation from reference trajectory
    double theta_diff = pnc::AngleDiff(theta_ref, theta_target);
    if (std::abs(theta_diff) > kMaxThetaDeviation) {
      double sign = (theta_diff > 0) ? 1.0 : -1.0;
      theta_target = pnc::NormalizeAngle(theta_ref + sign * kMaxThetaDeviation);
    }

    // Limit rate of change between consecutive points.
    // The effective limit is the larger of the base limit and 1.2x the reference
    // heading change rate at this step, ensuring z_x[theta] can always follow
    // the curvature of the reference without lagging (which would otherwise
    // cause lambda_x[theta] to diverge in sharp turns).ise
    // cause lambda_x[theta] to diverge in sharp turns).
    if (i > 0) {
      double ref_delta =
          std::abs(pnc::AngleDiff(X_ref[i - 1](2), X_ref[i](2)));
      double theta_delta_limit = std::max(theta_delta_base, ref_delta * 1.2);
      double theta_prev = admm_data->z_x[i - 1](2);
      double delta_theta = pnc::AngleDiff(theta_prev, theta_target);
      if (std::abs(delta_theta) > theta_delta_limit) {
        double sign = (delta_theta > 0) ? 1.0 : -1.0;
        theta_target = pnc::NormalizeAngle(theta_prev + sign * theta_delta_limit);
      }
    }

    admm_data->z_x[i](2) = pnc::NormalizeAngle(theta_target);
  }
}

double ConstraintProjection::SpeedDependentLatMargin(double ego_speed) const {
  const double base = config_.constraint_config().lat_safety_margin();
  constexpr double v_low = 30.0 / 3.6;
  constexpr double v_high = 60.0 / 3.6;
  constexpr double kExtra = 0.4;  // extra margin at/above v_high
  if (ego_speed <= v_low) {
    return base;
  }
  if (ego_speed >= v_high) {
    return base + kExtra;
  }
  return base + (ego_speed - v_low) / (v_high - v_low) * kExtra;
}

void ConstraintProjection::BuildCollisionPolygons(
    const std::vector<State>& X_ref) {
  if (!config_.constraint_config().use_polygon_projection()) {
    return;
  }
  if (static_cast<int>(X_ref.size()) != horizon_ + 1) {
    AERROR << "BuildCollisionPolygons: X_ref size mismatch, expected "
           << horizon_ + 1 << " got " << X_ref.size();
    return;
  }

  const double half_len_base = 0.5 * truck_config_.tractor_config().length();
  const double half_wid_base = 0.5 * truck_config_.tractor_config().width();
  const double lon_margin = config_.constraint_config().lon_safety_margin();
  const double lat_margin = SpeedDependentLatMargin(X_ref[0](3));
  const double center_offset = truck_config_.tractor_config().rear_axle_to_center();
  constexpr double kLonSafetyMarginOcc = 1.0;
  constexpr double kLatSafetyMarginOcc = 0.2;

  for (auto& obs : obstacle_ellipses_) {
    obs.collision_polys.assign(horizon_ + 1, ConvexCollisionPoly());
    if (obs.obstacle_ptr == nullptr) {
      continue;
    }
    const bool is_occ = obs.obstacle_ptr->is_occ();
    const double ego_l_half =
        half_len_base + (is_occ ? kLonSafetyMarginOcc : lon_margin);
    const double ego_w_half =
        half_wid_base + (is_occ ? kLatSafetyMarginOcc : lat_margin);

    // OCC obstacles are static: take the world-fixed perception polygon once.
    // It is already convex and CCW-ordered, so hull only as a non-convex
    // fallback (keeps the convex-only Minkowski from getting a bad input).
    std::vector<PolyPoint> occ_hull;
    if (is_occ) {
      pnc::Polygon2d poly = obs.obstacle_ptr->polygon();
      if (poly.num_of_corners() >= 3 &&
          (poly.is_convex() || poly.ComputeConvexHull())) {
        for (const auto& c : poly.corners()) {
          occ_hull.emplace_back(c.x(), c.y());
        }
      }
    }
    const bool use_hull = occ_hull.size() >= 3;
    // obs.a / obs.b are half-length / half-width of the (already enlarged)
    // obstacle bounding box computed in GenerateObstacleEllipse[Platoon].
    const double obs_l_half = obs.a;
    const double obs_w_half = obs.b;
    if (!use_hull && (obs_l_half < 1e-6 || obs_w_half < 1e-6)) {
      continue;
    }

    for (int i = 0; i <= horizon_; ++i) {
      const std::vector<PolyPoint> ego = BuildReflectedEgoFootprint(
          X_ref[i](2), ego_l_half, ego_w_half, center_offset);
      if (use_hull) {
        obs.collision_polys[i] = MinkowskiSumConvex(occ_hull, ego);
      } else {
        const std::vector<PolyPoint> obs_corners = BuildBoxCorners(
            obs.prediction[i](0), obs.prediction[i](1), obs.prediction[i](2),
            obs_l_half, obs_w_half);
        obs.collision_polys[i] = MinkowskiSumConvex(obs_corners, ego);
      }
    }
  }
}

bool ConstraintProjection::ProjectObstaclesPolygon(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref, const std::vector<Position>& X_targets,
    AdmmData* const admm_data) {
  // Road-frame tangent/normal per step (same convention as the legacy path).
  Eigen::MatrixXd tx_ref(1, horizon_ + 1), ty_ref(1, horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    const double theta = X_ref[i](2);
    tx_ref(0, i) = std::cos(theta);
    ty_ref(0, i) = std::sin(theta);
  }

  const double truck_w_half =
      0.5 * truck_config_.tractor_config().width() + SpeedDependentLatMargin(X_ref[0](3));

  // Per-step per-direction extreme shift scalars along n_curr (extrema, not
  // accumulation, so N co-located same-side obstacles == one obstacle).
  std::vector<double> t_pos_max(horizon_ + 1, 0.0);
  std::vector<double> t_neg_min(horizon_ + 1, 0.0);
  std::vector<Position> n_curr_arr(horizon_ + 1, Position::Zero());

  for (const auto& obs : obstacle_ellipses_) {
    if (obs.obstacle_ptr == nullptr ||
        static_cast<int>(obs.collision_polys.size()) != horizon_ + 1) {
      continue;
    }
    // Decide (and cache) which side to evade this obstacle. truck_w_half is used
    // only for the road-boundary feasibility check inside, matching legacy.
    DetermineObstaclePassDirection(reference_line_info, obs, X_ref, tx_ref,
                                   ty_ref, truck_w_half);
    auto dir_it = target_directions_.find(obs.obstacle_ptr->id());
    if (dir_it == target_directions_.end()) {
      continue;
    }
    const double direction_sign = (dir_it->second > 0) ? 1.0 : -1.0;

    for (int i = 0; i <= horizon_; ++i) {
      const ConvexCollisionPoly& poly = obs.collision_polys[i];
      if (!poly.valid) {
        continue;
      }
      const Position& p = X_targets[i];
      if (!poly.Contains(p)) {
        continue;  // ego centroid not inside collision polygon => no conflict
      }

      // Road normal at step i (fallback to obstacle-heading normal if degenerate).
      Position n_curr(-ty_ref(0, i), tx_ref(0, i));
      if (n_curr.norm() < 1e-3) {
        const double ot = obs.prediction[i](2);
        n_curr << -std::sin(ot), std::cos(ot);
      }
      n_curr.normalize();

      // Ray from centroid along the chosen evade direction to the boundary.
      const Position ray = direction_sign * n_curr;
      const double t_exit = poly.RayExitDistance(p, ray);
      if (t_exit <= 0.0) {
        continue;
      }
      const double t_selected = direction_sign * t_exit;

      if (n_curr_arr[i].norm() < 1e-6) {
        n_curr_arr[i] = n_curr;
      }
      if (direction_sign > 0) {
        t_pos_max[i] = std::max(t_pos_max[i], t_selected);
      } else {
        t_neg_min[i] = std::min(t_neg_min[i], t_selected);
      }
    }
  }

  for (int i = 0; i <= horizon_; ++i) {
    const double t_total = t_pos_max[i] + t_neg_min[i];
    const Position new_pos = X_targets[i] + t_total * n_curr_arr[i];
    admm_data->z_x[i](0) = new_pos(0);
    admm_data->z_x[i](1) = new_pos(1);
  }
  return true;
}

}  // namespace planning
}  // namespace deepway
