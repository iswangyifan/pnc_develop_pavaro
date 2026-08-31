/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// eaes_controller.cc
#include "eaes_controller.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "perception_obstacle.pb.h"

namespace deepway {
namespace safety {

// Initialize the controller: load configuration file, initialize core
// algorithm, Kalman filter, and state memory
bool EaesController::Init(const std::string& proto_config_file_path) {
  // From proto file load SafetyConfig configuration
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path, &config_)) {
    AERROR << "eAES init error. ";
    return false;
  }

  task_period_s_ = 1.0f / static_cast<float>(FLAGS_safety_loop_rate); // Calculate task period
  AINFO << "eAES task_period_s= " << task_period_s_;

  // Initialize core algorithm (load calibration parameters, PID, etc.)
  algorithm_.Init(config_);

  // Initialize the Kalman filter in the state memory (yaw rate,
  // longitudinal/lateral acceleration)
  state_.InitKalman();

  AINFO << "eAES init success. ";
  return true;
}

void EaesController::Reset() {
  aes_output.Reset();
  algorithm_.Reset();
  state_ = AESStateMemory();
  state_.InitKalman();
  hand_torque_cnt = 0;
  memset(lane_line_invalid_cnt_, 0, sizeof(lane_line_invalid_cnt_));
  memset(lane_line_backup_, 0, sizeof(lane_line_backup_));
  fusion0_tracked_perc_id_ = -1;
  fusion0_center_offset_valid_ = false;
  fusion0_center_offset_x_ = 0.0f;
  fusion0_center_offset_y_ = 0.0f;
}

// Main processing function: called every cycle, completes data conversion,
// algorithm execution, and result output.
bool EaesController::Process(const LocalView& local_view,
                             const pnc::SafetyOutput& lon_safety_output,
                             pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  AINFO << "eaes_sequence number: " << safety->header().sequence_num();
  AINFO << "eAES process. ";

  if (!local_view_.em_lanes->has_header()) {
    AERROR << "Check EmLine FAILED.";
    return false;
  }

  if (!local_view_.safety_related_obstacles->has_header()) {
    AERROR << "Check RelatedObstacles FAILED.";
    return false;
  }

  ConvertLocalViewToAESContext(lon_safety_output);

  int eaes_switch = GetEAESSwitch();
  bool fault_flg = GetFaultFlag();
  bool inhibit_flg = GetInhibitFlag(host_, lanes_, state_, task_period_s_);

  if (eaes_switch == 0) {
    AINFO << "eAES switch is OFF";
    return true;
  }

  if (eaes_switch != 1) {
    AERROR << "eAES switch invalid value: " << eaes_switch;
    return false;
  }
  AINFO << "eAES switch is ON, running algorithm";

  if (inhibit_flg || fault_flg) {
    aes_output.Reset();
    algorithm_.Reset();
    state_ = AESStateMemory();
    if (inhibit_flg){
      AWARN << "eAES inhibit state=" << inhibit_flg;
      return true;
    }else{
      AWARN << "eAES fault state=" << fault_flg;
      return false;
    }
  }
  if (local_view_.control_command &&
      local_view_.control_command->has_debug() &&
      local_view_.control_command->debug().has_lateral_debug()) {
    state_.steering_offset_deg = static_cast<float>(
        local_view_.control_command->debug().lateral_debug().steering_offset());
  } else {
    // 保持上一帧 offset，避免 control debug 短暂丢失时加/减偏跳变
    AWARN << "control_command debug not available, keep last steering_offset_deg="
          << state_.steering_offset_deg;
  }

  EaesController::Display();

  algorithm_.Run(inhibit_flg, fault_flg, host_, lanes_, objects_, state_,
                 plan_, aes_output, lon_safety_output,
                 local_view_.occ_obstacles, safety, task_period_s_);

  safety->set_emergency_steering_required(aes_output.emergency_steering_required);
  safety->set_steering(aes_output.steering_angle_deg);
  safety->set_steering_rate(aes_output.steering_rate_dps);
  safety->set_steering_isvalid(aes_output.steering_valid);
  safety->set_emergency_brake_required(aes_output.emergency_brake_required);
  safety->set_decelerate(aes_output.brake_deceleration_mps2);
  safety->set_decelerate_isvalid(aes_output.decelerate_isvalid);

  if (aes_output.emergency_steering_required || aes_output.emergency_brake_required) {
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_risk_type(pnc::SafetyOutput::AES_LON_RISK);
  }

  if (!FLAGS_aes_allow_steering) {
      safety->set_emergency_steering_required(false);
      safety->set_steering(0.0f);
      safety->set_steering_rate(0.0f);
      safety->set_steering_isvalid(false);
      // safety->set_emergency_brake_required(false);
      // safety->set_decelerate(0.0f);
      // safety->set_decelerate_isvalid(false);
  }

  if (FLAGS_aes_fusion0_perception_debug_mode) {
    const auto& fusion0 = objects_.fusion[0];
    const bool fusion0_valid = (fusion0.Type != AES_TargetType::kUnknown);
    // New fusion0 lock: update tracked perception id.
    if (fusion0_valid) {
      const int new_id = static_cast<int>(fusion0.ID) - 10000;
      if (new_id != fusion0_tracked_perc_id_) {
        fusion0_tracked_perc_id_ = new_id;
        fusion0_center_offset_valid_ = false;
        fusion0_center_offset_x_ = 0.0f;
        fusion0_center_offset_y_ = 0.0f;
      }
    }
    // Prefer safety_related (same source as fusion0); prediction is fallback.
    if (fusion0_tracked_perc_id_ >= 0) {
      const deepway::pnc::PerceptionObstacle* perc_ptr = nullptr;
      bool perc_from_safety_related = false;
      if (local_view_.safety_related_obstacles != nullptr) {
        for (const auto& obs :
             local_view_.safety_related_obstacles->perception_obstacle()) {
          if (obs.id() == fusion0_tracked_perc_id_) {
            perc_ptr = &obs;
            perc_from_safety_related = true;
            break;
          }
        }
      }
      if (perc_ptr == nullptr && local_view_.prediction_obstacles != nullptr) {
        for (const auto& pred_obs :
             local_view_.prediction_obstacles->prediction_obstacle()) {
          if (!pred_obs.has_perception_obstacle()) {
            continue;
          }
          const auto& perc = pred_obs.perception_obstacle();
          if (perc.id() == fusion0_tracked_perc_id_) {
            perc_ptr = &perc;
            break;
          }
        }
      }
      if (perc_ptr != nullptr) {
        const auto& perc = *perc_ptr;
        const float perc_x = static_cast<float>(perc.position().x());
        const float perc_y = static_cast<float>(perc.position().y());
        // safety_related.position() is rear-bumper; prediction is already center.
        float perc_center_x = perc_x;
        float perc_center_y = perc_y;
        if (perc_from_safety_related) {
          const float half_len = static_cast<float>(perc.length()) * 0.5f;
          const float heading = static_cast<float>(perc.heading());
          perc_center_x += half_len * cosf(heading);
          perc_center_y += half_len * sinf(heading);
        }
        float center_x = perc_center_x;
        float center_y = perc_center_y;
        float box_length = static_cast<float>(perc.length());
        float box_width = static_cast<float>(perc.width());
        float box_heading = static_cast<float>(perc.heading());
        if (fusion0_valid) {
          center_x = fusion0.PosnX;
          center_y = fusion0.PosnY;
          fusion0_center_offset_x_ = center_x - perc_center_x;
          fusion0_center_offset_y_ = center_y - perc_center_y;
          fusion0_center_offset_valid_ = true;
          box_length = fusion0.Length;
          box_width = fusion0.Width;
          box_heading = fusion0.Angle;
        } else if (fusion0_center_offset_valid_) {
          center_x = perc_center_x + fusion0_center_offset_x_;
          center_y = perc_center_y + fusion0_center_offset_y_;
        }
        auto* debug = safety->mutable_safety_control_debug();
        debug->set_reserved_1(center_x);
        debug->set_reserved_2(center_y);
        debug->set_reserved_3(box_length);
        debug->set_reserved_4(box_width);
        debug->set_reserved_5(box_heading);
        debug->set_reserved_6(5.0);
        AINFO << "eAES desplay: id=" << fusion0_tracked_perc_id_
              << ", center_xy=(" << center_x << "," << center_y
              << "), fusion0_xy=(" << fusion0.PosnX << "," << fusion0.PosnY
              << "), perc_xy=(" << perc_x << "," << perc_y
              << "), offset_xy=(" << fusion0_center_offset_x_ << ","
              << fusion0_center_offset_y_
              << "), length=" << box_length
              << ", width=" << box_width
              << ", heading=" << box_heading
              << ", valid=" << fusion0_valid;
      } else {
        fusion0_tracked_perc_id_ = -1;
        fusion0_center_offset_valid_ = false;
        fusion0_center_offset_x_ = 0.0f;
        fusion0_center_offset_y_ = 0.0f;
        AINFO << "eAES fusion0 perception: tracked target lost";
      }
    }
  }

  AINFO << "eAES process finished. steering_angle=" << aes_output.steering_angle_deg
        << ", steering_rate=" << aes_output.steering_rate_dps
        << ", aes_active=" << aes_output.emergency_steering_required
        << ", brake_active=" << aes_output.emergency_brake_required;

  return true;
}

// Convert the perception/localization/chassis data in LocalView to the AES
// internal data structure.
void EaesController::ConvertLocalViewToAESContext(const pnc::SafetyOutput& lon_safety_output) {
  // ========== 1. Host vehicle status ==========
  auto loc = local_view_.localization;
  auto chassis = local_view_.chassis_info;
  auto tractor = pnc::TruckConfigProvider::GetConfig();
  host_.speed_mps = static_cast<float>(loc->linear_velocity().x());
  host_.abs_heading =  static_cast<float>(loc->heading());
  host_.heading = 
      static_cast<float>(atan2(loc->linear_velocity().y(), loc->linear_velocity().x()));
  float raw_yaw_rate = static_cast<float>(loc->angular_velocity().z());
  float raw_long_accel = static_cast<float>(loc->linear_acceleration().x());
  float raw_lat_accel = static_cast<float>(loc->linear_acceleration().y());
  float raw_steer_angle =
      static_cast<float>(chassis->steer_info().steer_angle_actual()) *
      RAD_TO_DEG_F;
  float raw_steer_angle_speed =
      static_cast<float>(chassis->steer_info().steer_angle_speed()) *
      DEG_TO_RAD_F;
  host_.hand_torque_nm = static_cast<float>(chassis->steer_info().steer_torque());
  host_.emergency_light_signal =
      static_cast<bool>(chassis->vehicle_body_info().emergency_light_signal());
  host_.turn_left_light_signal =
      static_cast<bool>(chassis->vehicle_body_info().left_turn_signal());
  host_.turn_right_light_signal =
      static_cast<bool>(chassis->vehicle_body_info().right_turn_signal());

  host_.yaw_rate_rps = state_.yaw_kf.Update(raw_yaw_rate);
  host_.long_accel_mps2 = state_.lon_acc_kf.Update(raw_long_accel);
  host_.lat_accel_mps2 = state_.lat_acc_kf.Update(raw_lat_accel);
  const float tau_angle = 0.1f;
  const float tau_speed = 0.15f;
  MathUtils::LowPassFilter(raw_steer_angle, host_.steer_angle_deg, tau_angle,
                           task_period_s_);
  MathUtils::LowPassFilter(raw_steer_angle_speed, host_.steer_angle_speed_dps,
                           tau_speed, task_period_s_);

  // ========== 2. Chassis information ==========
  host_.lf_wheel_speed_kph = host_.speed_mps * 3.6f;
  host_.lr_wheel_speed_kph = host_.speed_mps * 3.6f;
  host_.rf_wheel_speed_kph = host_.speed_mps * 3.6f;
  host_.rr_wheel_speed_kph = host_.speed_mps * 3.6f;
  host_.lf_wheel_valid = host_.speed_mps > 0.0f;
  host_.lr_wheel_valid = host_.speed_mps > 0.0f;
  host_.rf_wheel_valid = host_.speed_mps > 0.0f;
  host_.rr_wheel_valid = host_.speed_mps > 0.0f;

  // ========== 3. Vehicle parameters ==========
  host_.length_m = static_cast<float>(tractor.tractor_config().length());
  host_.width_m = static_cast<float>(tractor.tractor_config().width());
  host_.wheelbase_m = static_cast<float>(tractor.tractor_config().wheel_base());
  host_.front_overhang_m =
      static_cast<float>(tractor.tractor_config().front_overhang_length());

  // These members will be filled by the algorithm in subsequent calculations;
  // they are cleared to zero here.
  host_.estimated_radius_m = 0.0f;
  host_.lane_width_m = 0.0f;
  host_.lane_angle_diff_rad = 0.0f;
  host_.road_slope_deg = 0.0f;

  // ========== 4. Fill lane line information lanes_ ==========
  // Save current valid values before resetting (for hold logic)
  lane_line_backup_[0] = lanes_.left;
  lane_line_backup_[1] = lanes_.right;
  lane_line_backup_[2] = lanes_.next_left;
  lane_line_backup_[3] = lanes_.next_right;
  lane_line_backup_[4] = lanes_.left_edge;
  lane_line_backup_[5] = lanes_.right_edge;

  auto reset_line = [](AES_LineElement_T& line) {
    std::memset(&line, 0, sizeof(line));
    line.Valid = false;
  };
  reset_line(lanes_.left);
  reset_line(lanes_.right);
  reset_line(lanes_.next_left);
  reset_line(lanes_.next_right);
  reset_line(lanes_.left_edge);
  reset_line(lanes_.right_edge);

  // Hold-or-reset logic: keep the previous valid value for up to 2 consecutive
  // invalid frames, then let it reset.
  auto hold_or_reset = [&](AES_LineElement_T& line, uint8_t idx, bool sanity_ok) {
    if (sanity_ok) {
      lane_line_invalid_cnt_[idx] = 0;
      lane_line_backup_[idx] = line;
    } else {
      if (lane_line_invalid_cnt_[idx] < 2) {
        ++lane_line_invalid_cnt_[idx];
        line = lane_line_backup_[idx];
      } else {
        // count >= 2: explicitly clear Valid because FillLineFromMark may have
        // set Valid=true after reset_line() above, causing Valid to persist
        // indefinitely even when the data is all zeros.
        std::memset(&line, 0, sizeof(line));
        line.Valid = false;
      }
    }
  };

  if (!local_view_.em_lanes) return;
  const auto& em = *local_view_.em_lanes;

  // ---------- 1. Get the current lane ----------
  // Strategy: If you can guarantee that the first lane is the ego lane,
  // directly take index 0; otherwise, additional lane matching logic can be added.
  int current_lane_idx = 0;
  if (em.lane_info_size() == 0) return;
  // Select lane based on ego vehicle width and lateral offset from the lane centerline.
  float host_half_width = host_.width_m * 0.5f;
  for (int i = 0; i < em.lane_info_size(); ++i) {
    const auto& li = em.lane_info(i);
    if (li.has_curve_center()) {
      float c0_center =
          li.curve_center().c0();  // Lateral offset from lane centerline
      float half_lane = li.width() * 0.5f;
      if (fabs(c0_center) <= (half_lane + host_half_width)) {
        current_lane_idx = i;
        break;
      }
    }
  }
  const auto& lane = em.lane_info(current_lane_idx);

  // ---------- 2. Fill the left and right current lane lines ----------
  if (lane.has_leftline_id()) {
    int32_t target_id = lane.leftline_id();
    for (const auto& mark : em.lane_mark()) {
      if (mark.id() == target_id) {
        FillLineFromMark(mark, lanes_.left);
        bool left_ok = !((lanes_.left.A0 == 0.0f && lanes_.left.A1 == 0.0f &&
                          lanes_.left.A2 == 0.0f && lanes_.left.A3 == 0.0f) ||
                         (fabsf(lanes_.left.A0) > 5.0f));
        hold_or_reset(lanes_.left, 0, left_ok);
        break;
      }
    }
  }
  if (lane.has_rightline_id()) {
    int32_t target_id = lane.rightline_id();
    for (const auto& mark : em.lane_mark()) {
      if (mark.id() == target_id) {
        FillLineFromMark(mark, lanes_.right);
        bool right_ok = !((lanes_.right.A0 == 0.0f && lanes_.right.A1 == 0.0f &&
                           lanes_.right.A2 == 0.0f && lanes_.right.A3 == 0.0f) ||
                          (fabsf(lanes_.right.A0) > 5.0f));
        hold_or_reset(lanes_.right, 1, right_ok);
        break;
      }
    }
  }

  // ---------- 3. Fill next_left / next_right ----------
  // Strategy: Use spatial proximity of lane centerlines to find adjacent lanes.
  // This is more robust than relying on lane_order being consecutive, which
  // can miss cases when lane_order values skip numbers.
  //
  // Logic:
  //   1. Get the current lane's centerline lateral offset (c0).
  //   2. Find the lane with the closest larger c0  → left adjacent lane.
  //   3. Find the lane with the closest smaller c0 → right adjacent lane.
  //   4. next_left  = left adjacent lane's  left boundary (leftline_id).
  //   5. next_right = right adjacent lane's right boundary (rightline_id).
  //   6. Fallback to lane_order method if centerline data is unavailable.
  {
    float current_c0 = 0.0f;
    bool have_current_c0 = false;
    if (lane.has_curve_center()) {
      current_c0 = lane.curve_center().c0();
      have_current_c0 = true;
    }

    int left_adj_idx = -1;
    int right_adj_idx = -1;

    if (have_current_c0) {
      // Find left adjacent lane: smallest c0 greater than current_c0
      float min_left_diff = 1e9f;
      for (int i = 0; i < em.lane_info_size(); ++i) {
        if (i == current_lane_idx) continue;
        const auto& li = em.lane_info(i);
        if (li.has_curve_center()) {
          float c0 = li.curve_center().c0();
          float diff = c0 - current_c0;
          if (diff > 0.0f && diff < min_left_diff) {
            min_left_diff = diff;
            left_adj_idx = i;
          }
        }
      }

      // Find right adjacent lane: largest c0 less than current_c0
      float min_right_diff = 1e9f;
      for (int i = 0; i < em.lane_info_size(); ++i) {
        if (i == current_lane_idx) continue;
        const auto& li = em.lane_info(i);
        if (li.has_curve_center()) {
          float c0 = li.curve_center().c0();
          float diff = current_c0 - c0;
          if (diff > 0.0f && diff < min_right_diff) {
            min_right_diff = diff;
            right_adj_idx = i;
          }
        }
      }
    }

    // Fallback: use lane_order if spatial approach didn't find a match
    // (e.g., current lane has no center curve data)
    if (left_adj_idx < 0) {
      for (int i = 0; i < em.lane_info_size(); ++i) {
        if (em.lane_info(i).lane_order() == lane.lane_order() + 1) {
          left_adj_idx = i;
          break;
        }
      }
    }
    if (right_adj_idx < 0) {
      for (int i = 0; i < em.lane_info_size(); ++i) {
        if (em.lane_info(i).lane_order() == lane.lane_order() - 1) {
          right_adj_idx = i;
          break;
        }
      }
    }

    // Fill next_left from left adjacent lane's left boundary
    if (left_adj_idx >= 0) {
      const auto& left_adj = em.lane_info(left_adj_idx);
      if (left_adj.has_leftline_id()) {
        int32_t target_id = left_adj.leftline_id();
        for (const auto& mark : em.lane_mark()) {
          if (mark.id() == target_id) {
            FillLineFromMark(mark, lanes_.next_left);
            break;
          }
        }
      }
    }

    // Fill next_right from right adjacent lane's right boundary
    if (right_adj_idx >= 0) {
      const auto& right_adj = em.lane_info(right_adj_idx);
      if (right_adj.has_rightline_id()) {
        int32_t target_id = right_adj.rightline_id();
        for (const auto& mark : em.lane_mark()) {
          if (mark.id() == target_id) {
            FillLineFromMark(mark, lanes_.next_right);
            break;
          }
        }
      }
    }
  }

  // Sanity checks for next_left / next_right
  {
    bool next_left_ok = !((lanes_.next_left.A0 == 0.0f && lanes_.next_left.A1 == 0.0f &&
                           lanes_.next_left.A2 == 0.0f && lanes_.next_left.A3 == 0.0f) ||
                          (fabsf(lanes_.next_left.A0) > 10.0f));
    hold_or_reset(lanes_.next_left, 2, next_left_ok);
  }
  {
    bool next_right_ok = !((lanes_.next_right.A0 == 0.0f && lanes_.next_right.A1 == 0.0f &&
                            lanes_.next_right.A2 == 0.0f && lanes_.next_right.A3 == 0.0f) ||
                           (fabsf(lanes_.next_right.A0) > 10.0f));
    hold_or_reset(lanes_.next_right, 3, next_right_ok);
  }

  // ---------- 4. Road edge: fit a cubic curve from discrete points. ----------
  // Left edge
  {
    bool left_edge_ok = false;
    if (em.left_road_boudary_size() >= 4) {
      std::vector<deepway::pnc::Point2D> pts;
      for (const auto& p : em.left_road_boudary())
        pts.push_back(p);  // Already in the vehicle body coordinate system

      // (a) Outlier rejection: iteratively remove points with extreme lateral
      //     deviation (> 3σ from mean), to prevent a single bad point from
      //     pulling the least-squares fit.
      for (int iter = 0; iter < 3; ++iter) {
        if (pts.size() < 4) break;
        double sum_y = 0.0;
        for (const auto& p : pts) sum_y += p.y();
        double mean_y = sum_y / static_cast<double>(pts.size());
        double sum_sq = 0.0;
        for (const auto& p : pts) {
          double d = p.y() - mean_y;
          sum_sq += d * d;
        }
        double std_y = std::sqrt(sum_sq / static_cast<double>(pts.size()));
        if (std_y < 0.1) break;  // Points already tight, no outliers
        auto it = std::remove_if(pts.begin(), pts.end(),
            [mean_y, std_y](const deepway::pnc::Point2D& p) {
              return std::fabs(p.y() - mean_y) > 3.0 * std_y;
            });
        pts.erase(it, pts.end());
      }

      // (b) Minimum longitudinal span check: a cubic fit over a very short
      //     distance (e.g., < 5 m) can produce wild oscillations.
      if (pts.size() >= 4) {
        float min_x = 1e9f, max_x = -1e9f;
        for (const auto& p : pts) {
          if (static_cast<float>(p.x()) < min_x) min_x = static_cast<float>(p.x());
          if (static_cast<float>(p.x()) > max_x) max_x = static_cast<float>(p.x());
        }
        bool span_ok = (max_x - min_x) >= 5.0f;
        if (!span_ok) {
          AWARN << "Left edge longitudinal span too small (" << (max_x - min_x)
                << " m), need >= 5.0 m, pts=" << pts.size();
        }

        if (span_ok) {
          float a0, a1, a2, a3, start, end;
          if (FitCubicFromPoints(pts, a0, a1, a2, a3, start, end)) {
            // (c) RMS residual check: evaluate how well the fitted curve
            //     matches the original points. RMS > 0.5 m → poor fit.
            double rms = 0.0;
            for (const auto& p : pts) {
              double x = p.x();
              double y_fit = static_cast<double>(a0) + static_cast<double>(a1) * x +
                             static_cast<double>(a2) * x * x +
                             static_cast<double>(a3) * x * x * x;
              double d = p.y() - y_fit;
              rms += d * d;
            }
            rms = std::sqrt(rms / static_cast<double>(pts.size()));

            // Reasonableness checks
            bool valid_edge = true;
            // if (lanes_.next_left.Valid) {
            //   if (a0 <= lanes_.next_left.A0) {  // Road edge is not left enough
            //     valid_edge = false;
            //     AWARN << "Left edge is not far enough left: edge_A0=" << a0
            //           << ", next_left_A0=" << lanes_.next_left.A0;
            //   }
            // }
            if ((a0 == 0.0f && a1 == 0.0f && a2 == 0.0f && a3 == 0.0f) ||
                (fabsf(a0) > 15.0f)) {
              valid_edge = false;
            }
            if (rms > 0.5) {
              valid_edge = false;
              AWARN << "Left edge fit RMS too large: " << rms << " m, pts="
                    << pts.size();
            }
            if (fabsf(a1) > 0.5f) {  // Slope at x=0 > 28°, physically unlikely
              valid_edge = false;
              AWARN << "Left edge A1 slope too steep: " << a1 << " rad";
            }

            if (valid_edge) {
              left_edge_ok = true;
              lanes_.left_edge.Valid = true;
              lanes_.left_edge.ID = 11;
              lanes_.left_edge.Source = 3;
              lanes_.left_edge.Conf = 0.85f;
              lanes_.left_edge.Color = AES_LineColor::kUnknown;
              lanes_.left_edge.Type = AES_LineType::kRoadEdge;
              lanes_.left_edge.LongDistToStart = start;
              lanes_.left_edge.LongDistToEnd = end;
              lanes_.left_edge.A0 = a0;
              lanes_.left_edge.A1 = a1;
              lanes_.left_edge.A2 = a2;
              lanes_.left_edge.A3 = a3;
            }
          }
        }
      }
    }
    hold_or_reset(lanes_.left_edge, 4, left_edge_ok);
  }
  // Right edge
  {
    bool right_edge_ok = false;
    if (em.right_road_boudary_size() >= 4) {
      std::vector<deepway::pnc::Point2D> pts;
      for (const auto& p : em.right_road_boudary()) pts.push_back(p);

      // (a) Outlier rejection (same as left edge)
      for (int iter = 0; iter < 3; ++iter) {
        if (pts.size() < 4) break;
        double sum_y = 0.0;
        for (const auto& p : pts) sum_y += p.y();
        double mean_y = sum_y / static_cast<double>(pts.size());
        double sum_sq = 0.0;
        for (const auto& p : pts) {
          double d = p.y() - mean_y;
          sum_sq += d * d;
        }
        double std_y = std::sqrt(sum_sq / static_cast<double>(pts.size()));
        if (std_y < 0.1) break;
        auto it = std::remove_if(pts.begin(), pts.end(),
            [mean_y, std_y](const deepway::pnc::Point2D& p) {
              return std::fabs(p.y() - mean_y) > 3.0 * std_y;
            });
        pts.erase(it, pts.end());
      }

      // (b) Minimum longitudinal span check
      if (pts.size() >= 4) {
        float min_x = 1e9f, max_x = -1e9f;
        for (const auto& p : pts) {
          if (static_cast<float>(p.x()) < min_x) min_x = static_cast<float>(p.x());
          if (static_cast<float>(p.x()) > max_x) max_x = static_cast<float>(p.x());
        }
        bool span_ok = (max_x - min_x) >= 5.0f;
        if (!span_ok) {
          AWARN << "Right edge longitudinal span too small (" << (max_x - min_x)
                << " m), need >= 5.0 m, pts=" << pts.size();
        }

        if (span_ok) {
          float a0, a1, a2, a3, start, end;
          if (FitCubicFromPoints(pts, a0, a1, a2, a3, start, end)) {
            // (c) RMS residual check
            double rms = 0.0;
            for (const auto& p : pts) {
              double x = p.x();
              double y_fit = static_cast<double>(a0) + static_cast<double>(a1) * x +
                             static_cast<double>(a2) * x * x +
                             static_cast<double>(a3) * x * x * x;
              double d = p.y() - y_fit;
              rms += d * d;
            }
            rms = std::sqrt(rms / static_cast<double>(pts.size()));

            // Reasonableness checks
            bool valid_edge = true;
            // if (lanes_.next_right.Valid) {
            //   if (a0 >= lanes_.next_right.A0) {  // Right edge should be more negative
            //     valid_edge = false;
            //     AWARN << "Right edge is not far enough right: edge_A0=" << a0
            //           << ", next_right_A0=" << lanes_.next_right.A0;
            //   }
            // }
            if ((a0 == 0.0f && a1 == 0.0f && a2 == 0.0f && a3 == 0.0f) ||
                (fabsf(a0) > 15.0f)) {
              valid_edge = false;
            }
            if (rms > 0.5) {
              valid_edge = false;
              AWARN << "Right edge fit RMS too large: " << rms << " m, pts="
                    << pts.size();
            }
            if (fabsf(a1) > 0.5f) {
              valid_edge = false;
              AWARN << "Right edge A1 slope too steep: " << a1 << " rad";
            }

            if (valid_edge) {
              right_edge_ok = true;
              lanes_.right_edge.Valid = true;
              lanes_.right_edge.ID = 12;
              lanes_.right_edge.Source = 3;
              lanes_.right_edge.Conf = 0.85f;
              lanes_.right_edge.Color = AES_LineColor::kUnknown;
              lanes_.right_edge.Type = AES_LineType::kRoadEdge;
              lanes_.right_edge.LongDistToStart = start;
              lanes_.right_edge.LongDistToEnd = end;
              lanes_.right_edge.A0 = a0;
              lanes_.right_edge.A1 = a1;
              lanes_.right_edge.A2 = a2;
              lanes_.right_edge.A3 = a3;
            }
          }
        }
      }
    }
    hold_or_reset(lanes_.right_edge, 5, right_edge_ok);
  }

  // ========== 5. Populate the target list objects_ (fused targets). ==========
  constexpr float kStationarySpeedThresh = 0.5f;  // Stationary speed threshold (m/s)
  constexpr float kSameDirSpeedThresh = 2.0f;  // Minimum projection speed in the same direction (m/s)
  constexpr float kHalfLaneWidth = 1.75f;  // Half lane width, used to determine if an object is in the
              // current lane
  const double cos_h = cosf(host_.heading);
  const double sin_h = sinf(host_.heading);
  const double ego_vx = host_.speed_mps * cos_h;
  const double ego_vy = host_.speed_mps * sin_h;
  const double ego_ax = host_.long_accel_mps2 * cos_h;
  const double ego_ay = host_.long_accel_mps2 * sin_h;

  const auto& obs_list_related = local_view_.safety_related_obstacles->perception_obstacle();
  if (obs_list_related.empty()) {
    AINFO << "related obstacles is empty.";
    std::memset(&objects_.fusion[0], 0, sizeof(AES_ObjElement_T));
    objects_.fusion[0].Type = AES_TargetType::kUnknown;
  } else {
  const int num_obs = std::min(static_cast<int>(obs_list_related.size()), 2);
  // Find the most collision-risk target: minimum TTC with predicted lateral
  // distance within the lane width range.
  int related_cnt = 0;
  {
    constexpr float kDefaultTtc = 25.5f;
    constexpr float kMaxPredLatDist = 2.0f;   // Maximum predicted lateral distance (m)
    constexpr float kMaxPredTime = 5.0f;      // Max prediction horizon cap (s)
    constexpr float kTtcEpsilon = 0.01f;       // TTC tie threshold (s)
    constexpr float kMinRelVel = 0.1f;        // Minimum relative velocity for valid TTC (m/s)

    // Pre-compute TTC, distance, and lateral validity for all 6 candidates
    float ttc_vals[6] = {kDefaultTtc, kDefaultTtc, kDefaultTtc,
                         kDefaultTtc, kDefaultTtc, kDefaultTtc};
    float dist_vals[6] = {100.0f, 100.0f, 100.0f, 100.0f, 100.0f, 100.0f};
    bool lat_ok[6] = {false, false, false, false, false, false};
    bool has_valid_ttc = false;

    for (int i = 0; i < num_obs; ++i) {
      const auto& obs = obs_list_related[i];
      if (obs.type() == deepway::pnc::PerceptionObstacle::UNKNOWN) {
        continue;
      }
      dist_vals[i] = static_cast<float>(obs.position().x());
      if (dist_vals[i] <= 0.0f) dist_vals[i] = 100.0f;

      float vx_abs = static_cast<float>(obs.velocity().x());
      float vy_abs = static_cast<float>(obs.velocity().y());
      float dvx = vx_abs - static_cast<float>(ego_vx);
      float dvy = vy_abs - static_cast<float>(ego_vy);
      float rel_vel_x = dvx * static_cast<float>(cos_h) + dvy * static_cast<float>(sin_h);

      if (rel_vel_x < -kMinRelVel && dist_vals[i] > 0.0f) {
        ttc_vals[i] = dist_vals[i] / (-rel_vel_x);
        ttc_vals[i] = std::min(ttc_vals[i], kDefaultTtc);
        if (ttc_vals[i] < kDefaultTtc) has_valid_ttc = true;
      }
        float lat_pos = static_cast<float>(obs.position().y());
        float rel_vel_y = -dvx * static_cast<float>(sin_h) + dvy * static_cast<float>(cos_h);
        float pred_time = std::min(ttc_vals[i], kMaxPredTime);
        float pred_lat_dist = fabsf(lat_pos + rel_vel_y * pred_time);
        lat_ok[i] = (pred_lat_dist < kMaxPredLatDist);
    }

    // Phase 1 — TTC valid: pick minimum TTC (most urgent)
    // Phase 2 — All TTC default: pick minimum distance (closest)
    // Tie-breaking: lower index = higher priority (Vehicle > VRU > FTCB)
    float min_ttc = kDefaultTtc;
    float min_rel_dist = 100.0f;
    int best_idx = 0;

    for (int i = 0; i < num_obs; ++i) {
      if (!lat_ok[i]) continue;

      bool better = false;
      if (has_valid_ttc) {
        // Phase 1: TTC priority
        better = (ttc_vals[i] < min_ttc - kTtcEpsilon) ||
                 (fabsf(ttc_vals[i] - min_ttc) <= kTtcEpsilon && dist_vals[i] < min_rel_dist);
      } else {
        // Phase 2: Distance priority
        better = (dist_vals[i] < min_rel_dist);
      }

      if (better) {
        min_ttc = ttc_vals[i];
        min_rel_dist = dist_vals[i];
        best_idx = i;
      }
    }

    related_cnt = best_idx;
    int best_id = obs_list_related[best_idx].id();
    AINFO << "AES select target: idx=" << best_idx << ", id=" << best_id
          << ", ttc_vals=["
          << ttc_vals[0] << "," << ttc_vals[1] << "," << ttc_vals[2] << ","
          << ttc_vals[3] << "," << ttc_vals[4] << "," << ttc_vals[5] << "]"
          << ", dist_vals=["
          << dist_vals[0] << "," << dist_vals[1] << "," << dist_vals[2] << ","
          << dist_vals[3] << "," << dist_vals[4] << "," << dist_vals[5] << "]";
  }
  {
    if (FLAGS_aes_active_trigger_from_aeb && FLAGS_enable_lon_safety){
      float aeb_target_id = static_cast<float>(lon_safety_output.safety_control_debug().aeb_target_obstacle_id());
      for (int i = 0; i < static_cast<int>(obs_list_related.size()); ++i) {
        if (static_cast<float>(obs_list_related[i].id()) == aeb_target_id) {
          related_cnt = i;
          break;
        }
      }
      AINFO << "AEB select target: idx=" << related_cnt 
            << ", obstacle_id=" << static_cast<float>(lon_safety_output.safety_control_debug().aeb_target_obstacle_id());
    }
  }
  {
    const auto& obs_related = obs_list_related[related_cnt];
    AES_ObjElement_T& obj = objects_.fusion[0];
    obj.Num = 1;
    obj.ID = obs_related.id() + 10000;  // Offset by 10000 to avoid ID collision with perception IDs
    obj.Conf = 100;
    obj.Age = 3.0f;
    obj.Type = EaesController::MapTargetType(obs_related.type(), obs_related.sub_type());
    obj.Length = static_cast<float>(obs_related.length());
    obj.Width  = static_cast<float>(obs_related.width());
    obj.Angle  = static_cast<float>(obs_related.heading());
    float cx = static_cast<float>(obs_related.position().x() - FLAGS_aes_lon_distance_buffer_for_test);
    float cy = static_cast<float>(obs_related.position().y() + FLAGS_aes_lat_distance_buffer_for_test);
    obj.PosnX = cx + obj.Length * 0.5f * cosf(obj.Angle);
    obj.PosnY = cy + obj.Length * 0.5f * sinf(obj.Angle);
    obj.frenet = AES_FrenetState_T{};
    const auto& frenet_states = local_view_.safety_related_obstacle_frenet_states;
    if (related_cnt < static_cast<int>(frenet_states.size())) {
      const auto& fs = frenet_states[related_cnt];
      if (fs.sl_valid) {
        obj.frenet.s = static_cast<float>(fs.s);
        obj.frenet.l = static_cast<float>(fs.l);
        obj.frenet.ds_min = static_cast<float>(fs.s);  // related.position is rear bumper
        obj.frenet.sl_valid = true;
      }
      if (fs.velocity_valid) {
        obj.frenet.s_dot = static_cast<float>(fs.s_dot);
        obj.frenet.l_dot = static_cast<float>(fs.l_dot);
        obj.frenet.sl_vel_valid = true;
      }
    }
    float vx_abs = static_cast<float>(obs_related.velocity().x());
    float vy_abs = static_cast<float>(obs_related.velocity().y());
    obj.VelX_Abs_mps = vx_abs;
    obj.VelY_Abs_mps = vy_abs;

    // Calculate acceleration: prioritize frontend data, fallback to differentiation
    {
      auto& hist = state_.pred_obj_accel_hist[0];
      uint32_t current_id = obs_related.id();
      if (hist.last_id != current_id) {
        hist.valid = false;  // Reset history if ID changed
      }
      hist.last_id = current_id;

      float frontend_ax = static_cast<float>(obs_related.acceleration().x());
      float frontend_ay = static_cast<float>(obs_related.acceleration().y());
      bool use_frontend = (frontend_ax != 0.0f || frontend_ay != 0.0f);

      if (use_frontend) {
        obj.AccelX_Abs_mps2 = frontend_ax;
        obj.AccelY_Abs_mps2 = frontend_ay;
      } else {
        constexpr float kAccelTau = 0.2f;
        float raw_ax = 0.0f;
        float raw_ay = 0.0f;
        if (hist.valid) {
          raw_ax = (vx_abs - hist.prev_vx) / task_period_s_;
          raw_ay = (vy_abs - hist.prev_vy) / task_period_s_;
        }
        MathUtils::LowPassFilter(raw_ax, hist.filtered_ax, kAccelTau, task_period_s_);
        MathUtils::LowPassFilter(raw_ay, hist.filtered_ay, kAccelTau, task_period_s_);
        obj.AccelX_Abs_mps2 = hist.filtered_ax;
        obj.AccelY_Abs_mps2 = hist.filtered_ay;
      }

      // Update history for next cycle
      state_.pred_obj_accel_hist[0].prev_vx = vx_abs;
      state_.pred_obj_accel_hist[0].prev_vy = vy_abs;
      state_.pred_obj_accel_hist[0].valid = true;
    }

    float dvx = vx_abs - static_cast<float>(ego_vx);
    float dvy = vy_abs - static_cast<float>(ego_vy);
    obj.VelX_Rel_mps = dvx * static_cast<float>(cos_h) + dvy * static_cast<float>(sin_h);
    obj.VelY_Rel_mps = -dvx * static_cast<float>(sin_h) + dvy * static_cast<float>(cos_h);
    float dax = obj.AccelX_Abs_mps2 - static_cast<float>(ego_ax);
    float day = obj.AccelY_Abs_mps2 - static_cast<float>(ego_ay);
    obj.AccelX_Rel_mps2 = dax * static_cast<float>(cos_h) + day * static_cast<float>(sin_h);
    obj.Jerk_mps3 = 0.0f;
    float abs_speed = sqrtf(vx_abs * vx_abs + vy_abs * vy_abs);
    obj.MotionState = (abs_speed < kStationarySpeedThresh) 
                    ? AES_MotionState::kStationary : AES_MotionState::kMoving;
    float target_proj_on_ego = vx_abs * static_cast<float>(cos_h) + vy_abs * static_cast<float>(sin_h);
    bool same_direction = (target_proj_on_ego > kSameDirSpeedThresh) && (host_.speed_mps > kStationarySpeedThresh);
    bool oncoming = (target_proj_on_ego < -kSameDirSpeedThresh) && (host_.speed_mps > kStationarySpeedThresh);
    bool stationary = (abs_speed < kStationarySpeedThresh);
    float half_ego_width = static_cast<float>(host_.width_m * 0.5);
    float half_obj_width = obj.Width * 0.5f;
    bool in_ego_lane = fabsf(obj.PosnY) < (half_ego_width + half_obj_width);
    bool in_adjacent_lane = !in_ego_lane && (fabsf(obj.PosnY) < (kHalfLaneWidth + half_obj_width * 2.0f));
    bool cutting_in = false;
    if (!stationary && in_adjacent_lane) {
        if ((obj.PosnY > 0 && obj.VelY_Rel_mps < -0.2f) ||
            (obj.PosnY < 0 && obj.VelY_Rel_mps > 0.2f)) { 
            cutting_in = true;
        }
    }
    if (stationary) {
        obj.SceneType = AES_SceneType::kStationary;
    } else if (cutting_in) {
        obj.SceneType = AES_SceneType::kCutInOut;
    } else if (oncoming) {
        obj.SceneType = AES_SceneType::kOncoming;
    } else if (same_direction) {
        obj.SceneType = AES_SceneType::kSameDirection;
    } else if (!stationary && fabsf(obj.VelY_Rel_mps) > 1.0f && !in_ego_lane) {
        obj.SceneType = AES_SceneType::kCross;
    } else {
        obj.SceneType = AES_SceneType::kUnknown;
    }
    float half_l = obj.Length * 0.5f;
    float half_w = obj.Width * 0.5f;
    float corners[4][2] = {
        {-half_l, half_w},   // Left rear
        {half_l, half_w},    // Left front
        {half_l, -half_w},   // Right front
        {-half_l, -half_w}   // Right rear
    };
    float cos_obj = cosf(obj.Angle);
    float sin_obj = sinf(obj.Angle);
    float min_x = 1e9f, max_x = -1e9f;
    float min_y = 1e9f, max_y = -1e9f;
    for (auto& c : corners) {
        float rx = c[0] * cos_obj - c[1] * sin_obj;
        float ry = c[0] * sin_obj + c[1] * cos_obj;
        float gx = rx + obj.PosnX;
        float gy = ry + obj.PosnY;
        if (gx < min_x) min_x = gx;
        if (gx > max_x) max_x = gx;
        if (gy < min_y) min_y = gy;
        if (gy > max_y) max_y = gy;
    }
    obj.Box_LeftBottom_LongDist = min_x;
    obj.Box_LeftBottom_LatDist  = max_y;
    obj.Box_RightTop_LongDist   = max_x;
    obj.Box_RightTop_LatDist    = min_y;
    obj.Xolc = 30.0f;
    obj.TTC  = 25.5f;
    obj.TaFailCheck = 0;
  }
  }
  {
    const auto& obs_list =
        local_view_.prediction_obstacles->prediction_obstacle();
    if (obs_list.empty()) {
      AINFO << "prediction obstacles is empty.";
    }
    const int num_pred_obs = std::min(static_cast<int>(obs_list.size()),
                                      MAX_OBJ_NUM - 1);
    int cnt = 1;
    for (const auto& pred_obs : obs_list) {
      if (cnt > num_pred_obs) break;
      if (!pred_obs.has_perception_obstacle()) {
        continue;
      }
      const auto& obs = pred_obs.perception_obstacle();
      if (obs.type() == deepway::pnc::PerceptionObstacle::UNKNOWN) {
        continue;
      }
      AES_ObjElement_T& obj = objects_.fusion[cnt];
      // ---------- 1. Basic information ----------
      obj.Num = static_cast<uint8_t>(cnt + 1);
      obj.ID = obs.id();
      obj.Conf = 100;
      obj.Age = 3.0f;
      obj.Type = EaesController::MapTargetType(obs.type(), obs.sub_type());
      obj.PosnX = static_cast<float>(obs.position().x());
      obj.PosnY = static_cast<float>(obs.position().y());
      obj.frenet = AES_FrenetState_T{};
      obj.Length = static_cast<float>(obs.length());
      obj.Width = static_cast<float>(obs.width());
      obj.Angle = static_cast<float>(obs.heading());
      float vx_abs = static_cast<float>(obs.velocity().x());
      float vy_abs = static_cast<float>(obs.velocity().y());
      obj.VelX_Abs_mps = vx_abs;
      obj.VelY_Abs_mps = vy_abs;

      // Calculate acceleration: prioritize frontend data, fallback to differentiation
      {
        auto& hist = state_.pred_obj_accel_hist[cnt];
        uint32_t current_id = obs.id();
        if (hist.last_id != current_id) {
          hist.valid = false;  // Reset history if ID changed
        }
        hist.last_id = current_id;

        float frontend_ax = static_cast<float>(obs.acceleration().x());
        float frontend_ay = static_cast<float>(obs.acceleration().y());
        bool use_frontend = (frontend_ax != 0.0f || frontend_ay != 0.0f);

        if (use_frontend) {
          obj.AccelX_Abs_mps2 = frontend_ax;
          obj.AccelY_Abs_mps2 = frontend_ay;
        } else {
          constexpr float kAccelTau = 0.2f;
          float raw_ax = 0.0f;
          float raw_ay = 0.0f;
          if (hist.valid) {
            raw_ax = (vx_abs - hist.prev_vx) / task_period_s_;
            raw_ay = (vy_abs - hist.prev_vy) / task_period_s_;
          }
          MathUtils::LowPassFilter(raw_ax, hist.filtered_ax, kAccelTau, task_period_s_);
          MathUtils::LowPassFilter(raw_ay, hist.filtered_ay, kAccelTau, task_period_s_);
          obj.AccelX_Abs_mps2 = hist.filtered_ax;
          obj.AccelY_Abs_mps2 = hist.filtered_ay;
        }

        // Update history for next cycle
        hist.prev_vx = vx_abs;
        hist.prev_vy = vy_abs;
        hist.valid = true;
      }

      float dvx = vx_abs - static_cast<float>(ego_vx);
      float dvy = vy_abs - static_cast<float>(ego_vy);
      obj.VelX_Rel_mps =
          dvx * static_cast<float>(cos_h) + dvy * static_cast<float>(sin_h);
      obj.VelY_Rel_mps =
          -dvx * static_cast<float>(sin_h) + dvy * static_cast<float>(cos_h);
      float dax = obj.AccelX_Abs_mps2 - static_cast<float>(ego_ax);
      float day = obj.AccelY_Abs_mps2 - static_cast<float>(ego_ay);
      obj.AccelX_Rel_mps2 =
          dax * static_cast<float>(cos_h) + day * static_cast<float>(sin_h);
      obj.Jerk_mps3 = 0.0f;
      float abs_speed = sqrtf(vx_abs * vx_abs + vy_abs * vy_abs);
      obj.MotionState = (abs_speed < kStationarySpeedThresh)
                            ? AES_MotionState::kStationary
                            : AES_MotionState::kMoving;
      float target_proj_on_ego =
          vx_abs * static_cast<float>(cos_h) + vy_abs * static_cast<float>(sin_h);
      bool same_direction = (target_proj_on_ego > kSameDirSpeedThresh) &&
                            (host_.speed_mps > kStationarySpeedThresh);
      bool oncoming = (target_proj_on_ego < -kSameDirSpeedThresh) &&
                      (host_.speed_mps > kStationarySpeedThresh);
      bool stationary = (abs_speed < kStationarySpeedThresh);
      float half_ego_width = static_cast<float>(host_.width_m * 0.5);
      float half_obj_width = obj.Width * 0.5f;
      bool in_ego_lane = fabsf(obj.PosnY) < (half_ego_width + half_obj_width);
      bool in_adjacent_lane =
          !in_ego_lane &&
          (fabsf(obj.PosnY) < (kHalfLaneWidth + half_obj_width * 2.0f));
      bool cutting_in = false;
      if (!stationary && in_adjacent_lane) {
        if ((obj.PosnY > 0 && obj.VelY_Rel_mps < -0.2f) ||
            (obj.PosnY < 0 && obj.VelY_Rel_mps > 0.2f)) {
          cutting_in = true;
        }
      }
      if (stationary) {
        obj.SceneType = AES_SceneType::kStationary;
      } else if (cutting_in) {
        obj.SceneType = AES_SceneType::kCutInOut;
      } else if (oncoming) {
        obj.SceneType = AES_SceneType::kOncoming;
      } else if (same_direction) {
        obj.SceneType = AES_SceneType::kSameDirection;
      } else if (!stationary && fabsf(obj.VelY_Rel_mps) > 1.0f && !in_ego_lane) {
        obj.SceneType = AES_SceneType::kCross;
      } else {
        obj.SceneType = AES_SceneType::kUnknown;
      }
      float rear = obj.Length * 0.5f;
      float front = obj.Length * 0.5f;
      float half_w = obj.Width * 0.5f;
      float corners[4][2] = {
          {-rear, half_w},   // Left rear
          {front, half_w},   // Left front
          {front, -half_w},  // Right front
          {-rear, -half_w}   // Right rear
      };

      float cos_obj = cosf(obj.Angle);
      float sin_obj = sinf(obj.Angle);
      float min_x = 1e9f, max_x = -1e9f;
      float min_y = 1e9f, max_y = -1e9f;
      for (auto& c : corners) {
        // Rotation
        float rx = c[0] * cos_obj - c[1] * sin_obj;
        float ry = c[0] * sin_obj + c[1] * cos_obj;
        float gx = rx + obj.PosnX;
        float gy = ry + obj.PosnY;
        if (gx < min_x) min_x = gx;
        if (gx > max_x) max_x = gx;
        if (gy < min_y) min_y = gy;
        if (gy > max_y) max_y = gy;
      }
      obj.Box_LeftBottom_LongDist = min_x;
      obj.Box_LeftBottom_LatDist = max_y;
      obj.Box_RightTop_LongDist = max_x;
      obj.Box_RightTop_LatDist = min_y;
      obj.Xolc = 30.0f;
      obj.TTC = 25.5f;
      obj.TaFailCheck = 0;
      ++cnt;
    }
    // Reset unused fusion entries to avoid stale data from previous frames
    for (int i = cnt; i < MAX_OBJ_NUM; ++i) {
      std::memset(&objects_.fusion[i], 0, sizeof(AES_ObjElement_T));
      objects_.fusion[i].Type = AES_TargetType::kUnknown;
    }
  }
}

AES_TargetType EaesController::MapTargetType( deepway::pnc::PerceptionObstacle_Type type,
    deepway::pnc::PerceptionObstacle_SubType sub_type) {
  using deepway::pnc::PerceptionObstacle;
  switch (sub_type) {
    case PerceptionObstacle::ST_CAR:
    case PerceptionObstacle::ST_VAN:
    case PerceptionObstacle::ST_TRUCK:
    case PerceptionObstacle::ST_BUS:
    case PerceptionObstacle::ST_VAN_MICRO:
    case PerceptionObstacle::ST_VAN_MEDIUM:
      return AES_TargetType::kCar;
    case PerceptionObstacle::ST_MOTORCYCLIST:
      return AES_TargetType::kMotorcycle;
    case PerceptionObstacle::ST_TRICYCLIST:
      return AES_TargetType::kTricycle;
    case PerceptionObstacle::ST_CYCLIST:
      return AES_TargetType::kBicycle;
    case PerceptionObstacle::ST_PEDESTRIAN:
      return AES_TargetType::kPedestrian;
    case PerceptionObstacle::ST_CAT:
    case PerceptionObstacle::ST_DOG:
      return AES_TargetType::kAnimal;
    case PerceptionObstacle::ST_TRAFFICCONE:
    case PerceptionObstacle::ST_TRAFFICCONE_DOWN:
    case PerceptionObstacle::ST_SAFETY_TRIANGLE:
    case PerceptionObstacle::ST_SECURITY_ARM_BARRIER:
    case PerceptionObstacle::ST_BARRIER_CONE:
    case PerceptionObstacle::ST_BARRIER_DELINEATOR:
    case PerceptionObstacle::ST_BARRIER_WATER:
    case PerceptionObstacle::ST_BARRIER_BUCKET:
    case PerceptionObstacle::ST_BARRIER_CEMENT:
    case PerceptionObstacle::ST_BARRIER_STONE:
    case PerceptionObstacle::ST_BARRIER_NO_PARKING_SIGN:
    case PerceptionObstacle::ST_BARRIER_TEMPORARY_SIGN:
    case PerceptionObstacle::ST_BARRIER_TRIANGLE:
    case PerceptionObstacle::ST_BARRIER_WHEEL_STOPPER:
    case PerceptionObstacle::ST_BARRIER_PARKING_LOCK:
    case PerceptionObstacle::ST_FENCE:
    case PerceptionObstacle::ST_VEGETATION:
    default:
      break;
  }
  switch (type) {
    case PerceptionObstacle::VEHICLE:
      return AES_TargetType::kCar;
    case PerceptionObstacle::PEDESTRIAN:
      return AES_TargetType::kPedestrian;
    case PerceptionObstacle::BICYCLE:
      return AES_TargetType::kBicycle;
    case PerceptionObstacle::UNKNOWN_MOVABLE:
    case PerceptionObstacle::UNKNOWN:
    case PerceptionObstacle::UNKNOWN_UNMOVABLE:
    default:
      return AES_TargetType::kUnknown;
  }
}

// ========== Enum mapping function ==========
AES_LineType EaesController::MapLineType(deepway::pnc::LaneMarkingType proto_type) {
  using namespace deepway::pnc;
  switch (proto_type) {
    case LBR_MARKING_SINGLE_SOLID_LINE:
      return AES_LineType::kSolid;
    case LBR_MARKING_SINGLE_DASHED_LINE:
      return AES_LineType::kDashed;
    case LBR_MARKING_DOUBLE_SOLID_LINE:
      return AES_LineType::kDoubleSolid;
    case LBR_MARKING_DOUBLE_DASHED_LINE:
      return AES_LineType::kDoubleDashed;
    case LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE:  // Facing the front of
                                                         // the vehicle, left
                                                         // dashed line, right
                                                         // solid line → left
                                                         // dashed, right solid.
      return AES_LineType::kDashedSolid;
    case LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE:  // Facing the front of
                                                         // the vehicle, left
                                                         // solid line, right
                                                         // dashed line → left
                                                         // solid, right dashed.
      return AES_LineType::kSolidDashed;
    case LBR_MARKING_CURB:
    case LBR_MARKING_GUARDRAIL:
      return AES_LineType::kRoadEdge;

    case LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_SOLID_LINE:
    case LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE:
      return AES_LineType::kDoubleSolid;
    default:
      return AES_LineType::kUnknown;
  }
}

AES_LineColor EaesController::MapLineColor(deepway::pnc::LaneMarkingColor proto_color) {
  using namespace deepway::pnc;
  switch (proto_color) {
    case COLOR_WHITE:
      return AES_LineColor::kWhite;
    case COLOR_YELLOW:
      return AES_LineColor::kYellow;
    case COLOR_BLUE:
      return AES_LineColor::kBlue;
    case COLOR_ORANGE:
      return AES_LineColor::kOrange;
    default:
      return AES_LineColor::kUnknown;
  }
}

// ========== Fit a cubic polynomial from discrete points. ==========
bool EaesController::FitCubicFromPoints(const std::vector<deepway::pnc::Point2D>& pts, float& a0, float& a1,
    float& a2, float& a3, float& start, float& end) {
  if (pts.size() < 4)
    return false;  // Cubic fitting requires at least 4 points.

  // Build the least squares matrix (y = a0 + a1*x + a2*x^2 + a3*x^3)
  size_t n = pts.size();
  double sum_x = 0, sum_x2 = 0, sum_x3 = 0, sum_x4 = 0, sum_x5 = 0, sum_x6 = 0;
  double sum_y = 0, sum_xy = 0, sum_x2y = 0, sum_x3y = 0;
  for (const auto& p : pts) {
    double x = p.x();
    double y = p.y();
    double x2 = x * x, x3 = x2 * x, x4 = x3 * x, x5 = x4 * x, x6 = x5 * x;
    sum_x += x;
    sum_x2 += x2;
    sum_x3 += x3;
    sum_x4 += x4;
    sum_x5 += x5;
    sum_x6 += x6;
    sum_y += y;
    sum_xy += x * y;
    sum_x2y += x2 * y;
    sum_x3y += x3 * y;
  }
  // Normal equations
  double A[4][4] = {{(double)n, sum_x, sum_x2, sum_x3},
                    {sum_x, sum_x2, sum_x3, sum_x4},
                    {sum_x2, sum_x3, sum_x4, sum_x5},
                    {sum_x3, sum_x4, sum_x5, sum_x6}};
  double B[4] = {sum_y, sum_xy, sum_x2y, sum_x3y};
  // Gaussian elimination
  for (int i = 0; i < 4; ++i) {
    // Select pivot element
    int max_row = i;
    for (int j = i + 1; j < 4; ++j)
      if (fabs(A[j][i]) > fabs(A[max_row][i])) max_row = j;
    if (fabs(A[max_row][i]) < 1e-12) return false;
    if (max_row != i) {
      for (int k = i; k < 4; ++k) std::swap(A[i][k], A[max_row][k]);
      std::swap(B[i], B[max_row]);
    }
    double pivot = A[i][i];
    for (int j = i; j < 4; ++j) A[i][j] /= pivot;
    B[i] /= pivot;
    for (int j = 0; j < 4; ++j) {
      if (j == i) continue;
      double factor = A[j][i];
      for (int k = i; k < 4; ++k) A[j][k] -= factor * A[i][k];
      B[j] -= factor * B[i];
    }
  }
  a0 = static_cast<float>(B[0]);
  a1 = static_cast<float>(B[1]);
  a2 = static_cast<float>(B[2]);
  a3 = static_cast<float>(B[3]);
  start = static_cast<float>(pts.front().x());
  end = static_cast<float>(pts.back().x());
  return true;
}

// ========== Fill a single lane line element ==========
void EaesController::FillLineFromMark(const deepway::pnc::LaneMark& mark, AES_LineElement_T& line, bool set_valid) {
  line.Valid = set_valid && mark.has_curve_vehicle_coord();
  line.ID = 1 + static_cast<uint8_t>(mark.id());
  line.Source = static_cast<uint8_t>(mark.source_type());
  line.Conf = (static_cast<uint8_t>(mark.source_type()) == 1) ? 90.0f : 50.0f;
  line.Color = MapLineColor(mark.color());
  line.Type = MapLineType(mark.type());
  line.Status = 0;  // Reserved
  if (line.Valid) {
    const auto& curve = mark.curve_vehicle_coord();
    line.LongDistToStart = curve.start();
    line.LongDistToEnd = curve.end();
    line.A0 = curve.c0();
    line.A1 = curve.c1();
    line.A2 = curve.c2();
    line.A3 = curve.c3();
  } else {
    line.LongDistToStart = 0.0f;
    line.LongDistToEnd = 0.0f;
    line.A0 = line.A1 = line.A2 = line.A3 = 0.0f;
  }
}

// Get inhibit flag: ESC activated or driver overtake
bool EaesController::GetInhibitFlag(HostContext& host, const AES_Line_T& lanes,
                                    AESStateMemory& state, float task_period_s)  {
  float curvature = EaesController::CurvatureEstimator(
      lanes.left.A2, lanes.right.A2, lanes.left.Valid, lanes.right.Valid);
  math_utils_.LowPassFilter(curvature, state.filtered_curvature, 0.2f,
                            task_period_s);
  host.estimated_radius_m = std::min(
      ((state.filtered_curvature == 0.0f) ? 9999.0f
                                          : 1.0f / state.filtered_curvature),
      9999.0f);

  ADEBUG << "eAES input summary: " << "estimated_radius_m="
         << host.estimated_radius_m;

  host.lane_width_m = EaesController::LaneWidthCalculator(
      lanes.left.A0, lanes.right.A0, lanes.left.Valid, lanes.right.Valid);

  ADEBUG << "eAES input summary: " << "lane_width_m=" << host.lane_width_m;

  float angle_diff = EaesController::LaneAngleDiffCalculator(
      lanes.left.A1, lanes.right.A1, lanes.left.Valid, lanes.right.Valid,
      lanes.next_left.A1, lanes.next_right.A1, lanes.next_left.Valid,
      lanes.next_right.Valid);
  auto alpha = [&]() {
    if (state.filtered_curvature > 0.05f)
      return 0.25f;
    else if (host.speed_mps * 3.6f > 80.0f)
      return 0.10f;
    else
      return 0.15f;
  };
  math_utils_.LowPassFilter(angle_diff, filtered_lane_angle_diff, alpha(),
                            task_period_s);
  host.lane_angle_diff_rad = filtered_lane_angle_diff;

  ADEBUG << "eAES input summary: " << "lane_angle_diff_rad="
         << host.lane_angle_diff_rad;

  float slope = EaesController::RoadSlopeCalculator(
      host.lf_wheel_speed_kph, host.lf_wheel_valid, host.lr_wheel_speed_kph,
      host.lr_wheel_valid, host.rf_wheel_speed_kph, host.rf_wheel_valid,
      host.rr_wheel_speed_kph, host.rr_wheel_valid, host.long_accel_mps2,
      task_period_s);
  math_utils_.LowPassFilter(slope, host.road_slope_deg, 0.2f, task_period_s);

  ADEBUG << "eAES input summary: " << "road_slope_deg=" << host.road_slope_deg;

  if (!state.emergency_brake_latched_ && host.speed_mps < 5.55f) {
    AINFO << "eAES speed_mps: " << host.speed_mps;
    return true;
  }
  if ((state.steering_returning_ || state.bsa_steering_active_n_1) && fabs(host.hand_torque_nm) > 6.0f) {
    hand_torque_cnt ++;
    if (hand_torque_cnt > 3)hand_torque_cnt = 50;
  } else {
      hand_torque_cnt --;
    if (hand_torque_cnt < 0)hand_torque_cnt = 0;
  }

  if (hand_torque_cnt >= 3) {
    AINFO << "eAES hand_torque: " << host.hand_torque_nm 
           << " , eAES hand_torque_cnt= " << hand_torque_cnt;
    return true;
  }
  return false;
}

// Calculate angle deviation (rad) between ego heading and lane lines, combining
// current and adjacent lane info
float EaesController::LaneAngleDiffCalculator(float left_a1, float right_a1, 
                                              bool left_valid, bool right_valid,
                                              float next_left_a1, float next_right_a1, 
                                              bool next_left_valid, bool next_right_valid) {
  float error1 = 0.0;
  float error2 = 0.0;

  // For various valid combinations, take the maximum deviation as result
  if (left_valid && next_left_valid && right_valid && next_right_valid) {
    error1 = fabsf(left_a1 - next_left_a1);
    error2 = fabsf(right_a1 - next_right_a1);
    return (error1 > error2) ? error1 : error2;
  } else if (left_valid && next_left_valid && right_valid &&
             !next_right_valid) {
    error1 = fabsf(left_a1 - next_left_a1);
    error2 = fabsf(left_a1 - right_a1);
    return (error1 > error2) ? error1 : error2;
  } else if (left_valid && !next_left_valid && right_valid &&
             next_right_valid) {
    error1 = fabsf(right_a1 - next_right_a1);
    error2 = fabsf(left_a1 - right_a1);
    return (error1 > error2) ? error1 : error2;
  } else if (left_valid && next_left_valid && !right_valid) {
    return fabsf(left_a1 - next_left_a1);
  } else if (right_valid && next_right_valid && !left_valid) {
    return fabsf(right_a1 - next_right_a1);
  } else if (left_valid && right_valid) {
    return fabsf(left_a1 - right_a1);
  } else {
    return 0.0f;
  }
}

// Calculate lane width: left lane A0 - right lane A0; return default 3.5m if
// invalid. Applies amplitude limiting and low-pass filtering to suppress
// sudden jumps caused by lane line ID switching.
float EaesController::LaneWidthCalculator(float left_a0, float right_a0, bool left_valid, bool right_valid) {
  float raw_width = 3.5f;  // default standard lane width
  if (left_valid && right_valid) {
    raw_width = left_a0 - right_a0;
  }

  // Amplitude limiting: clamp to a reasonable range.
  // Minimum = max(vehicle_width * 1.2, 3.0m), maximum = 5.0m.
  float min_width = std::max(host_.width_m * 1.2f, 3.0f);
  float max_width = 5.0f;
  raw_width = std::max(min_width, std::min(raw_width, max_width));

  // Low-pass filter to smooth out transient jumps
  MathUtils::LowPassFilter(raw_width, filtered_lane_width_, 0.5f, task_period_s_);

  return filtered_lane_width_;
}

// Estimate road curvature: sum of absolute values of left/right lane A2
// coefficients (half curvature); double if only one side valid
float EaesController::CurvatureEstimator(float left_a2, float right_a2, bool left_valid, bool right_valid) {
  if (left_valid && right_valid)
    return fabsf(left_a2) + fabsf(right_a2);
  else if (left_valid && !right_valid)
    return 2.0f * fabsf(left_a2);
  else if (!left_valid && right_valid)
    return 2.0f * fabsf(right_a2);
  else
    return 0.0f;
}

// Calculate road slope (degrees) based on wheel speed differentiation and
// longitudinal acceleration, using a lookup table to compensate pitch angle.
float EaesController::RoadSlopeCalculator(float lf_spd_kph, bool lf_valid,
                                          float lr_spd_kph, bool lr_valid,
                                          float rf_spd_kph, bool rf_valid,
                                          float rr_spd_kph, bool rr_valid,
                                          float long_accel_mps2,
                                          float task_period_s) {
  // If any wheel speed is invalid, cannot compute; reset and return 0
  if (!lf_valid || !lr_valid || !rf_valid || !rr_valid) {
    return 0.0f;
  }

  // Average wheel speed (km/h) to m/s
  float avg_whl_spd_kph =
      (lf_spd_kph + lr_spd_kph + rf_spd_kph + rr_spd_kph) / 4.0f;
  float avg_whl_spd_mps = avg_whl_spd_kph / 3.6f;
  float long_accel_from_whl_spd = 0.0f;

  // Longitudinal acceleration derived from wheel speed differentiation (set to
  // zero on first call)
  if (prev_long_accel_from_whl_spd_ < -0.5f) {
    long_accel_from_whl_spd = 0.0f;
  } else {
    long_accel_from_whl_spd =
        (avg_whl_spd_mps - prev_long_accel_from_whl_spd_) / task_period_s;
  }
  prev_long_accel_from_whl_spd_ = avg_whl_spd_mps;

  // Lookup table: wheel speed differential -> pitch compensation (radians)
  const float x_table[] = {-10, -9, -8, -7, -6, -5, -4, -3, -2, -1, 0,
                           1,   2,  3,  4,  5,  6,  7,  8,  9,  10};
  const float y_table[] = {
      -0.071224f, -0.068358f, -0.065493f, -0.060119f, -0.05797f, -0.051522f,
      -0.046149f, -0.032537f, -0.019478f, -0.012164f, 0.0f,      0.01f,
      0.02f,      0.03f,      0.03f,      0.03f,      0.03f,     0.03f,
      0.03f,      0.03f,      0.03f};
  int table_size = sizeof(x_table) / sizeof(x_table[0]);
  float pitch_compensation_table = math_utils_.LinearInterpolation(
      long_accel_from_whl_spd, x_table, y_table, table_size);
  float pitch_compensation = sinf(pitch_compensation_table) * 9.8f;
  float temp_value =
      long_accel_from_whl_spd + long_accel_mps2 + pitch_compensation;
  float slope_rad = asinf(temp_value / 9.8f);

  return slope_rad * RAD_TO_DEG_F;
}

// Get fault flag: system fault or sensor fault
bool EaesController::GetFaultFlag() const { return false; }

// Get eAES switch status:
int EaesController::GetEAESSwitch() const { return 1; }

void EaesController::Display() {

  AINFO << "eAES input summary: " 
         << "spd_mps=" << host_.speed_mps 
         << ", head=" << host_.heading * RAD_TO_DEG_F
         << ", abs_head=" << host_.abs_heading * RAD_TO_DEG_F
         << ", yaw_rate_rps=" << host_.yaw_rate_rps
         << ", Ax_mps2=" << host_.long_accel_mps2
         << ", Ay_mps2=" << host_.lat_accel_mps2;
  AINFO  << "eAES input summary: " 
         << ", hand_torq_nm=" << host_.hand_torque_nm
         << ", steer_angle_deg=" << host_.steer_angle_deg
         << ", steer_angle_spd_dps=" << host_.steer_angle_speed_dps
         << ", turn_left_light=" << host_.turn_left_light_signal
         << ", turn_right_light=" << host_.turn_right_light_signal
         << ", emergency_light=" << host_.emergency_light_signal;
  AINFO << "eAES input summary: " 
         << "length_m=" << host_.length_m << ", width_m=" << host_.width_m
         << ", wheelbase_m=" << host_.wheelbase_m
         << ", front_overhang_m=" << host_.front_overhang_m;
  AINFO << "control: steering_offset_deg= " << state_.steering_offset_deg;
  ADEBUG << "eAES left lane: " << "valid=" << lanes_.left.Valid
         << ", ID=" << static_cast<int>(lanes_.left.ID)
         << ", source=" << static_cast<int>(lanes_.left.Source)
         << ", type=" << static_cast<int>(lanes_.left.Type)
         << ", color=" << static_cast<int>(lanes_.left.Color)
         << ", conf=" << lanes_.left.Conf
         << ", status=" << static_cast<int>(lanes_.left.Status)
         << ", start_m=" << lanes_.left.LongDistToStart
         << ", end_m=" << lanes_.left.LongDistToEnd << ", A0=" << lanes_.left.A0
         << ", A1=" << lanes_.left.A1 << ", A2=" << lanes_.left.A2
         << ", A3=" << lanes_.left.A3;
  ADEBUG << "eAES right lane: " << "valid=" << lanes_.right.Valid
         << ", ID=" << static_cast<int>(lanes_.right.ID)
         << ", source=" << static_cast<int>(lanes_.right.Source)
         << ", type=" << static_cast<int>(lanes_.right.Type)
         << ", color=" << static_cast<int>(lanes_.right.Color)
         << ", conf=" << lanes_.right.Conf
         << ", status=" << static_cast<int>(lanes_.right.Status)
         << ", start_m=" << lanes_.right.LongDistToStart
         << ", end_m=" << lanes_.right.LongDistToEnd
         << ", A0=" << lanes_.right.A0 << ", A1=" << lanes_.right.A1
         << ", A2=" << lanes_.right.A2 << ", A3=" << lanes_.right.A3;
  ADEBUG << "eAES nextleft lane: " << "valid=" << lanes_.next_left.Valid
         << ", ID=" << static_cast<int>(lanes_.next_left.ID)
         << ", source=" << static_cast<int>(lanes_.next_left.Source)
         << ", type=" << static_cast<int>(lanes_.next_left.Type)
         << ", color=" << static_cast<int>(lanes_.next_left.Color)
         << ", conf=" << lanes_.next_left.Conf
         << ", status=" << static_cast<int>(lanes_.next_left.Status)
         << ", start_m=" << lanes_.next_left.LongDistToStart
         << ", end_m=" << lanes_.next_left.LongDistToEnd
         << ", A0=" << lanes_.next_left.A0 << ", A1=" << lanes_.next_left.A1
         << ", A2=" << lanes_.next_left.A2 << ", A3=" << lanes_.next_left.A3;
  ADEBUG << "eAES nextright lane: " << "valid=" << lanes_.next_right.Valid
         << ", ID=" << static_cast<int>(lanes_.next_right.ID)
         << ", source=" << static_cast<int>(lanes_.next_right.Source)
         << ", type=" << static_cast<int>(lanes_.next_right.Type)
         << ", color=" << static_cast<int>(lanes_.next_right.Color)
         << ", conf=" << lanes_.next_right.Conf
         << ", status=" << static_cast<int>(lanes_.next_right.Status)
         << ", start_m=" << lanes_.next_right.LongDistToStart
         << ", end_m=" << lanes_.next_right.LongDistToEnd
         << ", A0=" << lanes_.next_right.A0 << ", A1=" << lanes_.next_right.A1
         << ", A2=" << lanes_.next_right.A2 << ", A3=" << lanes_.next_right.A3;
  ADEBUG << "eAES left_edge lane: " << "valid=" << lanes_.left_edge.Valid
         << ", ID=" << static_cast<int>(lanes_.left_edge.ID)
         << ", source=" << static_cast<int>(lanes_.left_edge.Source)
         << ", type=" << static_cast<int>(lanes_.left_edge.Type)
         << ", color=" << static_cast<int>(lanes_.left_edge.Color)
         << ", conf=" << lanes_.left_edge.Conf
         << ", status=" << static_cast<int>(lanes_.left_edge.Status)
         << ", start_m=" << lanes_.left_edge.LongDistToStart
         << ", end_m=" << lanes_.left_edge.LongDistToEnd
         << ", A0=" << lanes_.left_edge.A0 << ", A1=" << lanes_.left_edge.A1
         << ", A2=" << lanes_.left_edge.A2 << ", A3=" << lanes_.left_edge.A3;
  ADEBUG << "eAES right_edge lane: " << "valid=" << lanes_.right_edge.Valid
         << ", ID=" << static_cast<int>(lanes_.right_edge.ID)
         << ", source=" << static_cast<int>(lanes_.right_edge.Source)
         << ", type=" << static_cast<int>(lanes_.right_edge.Type)
         << ", color=" << static_cast<int>(lanes_.right_edge.Color)
         << ", conf=" << lanes_.right_edge.Conf
         << ", status=" << static_cast<int>(lanes_.right_edge.Status)
         << ", start_m=" << lanes_.right_edge.LongDistToStart
         << ", end_m=" << lanes_.right_edge.LongDistToEnd
         << ", A0=" << lanes_.right_edge.A0 << ", A1=" << lanes_.right_edge.A1
         << ", A2=" << lanes_.right_edge.A2 << ", A3=" << lanes_.right_edge.A3;
  ADEBUG << "eAES fusion[0]: " 
         << "valid=" << (objects_.fusion[0].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[0].ID)
         << ", type=" << static_cast<int>(objects_.fusion[0].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[0].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[0].MotionState)
         << ", width=" << objects_.fusion[0].Width
         << ", length=" << objects_.fusion[0].Length
         << ", angle=" << objects_.fusion[0].Angle
         << ", pos_x=" << objects_.fusion[0].PosnX
         << ", pos_y=" << objects_.fusion[0].PosnY
         << ", box_LB_x=" << objects_.fusion[0].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[0].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[0].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[0].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[0].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[0].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[0].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[0].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[0].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[0].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[0].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[1]: " 
         << "valid=" << (objects_.fusion[1].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[1].ID)
         << ", type=" << static_cast<int>(objects_.fusion[1].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[1].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[1].MotionState)
         << ", width=" << objects_.fusion[1].Width
         << ", length=" << objects_.fusion[1].Length
         << ", angle=" << objects_.fusion[1].Angle
         << ", pos_x=" << objects_.fusion[1].PosnX
         << ", pos_y=" << objects_.fusion[1].PosnY
         << ", box_LB_x=" << objects_.fusion[1].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[1].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[1].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[1].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[1].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[1].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[1].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[1].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[1].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[1].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[1].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[2]: " 
         << "valid=" << (objects_.fusion[2].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[2].ID)
         << ", type=" << static_cast<int>(objects_.fusion[2].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[2].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[2].MotionState)
         << ", width=" << objects_.fusion[2].Width
         << ", length=" << objects_.fusion[2].Length
         << ", angle=" << objects_.fusion[2].Angle
         << ", pos_x=" << objects_.fusion[2].PosnX
         << ", pos_y=" << objects_.fusion[2].PosnY
         << ", box_LB_x=" << objects_.fusion[2].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[2].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[2].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[2].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[2].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[2].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[2].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[2].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[2].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[2].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[2].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[3]: " 
         << "valid=" << (objects_.fusion[3].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[3].ID)
         << ", type=" << static_cast<int>(objects_.fusion[3].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[3].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[3].MotionState)
         << ", width=" << objects_.fusion[3].Width
         << ", length=" << objects_.fusion[3].Length
         << ", angle=" << objects_.fusion[3].Angle
         << ", pos_x=" << objects_.fusion[3].PosnX
         << ", pos_y=" << objects_.fusion[3].PosnY
         << ", box_LB_x=" << objects_.fusion[3].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[3].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[3].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[3].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[3].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[3].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[3].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[3].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[3].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[3].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[3].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[4]: " 
         << "valid=" << (objects_.fusion[4].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[4].ID)
         << ", type=" << static_cast<int>(objects_.fusion[4].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[4].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[4].MotionState)
         << ", width=" << objects_.fusion[4].Width
         << ", length=" << objects_.fusion[4].Length
         << ", angle=" << objects_.fusion[4].Angle
         << ", pos_x=" << objects_.fusion[4].PosnX
         << ", pos_y=" << objects_.fusion[4].PosnY
         << ", box_LB_x=" << objects_.fusion[4].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[4].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[4].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[4].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[4].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[4].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[4].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[4].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[4].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[4].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[4].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[5]: " 
         << "valid=" << (objects_.fusion[5].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[5].ID)
         << ", type=" << static_cast<int>(objects_.fusion[5].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[5].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[5].MotionState)
         << ", width=" << objects_.fusion[5].Width
         << ", length=" << objects_.fusion[5].Length
         << ", angle=" << objects_.fusion[5].Angle
         << ", pos_x=" << objects_.fusion[5].PosnX
         << ", pos_y=" << objects_.fusion[5].PosnY
         << ", box_LB_x=" << objects_.fusion[5].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[5].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[5].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[5].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[5].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[5].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[5].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[5].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[5].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[5].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[5].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[6]: " 
         << "valid=" << (objects_.fusion[6].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[6].ID)
         << ", type=" << static_cast<int>(objects_.fusion[6].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[6].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[6].MotionState)
         << ", width=" << objects_.fusion[6].Width
         << ", length=" << objects_.fusion[6].Length
         << ", angle=" << objects_.fusion[6].Angle
         << ", pos_x=" << objects_.fusion[6].PosnX
         << ", pos_y=" << objects_.fusion[6].PosnY
         << ", box_LB_x=" << objects_.fusion[6].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[6].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[6].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[6].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[6].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[6].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[6].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[6].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[6].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[6].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[6].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[7]: " 
         << "valid=" << (objects_.fusion[7].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[7].ID)
         << ", type=" << static_cast<int>(objects_.fusion[7].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[7].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[7].MotionState)
         << ", width=" << objects_.fusion[7].Width
         << ", length=" << objects_.fusion[7].Length
         << ", angle=" << objects_.fusion[7].Angle
         << ", pos_x=" << objects_.fusion[7].PosnX
         << ", pos_y=" << objects_.fusion[7].PosnY
         << ", box_LB_x=" << objects_.fusion[7].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[7].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[7].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[7].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[7].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[7].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[7].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[7].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[7].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[7].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[7].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[8]: " 
         << "valid=" << (objects_.fusion[8].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[8].ID)
         << ", type=" << static_cast<int>(objects_.fusion[8].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[8].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[8].MotionState)
         << ", width=" << objects_.fusion[8].Width
         << ", length=" << objects_.fusion[8].Length
         << ", angle=" << objects_.fusion[8].Angle
         << ", pos_x=" << objects_.fusion[8].PosnX
         << ", pos_y=" << objects_.fusion[8].PosnY
         << ", box_LB_x=" << objects_.fusion[8].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[8].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[8].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[8].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[8].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[8].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[8].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[8].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[8].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[8].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[8].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[9]: " 
         << "valid=" << (objects_.fusion[9].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[9].ID)
         << ", type=" << static_cast<int>(objects_.fusion[9].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[9].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[9].MotionState)
         << ", width=" << objects_.fusion[9].Width
         << ", length=" << objects_.fusion[9].Length
         << ", angle=" << objects_.fusion[9].Angle
         << ", pos_x=" << objects_.fusion[9].PosnX
         << ", pos_y=" << objects_.fusion[9].PosnY
         << ", box_LB_x=" << objects_.fusion[9].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[9].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[9].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[9].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[9].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[9].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[9].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[9].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[9].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[9].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[9].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[10]: " 
         << "valid=" << (objects_.fusion[10].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[10].ID)
         << ", type=" << static_cast<int>(objects_.fusion[10].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[10].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[10].MotionState)
         << ", width=" << objects_.fusion[10].Width
         << ", length=" << objects_.fusion[10].Length
         << ", angle=" << objects_.fusion[10].Angle
         << ", pos_x=" << objects_.fusion[10].PosnX
         << ", pos_y=" << objects_.fusion[10].PosnY
         << ", box_LB_x=" << objects_.fusion[10].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[10].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[10].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[10].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[10].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[10].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[10].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[10].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[10].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[10].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[10].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[11]: " 
         << "valid=" << (objects_.fusion[11].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[11].ID)
         << ", type=" << static_cast<int>(objects_.fusion[11].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[11].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[11].MotionState)
         << ", width=" << objects_.fusion[11].Width
         << ", length=" << objects_.fusion[11].Length
         << ", angle=" << objects_.fusion[11].Angle
         << ", pos_x=" << objects_.fusion[11].PosnX
         << ", pos_y=" << objects_.fusion[11].PosnY
         << ", box_LB_x=" << objects_.fusion[11].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[11].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[11].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[11].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[11].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[11].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[11].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[11].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[11].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[11].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[11].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[12]: " 
         << "valid=" << (objects_.fusion[12].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[12].ID)
         << ", type=" << static_cast<int>(objects_.fusion[12].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[12].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[12].MotionState)
         << ", width=" << objects_.fusion[12].Width
         << ", length=" << objects_.fusion[12].Length
         << ", angle=" << objects_.fusion[12].Angle
         << ", pos_x=" << objects_.fusion[12].PosnX
         << ", pos_y=" << objects_.fusion[12].PosnY
         << ", box_LB_x=" << objects_.fusion[12].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[12].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[12].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[12].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[12].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[12].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[12].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[12].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[12].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[12].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[12].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[13]: " 
         << "valid=" << (objects_.fusion[13].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[13].ID)
         << ", type=" << static_cast<int>(objects_.fusion[13].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[13].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[13].MotionState)
         << ", width=" << objects_.fusion[13].Width
         << ", length=" << objects_.fusion[13].Length
         << ", angle=" << objects_.fusion[13].Angle
         << ", pos_x=" << objects_.fusion[13].PosnX
         << ", pos_y=" << objects_.fusion[13].PosnY
         << ", box_LB_x=" << objects_.fusion[13].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[13].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[13].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[13].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[13].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[13].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[13].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[13].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[13].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[13].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[13].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[14]: " 
         << "valid=" << (objects_.fusion[14].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[14].ID)
         << ", type=" << static_cast<int>(objects_.fusion[14].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[14].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[14].MotionState)
         << ", width=" << objects_.fusion[14].Width
         << ", length=" << objects_.fusion[14].Length
         << ", angle=" << objects_.fusion[14].Angle
         << ", pos_x=" << objects_.fusion[14].PosnX
         << ", pos_y=" << objects_.fusion[14].PosnY
         << ", box_LB_x=" << objects_.fusion[14].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[14].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[14].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[14].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[14].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[14].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[14].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[14].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[14].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[14].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[14].AccelX_Rel_mps2;
  ADEBUG << "eAES fusion[15]: " 
         << "valid=" << (objects_.fusion[15].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects_.fusion[15].ID)
         << ", type=" << static_cast<int>(objects_.fusion[15].Type)
         << ", scene=" << static_cast<int>(objects_.fusion[15].SceneType)
         << ", motion=" << static_cast<int>(objects_.fusion[15].MotionState)
         << ", width=" << objects_.fusion[15].Width
         << ", length=" << objects_.fusion[15].Length
         << ", angle=" << objects_.fusion[15].Angle
         << ", pos_x=" << objects_.fusion[15].PosnX
         << ", pos_y=" << objects_.fusion[15].PosnY
         << ", box_LB_x=" << objects_.fusion[15].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects_.fusion[15].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects_.fusion[15].Box_RightTop_LongDist
         << ", box_RT_y=" << objects_.fusion[15].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects_.fusion[15].VelX_Abs_mps
         << ", vel_abs_y=" << objects_.fusion[15].VelY_Abs_mps
         << ", acc_abs_x=" << objects_.fusion[15].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects_.fusion[15].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects_.fusion[15].VelX_Rel_mps
         << ", vel_rel_y=" << objects_.fusion[15].VelY_Rel_mps
         << ", acc_rel_x=" << objects_.fusion[15].AccelX_Rel_mps2;
}

}  // namespace safety
}  // namespace deepway