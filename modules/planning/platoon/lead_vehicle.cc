/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/lead_vehicle.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/math/math_utils.h"
#include "common/logger.h"
#include "common/util/coordinate.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "pnc_map/pure_pursuite_controller.h"
#include "common/third_party/dubins/dubins.h"
#include "common/time/time.h"
#include "common/util/truck_helper.h"
#include "common/alarm/alarm.h"
#include "common/planning_gflags/planning_gflags.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "common/util/coordinate.h"
#include "common/gflags/global_gflags.h"
#include "common/interface/ros/slave_topic.h"

namespace deepway {
namespace planning {

namespace {
  constexpr double kRetainLength = 50.0;
  // 历史/补充路径在自车身后最多留多远（纵向），正常裁剪后只有约 50 m
  constexpr double kMaxBehindEgoLength = 80.0;
  constexpr double kReferenceLineMaxLength = 200.0;
  constexpr double kLeaderNearStationarySpeed = 10.0/3.6;
  constexpr double kMinFoldBackSegmentLength = 0.1;
  constexpr double kFoldBackCosThreshold = -0.3;
  // V2V 灯态会闪断，不超过该时长的灭灯不算变道结束。
  constexpr double kMaxTurnSignalGap = 1.0;
  // Source-calibrated upper bound for lead-vehicle history knot spacing.
  constexpr double kMaxHistorySampleIntervalM = 11.0;
  // Reject normalized heading changes strictly greater than 90 degrees (rad).
  constexpr double kMaxHistoryHeadingDiff = M_PI / 2.0;
  // 领航车突跳门限：相对上一帧可信位姿按车速外推后的偏差，基础值 + 每秒放宽量。
  constexpr double kPoseJumpLat = 3.0;              // m
  constexpr double kPoseJumpLatRate = 1.0;          // m/s
  constexpr double kPoseJumpLon = 10.0;             // m
  constexpr double kPoseJumpLonRate = 2.0;          // m/s
  constexpr double kPoseJumpHeading = M_PI / 9.0;   // 20°
  constexpr double kPoseJumpHeadingRate = M_PI / 9.0;  // 20°/s
  // 突跳持续这么久且数据自身连续，认作真实变化，换成新基准
  constexpr double kPoseJumpRebaseTime = 0.5;       // s
  // 感知带的自车位姿与自车定位的偏差上限：基础值 + 车速 × 系数，单位 m / s。
  constexpr double kLocalizePoseBaseDiff = 2.0;
  constexpr double kLocalizePoseDiffPerSpeed = 0.4;
  // V2V 断开时 EM 给的加速度
  constexpr double kNoV2vAcceleration = -99.0;
  // 感知位置估加速度：1.5 s 窗口、至少 1 s 跨度和 8 个样本；
  // 相邻两帧位移超过 车速×dt + 2 m 算跳变，样本重来。
  constexpr double kPerceptionAccWindow = 1.5;          // s
  constexpr double kPerceptionAccMinSpan = 1.0;         // s
  constexpr std::size_t kPerceptionAccMinSamples = 8;
  constexpr double kPerceptionAccJumpDist = 2.0;        // m
  constexpr bool kEnableLowSpeedFitParamsPostProcess = true;
  constexpr double kFitParamsTransitionStartSpeedKph = 15.0;
  constexpr double kFitParamsTransitionEndSpeedKph = 20.0;
  constexpr double kFitParamsTransitionExponent = 1.5;
  constexpr double kLowSpeedFitWeight = 0.15;
  constexpr double kNormalFitWeight = 0.01;
  constexpr double kLowSpeedFitSegmentLength = 3.5;
  constexpr double kNormalFitSegmentLength = 5.0;
  using SXYPoint = LeadVehicle::SXYPoint;
  using SLPoint = pnc::SLPoint;

  bool IsHistoryHeadingJump(const double previous_theta,
                           const double current_theta) {
    if (!std::isfinite(previous_theta) || !std::isfinite(current_theta)) {
      return true;
    }
    return std::fabs(pnc::NormalizeAngle(current_theta - previous_theta)) >
           kMaxHistoryHeadingDiff;
  }

  void ApplyLowSpeedFitParamsPostProcess(
      const double ego_speed, double* const weight,
      double* const segment_length) {
    if (!kEnableLowSpeedFitParamsPostProcess || weight == nullptr ||
        segment_length == nullptr || !std::isfinite(ego_speed)) {
      return;
    }

    const double speed_kph = ego_speed * 3.6;
    if (speed_kph >= kFitParamsTransitionEndSpeedKph) {
      return;
    }

    const double speed_ratio = std::clamp(
        (speed_kph - kFitParamsTransitionStartSpeedKph) /
            (kFitParamsTransitionEndSpeedKph -
             kFitParamsTransitionStartSpeedKph),
        0.0, 1.0);
    const double transition_ratio =
        1.0 - std::pow(1.0 - speed_ratio, kFitParamsTransitionExponent);
    *weight = kLowSpeedFitWeight +
              transition_ratio * (kNormalFitWeight - kLowSpeedFitWeight);
    *segment_length =
        kLowSpeedFitSegmentLength +
        transition_ratio *
            (kNormalFitSegmentLength - kLowSpeedFitSegmentLength);
  }
}

LeadVehicle::LeadReferenceFitStateMachine::Result
LeadVehicle::LeadReferenceFitStateMachine::Update(
    const double now, const bool turn_enter, const double ego_speed,
    const double motion_kappa, const double steering_kappa,
    const double normal_weight, const double normal_segment_length) {
  if (has_last_update_time_ &&
      (now < last_update_time_ || now - last_update_time_ > kMaxUpdateGap)) {
    Reset();
  }
  last_update_time_ = now;
  has_last_update_time_ = true;

  if (state_ == State::NORMAL) {
    if (turn_enter) {
      state_ = State::LOW_SPEED_TURN;
      recovery_count_ = 0;
    }
  } else if (turn_enter) {
    recovery_count_ = 0;
  } else if (std::isfinite(motion_kappa) &&
             std::isfinite(steering_kappa) &&
             std::fabs(motion_kappa) < kTurnExitKappa &&
             std::fabs(steering_kappa) < kTurnExitKappa) {
    ++recovery_count_;
    if (recovery_count_ >= kTurnExitFrameCount) {
      state_ = State::NORMAL;
      recovery_count_ = 0;
    }
  } else {
    recovery_count_ = 0;
  }

  Result result;
  result.active = state_ == State::LOW_SPEED_TURN;
  if (!result.active) {
    return result;
  }

  result.weight = kSpecialWeight;
  result.segment_length = kSpecialSegmentLength;
  if (kEnableContinuousSpeedInterpolation) {
    const double interpolation_ratio = std::clamp(
        (ego_speed - kInterpolationStartSpeed) /
            (kInterpolationEndSpeed - kInterpolationStartSpeed),
        0.0, 1.0);
    result.weight =
        kSpecialWeight + interpolation_ratio *
                             (normal_weight - kSpecialWeight);
    result.segment_length =
        kSpecialSegmentLength +
        interpolation_ratio *
            (normal_segment_length - kSpecialSegmentLength);
  }
  return result;
}

void LeadVehicle::LeadReferenceFitStateMachine::Reset() {
  state_ = State::NORMAL;
  recovery_count_ = 0;
  last_update_time_ = 0.0;
  has_last_update_time_ = false;
}

bool LeadVehicle::ChooseLeadVehicle(
    const pnc::LeadVehicles& lead_vehicles,
    const pnc::PlatoonState& platoon_state,
    pnc::LeadVehicle* const lead_vehicle_ptr) {
  if (lead_vehicle_ptr == nullptr) {
    return false;
  }

  int lead_vehicle_id = 99990;
  if (platoon_state.has_vehicle_pos()) {
    lead_vehicle_id = int(99990) + platoon_state.vehicle_pos() - 1;
  }

  for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
    if (lead_vehicle_id == lead_vehicle.id()) {
      *lead_vehicle_ptr = lead_vehicle;
      return true;
    }
  }
  AWARN << "cannot find lead vehicle by ego's order";

  return false;
}

void LeadVehicle::UpdateInfo(const double planning_start_time,
                             const pnc::LeadVehicles& lead_vehicles,
                             const pnc::PlatoonState& platoon_state,
                             const pnc::Localization& v2v_localization) {
  if (!lead_vehicles.has_header() ||
      !lead_vehicles.header().has_timestamp_sec()) {
    reset();
    return;
  }
  lead_vehicle_timestamp_ = lead_vehicles.header().timestamp_sec();

  const pnc::LocalizePose ego_pose = TruckStateProvider::localize_pose();
  bool use_ego_localize_pose = true;
  if (lead_vehicles.has_localization_pose() &&
      lead_vehicles.localization_pose().x() != 0.0) {
    use_ego_localize_pose = false;
    // 只在从板上查新鲜度：感知在从板用主板定位填这个字段，主板挂了它会冻在一个
    // 合法旧值上不动，非 0 判据挡不住。正常偏差 ≈ 车速 × 0.26s。
    if (pnc::IsSlaveBoard()) {
      const double pose_diff =
          std::hypot(lead_vehicles.localization_pose().x() - ego_pose.x,
                     lead_vehicles.localization_pose().y() - ego_pose.y);
      const double pose_diff_limit =
          kLocalizePoseBaseDiff +
          std::fabs(TruckStateProvider::speed()) * kLocalizePoseDiffPerSpeed;
      if (pose_diff >= pose_diff_limit) {
        use_ego_localize_pose = true;
        AERROR << "Lead vehicles localization_pose is stale, diff: " << pose_diff
               << ", limit: " << pose_diff_limit << ", use ego localize pose.";
      }
    }
  }
  if (use_ego_localize_pose) {
    prediction_localize_.set_x(ego_pose.x);
    prediction_localize_.set_y(ego_pose.y);
    prediction_localize_.set_theta(ego_pose.heading);
  } else {
    prediction_localize_ = lead_vehicles.localization_pose();
  }

  if (!ChooseLeadVehicle(lead_vehicles, platoon_state, &info_)) {
    reset();
    return;
  }

  CheckIsOnHighway();

  reference_line_ = ReferenceLine();
  const std::string selected_leader_id = std::to_string(info_.id());
  if (!id_.empty() && id_ != selected_leader_id) {
    reference_fit_state_machine_.Reset();
    v2v_speed_history_.clear();
    perception_pose_samples_.clear();
    has_last_legal_pose_ = false;
    has_last_raw_pose_ = false;
    pose_jump_start_time_ = -1.0;
  }
  id_ = selected_leader_id;
  lane_id_ = "";
  message_source_ = info_.message_source();
  ADEBUG << "message_source_: " << message_source_;

  planning_start_time_ = planning_start_time;
  width_ = info_.width();
  length_ = info_.length();
  speed_ = info_.speed();
  is_trailer_valided_ = info_.tralier_valid();

  const bool is_v2v_localization_valid =
      v2v_localization.has_header() &&
      std::fabs(planning_start_time -
                v2v_localization.header().timestamp_sec()) <
          FLAGS_v2v_localize_msg_delay_threshold;
  ADEBUG << "v2v a, em a: " << v2v_localization.linear_acceleration().x()
         << ", " << info_.accelerate()
         << ", v2v valid: " << is_v2v_localization_valid;

  double current_acc = 0.0;
  if (FLAGS_enable_direct_use_v2v_acceleration && is_v2v_localization_valid &&
      info_.accelerate() != kNoV2vAcceleration) {
    current_acc = FilterV2vAcceleration(v2v_localization);
  } else {
    current_acc = info_.accelerate();
  }
  // V2V 断开时 CACC 没了加速度前馈，改用感知位置估计，只取减速
  is_v2v_lost_ = info_.accelerate() == kNoV2vAcceleration;
  const double measure_time =
      lead_vehicles.header().lidar_timestamp() > 0
          ? lead_vehicles.header().lidar_timestamp() * 1e-9
          : lead_vehicle_timestamp_;
  double perception_acc = 0.0;
  const bool has_perception_acc =
      EstimatePerceptionAcceleration(measure_time, &perception_acc);
  if (is_v2v_lost_ && has_perception_acc) {
    current_acc = std::min(perception_acc, 0.0);
  }
  ADEBUG << "v2v lost: " << is_v2v_lost_
         << ", perception acc: " << perception_acc
         << ", ready: " << has_perception_acc;

  const double kMaxAccChange = 4.0;
  double acc_diff = std::fabs(prev_accelerate_ - current_acc);
  if (current_acc <= 5.0 && current_acc >= -10.0 && acc_diff <= kMaxAccChange) {
    accelerate_ = current_acc;
    is_acc_invalid_ = false;
    ADEBUG << "accelerate is valid";
  } else {
    accelerate_ = 0.0;
    is_acc_invalid_ = true;
    ADEBUG << "accelerate is invalid !!!";
  }
  ADEBUG << "current_acc: " << current_acc;
  ADEBUG << "prev_accelerate_, accelerate_: " << prev_accelerate_ << ", "
         << accelerate_;

  prev_accelerate_ = accelerate_;
  

  steer_angle_ = info_.steer_info().steer_angle_actual();
  is_valided_ = true;

  is_high_beam_light_on_ = info_.vehicle_body_info().high_beam_signal();
  is_low_beam_light_on_ = info_.vehicle_body_info().low_beam_signal();
  is_emergency_light_on_ = info_.vehicle_body_info().emergency_light_signal();
  is_horn_on_ = info_.vehicle_body_info().horn();
  is_wiper_on_ = info_.vehicle_body_info().wiper();
  if (info_.vehicle_body_info().left_turn_signal() && 
      info_.vehicle_body_info().right_turn_signal()) {
    AERROR << "Lead Vehicle turn singal error: both LEFT and RIGHT!";
    current_turn_signal_ = TurnSignal::TURN_NONE;
  } else if (info_.vehicle_body_info().left_turn_signal()) {
    current_turn_signal_ = TurnSignal::TURN_LEFT;
  } else if (info_.vehicle_body_info().right_turn_signal()) {
    current_turn_signal_ = TurnSignal::TURN_RIGHT;
  } else {
    current_turn_signal_ = TurnSignal::TURN_NONE;
  }

  origin_ = Vec2d(TruckStateProvider::localize_pose().x,
                  TruckStateProvider::localize_pose().y);
  ego_heading_ = TruckStateProvider::localize_pose().heading;

  set_current_localize();
  HandlePoseHistory();
  HandleSpeedHistory();
  DataStatistics();
  // DrawDebugInfo();
  set_history_trajectory();
  set_prediction_trajectory();
  CreateObstacle();
  CreateTractorTrailerObstacle();
}

void LeadVehicle::reset() {
  reference_fit_state_machine_.Reset();
  v2v_speed_history_.clear();
  perception_pose_samples_.clear();
  is_v2v_lost_ = false;
  id_ = "";
  lane_id_ = "";
  last_lane_id_ = "";
  is_valided_ = false;

  histroy_trajectory_.clear();
  history_datas_.clear();
  prediction_trajectroy_.clear();

  supplement_points_.clear();
  last_history_s_ = 0.0;
  forward_s_ = 0.0;
  jump_count_ = 0;
  has_last_legal_pose_ = false;
  is_pose_jump_ = false;
  pose_jump_check_time_ = -1.0;
  has_last_raw_pose_ = false;
  pose_jump_start_time_ = -1.0;
  // 补充路径的拟合状态也清掉，接管后重新激活和刚启动一致
  last_supplement_coeffs_.resize(0);
  last_supplement_method_ = Method::NO_METHOD;
  last_ego_ref_line_id_ = "";
  last_retain_s_ = 0.0;

  is_lane_change_ = false;
  lane_change_direction_ = pnc::TurnSignal::TURN_NONE;
  last_lane_change_direction_ = TurnSignal::TURN_NONE;
  lane_change_end_time_ = -1.0;
  reference_line_ = ReferenceLine();
}

void LeadVehicle::HandlePoseHistory() {
  PoseInfo lv_pose(current_localize_.x(), current_localize_.y(), current_localize_.theta(), 0.0);
  PoseInfo ego_pose(origin_.x(), origin_.y(), ego_heading_, 0.0);

  is_lead_vailed_ = std::fabs(lv_pose.x) > pnc::kMathEpsilon ||
                    std::fabs(lv_pose.y) > pnc::kMathEpsilon;
  is_ego_vailed_ = std::fabs(ego_pose.x) > pnc::kMathEpsilon ||
                   std::fabs(ego_pose.y) > pnc::kMathEpsilon;
  
  if (is_ego_vailed_) {
    if (ego_pose_his_.empty()) {
      ego_pose.s = 0.0;
    } else {
      ego_pose.s = ego_pose_his_.back().s + std::hypot(ego_pose.x - ego_pose_his_.back().x,
                                                       ego_pose.y - ego_pose_his_.back().y);
    }

    if (ego_pose_his_.empty() || ego_pose.s - ego_pose_his_.back().s > 0.5 - pnc::kMathEpsilon) {
      ego_pose_his_.push_back(ego_pose);
    }

    if (!ego_pose_his_.empty() && ego_pose_his_.back().s > 50.0 + pnc::kMathEpsilon) {
      double delete_s = ego_pose_his_.back().s - 50.0;
      auto iter = ego_pose_his_.begin();
      while (iter != ego_pose_his_.end() && 
             iter->s < delete_s - pnc::kMathEpsilon) {
        ++iter;
      }
      ego_pose_his_.erase(ego_pose_his_.begin(), iter);

      if (!ego_pose_his_.empty()) {
        double start_s = ego_pose_his_.front().s;
        for (auto& pt : ego_pose_his_) {
          pt.s -= start_s;
        }
      }
    }
  }

  if (is_lead_vailed_) {
    if (lv_pose_his_.empty()) {
      lv_pose.s = 0.0;
    } else {
      lv_pose.s = lv_pose_his_.back().s + 
                      std::hypot(lv_pose.x - lv_pose_his_.back().x,
                                 lv_pose.y - lv_pose_his_.back().y);
    }
    if (lv_pose_his_.empty() ||
        lv_pose.s - lv_pose_his_.back().s > 0.5 - pnc::kMathEpsilon) {
      lv_pose_his_.push_back(lv_pose);
    }
  }

  if (lv_pose_his_.empty() || !is_ego_vailed_) {
    return;
  }

  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  int num = static_cast<int>(lv_pose_his_.size());
  for (int i = 0; i < num; ++i) {
    double dis = std::hypot(lv_pose_his_[i].x - ego_pose.x,
                            lv_pose_his_[i].y - ego_pose.y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  if (lv_pose_his_[nearest_index].s > 50.0 + pnc::kMathEpsilon) {
    double delete_s = lv_pose_his_[nearest_index].s - 50.0;
    auto iter = lv_pose_his_.begin();
    while (iter != lv_pose_his_.end() && 
           iter->s < delete_s - pnc::kMathEpsilon) {
      ++iter;
    }
    lv_pose_his_.erase(lv_pose_his_.begin(), iter);
    if (!lv_pose_his_.empty()) {
      double start_s = lv_pose_his_.front().s;
      for (auto& pt : lv_pose_his_) {
        pt.s -= start_s;
      }
    }
  }
}

void LeadVehicle::HandleSpeedHistory() {
  SpeedInfo lv_speed(lead_vehicle_timestamp_, speed_, accelerate_);
  SpeedInfo ego_speed(planning_start_time_, 
                      TruckStateProvider::speed(), 
                      TruckStateProvider::acceleration());
  lv_speed_his_.push_back(lv_speed);
  ego_speed_his_.push_back(ego_speed);
  
  if (!lv_speed_his_.empty()) {
    auto iter = lv_speed_his_.begin();
    while (iter != lv_speed_his_.end() && 
           (iter->timestamp - planning_start_time_ < -8.0)) {
      ++iter;
    }
    lv_speed_his_.erase(lv_speed_his_.begin(), iter);
  }

  if (!ego_speed_his_.empty()) {
    auto iter = ego_speed_his_.begin();
    while (iter != ego_speed_his_.end() && 
           (iter->timestamp - planning_start_time_ < -8.0)) {
      ++iter;
    }
    ego_speed_his_.erase(ego_speed_his_.begin(), iter);
  }
  
}

void LeadVehicle::DataStatistics() {
  // speed error
  current_statistics_.speed_error = TruckStateProvider::speed() - speed_;
  all_statistics_.speed_error = 
      std::fabs(all_statistics_.speed_error) > std::fabs(current_statistics_.speed_error) 
          ? all_statistics_.speed_error : current_statistics_.speed_error;
  all_statistics_.mean_speed_error = 
      (all_statistics_.mean_speed_error * static_cast<double>(speed_sequence_num_) + 
          std::fabs(current_statistics_.speed_error)) 
              / static_cast<double>(++speed_sequence_num_);

  // position error
  if (!is_ego_vailed_ || lv_pose_his_.empty()) {
    return;
  }

  PoseInfo match_pt = FindMatchPoint();
  double dx = origin_.x() - match_pt.x;
  double dy = origin_.y() - match_pt.y;
  double position_error = std::hypot(dx, dy);
  double s = match_pt.s + position_error * std::cos(ego_heading_ - match_pt.theta);
  double cross = dy * std::cos(match_pt.theta) - dx * std::sin(match_pt.theta);
  position_error = (cross > 0.0 ? 1.0 : -1.0) * position_error;

  if (s < lv_pose_his_.front().s - 0.5 ||
      s > lv_pose_his_.back().s + 0.5) {
    return;
  }

  if (position_error > 0.0) {
    current_statistics_.left_position_error = position_error;
    current_statistics_.right_position_error = 0.0;
    all_statistics_.left_position_error = 
        std::fabs(all_statistics_.left_position_error) > std::fabs(position_error)
            ? all_statistics_.left_position_error : position_error;
  } else {
    current_statistics_.left_position_error = 0.0;
    current_statistics_.right_position_error = position_error;
    all_statistics_.right_position_error = 
        std::fabs(all_statistics_.right_position_error) > std::fabs(position_error)
            ? all_statistics_.right_position_error : position_error;
  }
  current_statistics_.position_error = position_error;
  all_statistics_.position_error = 
      std::fabs(all_statistics_.position_error) > std::fabs(position_error)
          ? all_statistics_.position_error : position_error;
  all_statistics_.mean_position_error = 
      (all_statistics_.mean_position_error * static_cast<double>(position_sequence_num_) + 
          std::fabs(position_error))
              / static_cast<double>(++position_sequence_num_);
}

LeadVehicle::PoseInfo LeadVehicle::FindMatchPoint() {
  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = lv_pose_his_.size();
  for (std::size_t i = 0; i < num; ++i) {
    double dis = std::hypot(lv_pose_his_[i].x - origin_.x(),
                            lv_pose_his_[i].y - origin_.y());
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return lv_pose_his_[index_start];
  }

  double v0x = origin_.x() - lv_pose_his_[index_start].x;
  double v0y = origin_.y() - lv_pose_his_[index_start].y;

  double v1x = lv_pose_his_[index_end].x - lv_pose_his_[index_start].x;
  double v1y = lv_pose_his_[index_end].y - lv_pose_his_[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (lv_pose_his_[index_end].s - lv_pose_his_[index_start].s);

  PoseInfo point;
  point.x = (1 - r) * lv_pose_his_[index_start].x + r * lv_pose_his_[index_end].x;
  point.y = (1 - r) * lv_pose_his_[index_start].y + r * lv_pose_his_[index_end].y;
  point.theta = (1 - r) * lv_pose_his_[index_start].theta + r * lv_pose_his_[index_end].theta;
  point.s = (1 - r) * lv_pose_his_[index_start].s + r * lv_pose_his_[index_end].s;
  return point;
}

LeadVehicle::PoseInfo LeadVehicle::FindMatchPoint(
    const Vec2d& pos, const std::vector<PoseInfo>& ref_points) {
  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = ref_points.size();
  for (std::size_t i = 0; i < num; ++i) {
    double dis =
        std::hypot(ref_points[i].x - pos.x(), ref_points[i].y - pos.y());
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return ref_points[index_start];
  }

  double v0x = pos.x() - ref_points[index_start].x;
  double v0y = pos.y() - ref_points[index_start].y;

  double v1x = ref_points[index_end].x - ref_points[index_start].x;
  double v1y = ref_points[index_end].y - ref_points[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (ref_points[index_end].s - ref_points[index_start].s);

  PoseInfo point;
  point.x = (1 - r) * ref_points[index_start].x + r * ref_points[index_end].x;
  point.y = (1 - r) * ref_points[index_start].y + r * ref_points[index_end].y;
  point.theta =
      (1 - r) * ref_points[index_start].theta + r * ref_points[index_end].theta;
  point.s = (1 - r) * ref_points[index_start].s + r * ref_points[index_end].s;
  return point;
}

//TODO(mpt): need to align time
void LeadVehicle::set_current_localize() {
  if (FLAGS_use_utm_coordinate) {
    current_localize_ = info_.global_localize_state(); 
    current_path_point_.set_x(current_localize_.x());
    current_path_point_.set_y(current_localize_.y());
    current_path_point_.set_theta(current_localize_.theta());
  } else {
    double x = info_.position().x();
    double y = info_.position().y();
    double theta = info_.position().theta();
    current_path_point_.set_x(x);
    current_path_point_.set_y(y);
    current_path_point_.set_theta(theta);

    // shift position from center to tractor back axle
    // double shift_dis =
    //     FLAGS_leader_vehicle_center_to_tractor_back_axle_distance;
    const double rear_axle_to_center =
        TruckConfigProvider::GetConfig().tractor_config().rear_axle_to_center();
    const double front_edge_to_center = TruckConfigProvider::GetConfig()
                                            .tractor_config()
                                            .front_edge_to_center();
    double shift_dis =
        info_.length() / 2 - (front_edge_to_center + rear_axle_to_center);
    ADEBUG << "shift_dis: " << shift_dis;
    if (is_position_at_center() && is_trailer_towing()) {
      x = x + shift_dis * cos(theta);
      y = y + shift_dis * sin(theta);
      if (info_.prediction_trajectory_size()) {
        for (auto& point : *info_.mutable_prediction_trajectory()) {
          double temp_x = point.path_point().x();
          double temp_y = point.path_point().y();
          point.mutable_path_point()->set_x(temp_x + shift_dis * cos(theta));
          point.mutable_path_point()->set_y(temp_y + shift_dis * sin(theta));
        }
      }
    }

    leader_pose_in_ego_.set_x(x);
    leader_pose_in_ego_.set_y(y);
    leader_pose_in_ego_.set_theta(theta);

    pnc::TransformVehicleToLocalCoord(
        prediction_localize_.x(), prediction_localize_.y(),
        prediction_localize_.theta(), &x, &y, &theta);
    current_localize_.set_x(x); 
    current_localize_.set_y(y); 
    current_localize_.set_theta(theta); 
  }
  IsValied();
}

void LeadVehicle::IsValied() {
  if (std::fabs(current_path_point_.x()) < pnc::kMathEpsilon &&
      std::fabs(current_path_point_.y()) < pnc::kMathEpsilon) {
    is_valided_ = false;
  }
}

bool LeadVehicle::IsLeadVehicleLegal() {
  if (is_valided_ == false) {
    AERROR << "Lead Vehicle Localize is Error!";
    return false;
  }

  if (IsPoseJump()) {
    Alarm::Instance()->AddErrorType(ErrorType::kLeadVehicleFromEMError);
    return false;
  }

  double distance = Distance(origin_, current_localize_);

  constexpr double time_factor = 12.0;
  double valid_distance_threshold =
      std::max(220.0, TruckStateProvider::speed() * time_factor);

  if (distance > valid_distance_threshold) {
    AERROR << "Lead vehicle far away from ego, distance: " << distance
           << ", threshold: " << valid_distance_threshold;
    return false;
  }

  if (distance < 7.0) {
    AERROR << "Lead vehicle is too closer to ego.";
    return false;
  }

  double lead_x = current_localize_.x();
  double lead_y = current_localize_.y();
  double lead_theta = current_localize_.theta();
  pnc::TransformLocalToVehicleCoord(origin_.x(), origin_.y(), ego_heading_,
                                    &lead_x, &lead_y, &lead_theta);
  auto tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (std::fabs(lead_theta) < M_PI / 4 &&
      lead_x < tractor_config.wheel_base() +
                   tractor_config.front_overhang_length()) {
    AERROR << "Lead vehicle is behind ego.";
    return false;
  }

  return true;
}

bool LeadVehicle::IsPoseJump() {
  // 一帧里会调两次，同一条消息只判一次
  if (lead_vehicle_timestamp_ == pose_jump_check_time_) {
    return is_pose_jump_;
  }
  pose_jump_check_time_ = lead_vehicle_timestamp_;
  // EM 必须给航向，给 0 就按真实航向 0 查，不替上游兜底（L4-43612）
  // 切源换了参考点（后轴 <-> 几何中心）会凭空跳几米，这帧不判，直接换基准
  const bool at_center = is_position_at_center();
  const bool reference_switched =
      has_last_legal_pose_ && at_center != last_legal_at_center_;
  if (reference_switched) {
    AWARN << "Lead vehicle reference point switched, source: "
          << message_source_ << ", perception id: " << info_.perception_id();
  }

  is_pose_jump_ = false;
  if (has_last_legal_pose_ && !reference_switched) {
    // 上一帧可信位姿按车速沿航向外推到当前时刻再比，门限随间隔放宽
    const double dt =
        std::fmax(lead_vehicle_timestamp_ - last_legal_time_, 0.0);
    double lat = 0.0;
    double lon = 0.0;
    double dtheta = 0.0;
    is_pose_jump_ =
        ExceedsPoseJumpLimit(last_legal_pose_, last_legal_speed_, dt,
                             current_localize_, &lat, &lon, &dtheta);
    if (is_pose_jump_) {
      AERROR << "Lead vehicle pose jump, lat: " << lat << ", lon: " << lon
             << ", dtheta: " << dtheta * 180.0 / M_PI << ", dt: " << dt
             << ", perception id: " << info_.perception_id()
             << ", source: " << message_source_;
    }
  }

  // 突跳持续 0.5 s、期间数据帧间连续，认作真实变化，换成新基准，不一直报
  if (is_pose_jump_) {
    double lat = 0.0;
    double lon = 0.0;
    double dtheta = 0.0;
    const bool raw_continuous =
        has_last_raw_pose_ &&
        !ExceedsPoseJumpLimit(
            last_raw_pose_, last_raw_speed_,
            std::fmax(lead_vehicle_timestamp_ - last_raw_time_, 0.0),
            current_localize_, &lat, &lon, &dtheta);
    if (pose_jump_start_time_ < 0.0 || !raw_continuous) {
      pose_jump_start_time_ = lead_vehicle_timestamp_;
    }
    if (lead_vehicle_timestamp_ - pose_jump_start_time_ >=
        kPoseJumpRebaseTime) {
      AERROR << "Lead vehicle pose jump lasts "
             << lead_vehicle_timestamp_ - pose_jump_start_time_
             << " s, accept current pose as new baseline.";
      is_pose_jump_ = false;
    }
  }
  if (!is_pose_jump_) {
    pose_jump_start_time_ = -1.0;
  }
  last_raw_pose_ = current_localize_;
  last_raw_speed_ = speed_;
  last_raw_time_ = lead_vehicle_timestamp_;
  has_last_raw_pose_ = true;

  if (!is_pose_jump_) {
    last_legal_pose_ = current_localize_;
    last_legal_speed_ = speed_;
    last_legal_time_ = lead_vehicle_timestamp_;
    last_legal_at_center_ = at_center;
    has_last_legal_pose_ = true;
  }
  return is_pose_jump_;
}

bool LeadVehicle::ExceedsPoseJumpLimit(const LocalizationPose& ref,
                                       const double ref_speed,
                                       const double dt,
                                       const LocalizationPose& cur,
                                       double* const lat, double* const lon,
                                       double* const dtheta) {
  const double theta = ref.theta();
  const double dx = cur.x() - ref.x() - ref_speed * dt * std::cos(theta);
  const double dy = cur.y() - ref.y() - ref_speed * dt * std::sin(theta);
  *lon = dx * std::cos(theta) + dy * std::sin(theta);
  *lat = -dx * std::sin(theta) + dy * std::cos(theta);
  *dtheta = std::fabs(pnc::NormalizeAngle(cur.theta() - theta));
  return std::fabs(*lat) > kPoseJumpLat + kPoseJumpLatRate * dt ||
         std::fabs(*lon) > kPoseJumpLon + kPoseJumpLonRate * dt ||
         *dtheta > kPoseJumpHeading + kPoseJumpHeadingRate * dt;
}

void LeadVehicle::set_prediction_trajectory() {
  if (IsLeadVehicleLegal() == false) {
    prediction_trajectroy_.clear();
    is_valided_ = false;
    return;
  }

  // AlignPredictionTime
  int i = 0;
  double last_x, last_y, last_s;
  for (auto& point : *info_.mutable_prediction_trajectory()) {
    point.set_relative_time(lead_vehicle_timestamp_ + point.relative_time() -
                            planning_start_time_);
    if (i == 0) {
      point.mutable_path_point()->set_s(0.0);
      last_x = point.path_point().x();
      last_y = point.path_point().y();
      last_s = 0.0;
    } else {
      double s = last_s + std::hypot(point.path_point().x() - last_x, point.path_point().y() - last_y);
      point.mutable_path_point()->set_s(s);
      last_x = point.path_point().x();
      last_y = point.path_point().y();
      last_s = s;
    }
    ++i;
  }

  if (!info_.prediction_trajectory().empty() &&
      info_.prediction_trajectory().begin()->relative_time() < 0.0) {
    auto it = info_.prediction_trajectory().begin();
    while (it != info_.prediction_trajectory().end() &&
           it->relative_time() < 0.0) {
      ++it;
    }
    info_.mutable_prediction_trajectory()->erase(
      info_.prediction_trajectory().begin(), it);
  }
  
  // setter
  int num = static_cast<int>(info_.prediction_trajectory().size());
  prediction_trajectroy_.resize(num);
  prediction_.resize(num);

  pnc::LocalizePose from;
  pnc::LocalizePose to;
  from.x = prediction_localize_.x();
  from.y = prediction_localize_.y();
  from.heading = prediction_localize_.theta();
  to.x = origin_.x();
  to.y = origin_.y();
  to.heading = ego_heading_;
  pnc::PathPoint point;
  for (int i = 0; i < num; ++i) {
    double x = info_.prediction_trajectory()[i].path_point().x();
    double y = info_.prediction_trajectory()[i].path_point().y();
    double theta = info_.prediction_trajectory()[i].path_point().theta();
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformVehicleToLocalCoord(
          prediction_localize_.x(), prediction_localize_.y(),
          prediction_localize_.theta(), &x, &y, &theta);
    }
    prediction_trajectroy_[i].set_x(x);
    prediction_trajectroy_[i].set_y(y);
    prediction_trajectroy_[i].set_theta(theta);
    if (i == 0) {
      prediction_trajectroy_[i].set_s(0.0);
    } else {
      double delta_s = std::hypot(x - prediction_trajectroy_[i - 1].x(),
                                  y - prediction_trajectroy_[i - 1].y());
      double dt = std::max(
          0.1, info_.prediction_trajectory()[i].relative_time() -
                   info_.prediction_trajectory()[i - 1].relative_time());
      double max_delta_s = 200.0 / 3.6 * dt;
      if (delta_s > max_delta_s) {
        Alarm::Instance()->AddErrorType(ErrorType::kLeadVehicleFromEMError);
        AERROR << "Prediction speed trj of lv is too fast.";
      }

      prediction_trajectroy_[i].set_s(
          prediction_trajectroy_[i - 1].s() + delta_s);
    }

    point.set_x(info_.prediction_trajectory()[i].path_point().x());
    point.set_y(info_.prediction_trajectory()[i].path_point().y());
    point.set_theta(info_.prediction_trajectory()[i].path_point().theta());
    if (!FLAGS_use_utm_coordinate) {
      pnc::PathPointPropagate(from, to, &point);
    }
    prediction_[i] = info_.prediction_trajectory()[i];
    prediction_[i].mutable_path_point()->set_s(prediction_trajectroy_[i].s());
    prediction_[i].mutable_path_point()->set_x(point.x());
    prediction_[i].mutable_path_point()->set_y(point.y());
    prediction_[i].mutable_path_point()->set_theta(point.theta());
  }
}

bool LeadVehicle::IsMoveBack(const HistoryDate& current_data) {
  if (history_datas_.empty()) {
    return false;
  }
  if (static_cast<int>(history_datas_.size()) == 1) {
    return IsMoveBack(origin_, ego_heading_,
                      pnc::Vec2d(history_datas_.back().x,
                                 history_datas_.back().y),
                      pnc::Vec2d(current_data.x,
                                 current_data.y));
  }

  return IsMoveBack(pnc::Vec2d(history_datas_.back().x, history_datas_.back().y),
                    history_datas_.back().theta,
                    pnc::Vec2d(history_datas_.back().x, history_datas_.back().y),
                    pnc::Vec2d(current_data.x, current_data.y));
}

bool LeadVehicle::HandlePositionJump(HistoryDate current_data) {
  // Reject lead-vehicle position jumps before they enter the fit. A sudden
  // large step (especially a lateral one) is non-physical; once such an outlier
  // is fed into the spline it makes the reference line curl into a loop
  // ("画圈"). Drop the outlier frame; if the jump persists it is a genuine
  // relocation, so rebuild the history from the new position.
  if (histroy_trajectory_.empty()) {
    return false;
  }

  const auto& back = histroy_trajectory_.back();
  const double dt =
      std::fmax(current_data.timestamp - history_datas_.back().timestamp, 0.0);
  const double dx = current_localize_.x() - back.x();
  const double dy = current_localize_.y() - back.y();
  const double step = std::hypot(dx, dy);
  const double prev_theta = back.theta();
  const double lon = dx * std::cos(prev_theta) + dy * std::sin(prev_theta);
  const double lat = -dx * std::sin(prev_theta) + dy * std::cos(prev_theta);

  constexpr double kMaxLatStep = 1.5;   // m, lead cannot slide sideways
  constexpr double kLowSpeedThreshold = 1.0;   // m/s
  constexpr double kLowSpeedMaxLatStep = 0.5;  // m
  constexpr double kStepFactor = 3.0;
  constexpr double kStepMargin = 5.0;   // m
  constexpr int kMaxConsecutiveJumps = 5;
  const double lead_speed = std::fmax(speed_, 0.0);
  const bool is_low_speed_lead = lead_speed < kLowSpeedThreshold;
  const double max_lat_step =
      is_low_speed_lead ? kLowSpeedMaxLatStep : kMaxLatStep;
  const double expected_step =
      std::fmax(speed_, TruckStateProvider::speed()) * dt;
  const bool is_jump =
      step > expected_step * kStepFactor + kStepMargin ||
      std::fabs(lat) > max_lat_step + 0.3 * std::fabs(lon);

  if (!is_jump) {
    jump_count_ = 0;
    return false;
  }

  AWARN << "Lead vehicle position jump detected, step: " << step
        << ", lat: " << lat << ", expected_step: " << expected_step
        << ", max_lat_step: " << max_lat_step
        << ", is_low_speed_lead: " << is_low_speed_lead
        << ", lead_speed: " << lead_speed
        << ", jump_count: " << jump_count_ + 1;
  if (++jump_count_ >= kMaxConsecutiveJumps) {
    // Persistent jump => real relocation, rebuild history from here.
    histroy_trajectory_.clear();
    history_datas_.clear();
    last_history_s_ = 0.0;
    jump_count_ = 0;
    current_data.s = 0.0;
    histroy_trajectory_.push_back(current_localize_);
    history_datas_.push_back(current_data);
  }
  return true;
}

void LeadVehicle::set_history_trajectory() {
  if (IsLeadVehicleLegal() == false) {
    ADEBUG << "clear history point due to leader illegal";
    histroy_trajectory_.clear();
    history_datas_.clear();
    last_history_s_ = 0.0;
    return;
  }

  if (history_datas_.size() != histroy_trajectory_.size()) {
    histroy_trajectory_.clear();
    history_datas_.clear();
    last_history_s_ = 0.0;
  }
  
  HistoryDate current_data(
      pnc::Time::NowInSeconds(), current_localize_.x(), current_localize_.y(), current_localize_.theta(),
      0.0, speed_, accelerate_, "", current_turn_signal_);
  if (history_datas_.empty()) {
    current_data.s = 0.0;
  } else {
    current_data.s = history_datas_.back().s + Distance(current_localize_, histroy_trajectory_.back());
  }

  if (!history_datas_.empty() &&
      IsHistoryHeadingJump(history_datas_.back().theta, current_data.theta)) {
    // Keep the last accepted history point; reject both position and heading.
    return;
  }

  if (IsMoveBack(current_data)) {
    ADEBUG << "Lead vehicle move back,";
    return;
  }

  if (HandlePositionJump(current_data)) {
    return;
  }

  histroy_trajectory_.push_back(current_localize_);
  history_datas_.push_back(current_data);
  
  // Remove points that are too far from the ego vehicle
  int num = static_cast<int>(histroy_trajectory_.size());
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, histroy_trajectory_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  double nearest_s = history_datas_[nearest_index].s;
  forward_s_ = std::fmax(nearest_s - last_history_s_, 0.0);
  last_history_s_ = nearest_s;
  if (nearest_s > kRetainLength) {
    double deleted_length = nearest_s - kRetainLength;
    auto it_1 = history_datas_.begin(); 
    auto it_2 = histroy_trajectory_.begin();
    for ( ; it_1 != history_datas_.end() && 
            it_2 != histroy_trajectory_.end(); ) {
      if (it_1->s < deleted_length) {
        it_1 = history_datas_.erase(it_1);
        it_2 = histroy_trajectory_.erase(it_2);
      } else {
        break;
      }
    }
  }

  if (history_datas_.size() > 2) {
    auto it_1 = history_datas_.begin(); 
    auto it_2 = histroy_trajectory_.begin();
    while (it_1 != history_datas_.end() && it_1 + 1 != history_datas_.end() && 
           it_2 != histroy_trajectory_.end() && it_2 + 1 != histroy_trajectory_.end()) {
      if (std::fabs((it_1 + 1)->s - it_1->s) < pnc::kMathEpsilon) {
        it_1 = history_datas_.erase(it_1);
        it_2 = histroy_trajectory_.erase(it_2);;
      } else {
        ++it_1;
        ++it_2;
      }
    }
  }

  if (!history_datas_.empty()) {
    double start_s = history_datas_.front().s;
    for (auto& data : history_datas_) {
      data.s -= start_s;
    }
    last_history_s_ -= start_s;
  }

  if (histroy_trajectory_.empty()) {
    AERROR << "Lead Vehicle has not history trajectory!";
    last_history_s_ = 0.0;
    forward_s_ = 0.0;
    is_valided_ = false;
  }
}

bool LeadVehicle::GenerateReferenceLine(
    std::list<ReferenceLine>* const reference_lines) {
  if (reference_lines == nullptr) {
    AERROR << "Reference lines ptr is null!";
    return false;
  } 

  FindLaneOfLeadVehicle(*reference_lines);

  use_history_data_ = IsNeedUseHistoryData(*reference_lines);
  ADEBUG << "use_history_data_: " << use_history_data_;

  if (IsOvertakeLeadVehicle(*reference_lines)) {
    AERROR << "Ego is overtake Lead vehicle.";
    // return false;
  }

  DropPointsFarBehindEgo();

  bool is_in_his = EgoInHistoryPath();
  bool is_in_sup = EgoInSupplementPath();
  if (!is_in_his && !is_in_sup) {
    ADEBUG << "Ego NOT In History Path and Supplement Path";
    RebuildSupplementPath(reference_lines);
  } else {
    if (use_history_data_) {
      double nearest_s = EgoSInSupplementPath();
      double delta_s = nearest_s - kRetainLength;
      ADEBUG << "nearest_s: " << nearest_s << ", delta_s: " << delta_s
             << ", forward_s_: " << forward_s_;
      if (!is_in_his && delta_s > 0.5 - pnc::kMathEpsilon) {
        RemoveLastSupplementPoints(delta_s);
      } else {
        RemoveLastSupplementPoints(std::fmax(delta_s, forward_s_));
      }
      RemoveOverlappedSegment();
      last_supplement_method_ = Method::LV_HISTORY;
    } else {
      ReferenceLine ego_ref_line;
      if (!ConditionSatisfiedForPolyPathOnFrenet(reference_lines,
                                                 &ego_ref_line)) {
        ADEBUG << "Generate poly path from Caresian";
        PolynomialPathFromCartesian();
      } else {
        PolynomialPathFromFrenet(ego_ref_line);
      }
    }
  }
  ADEBUG << "supplement path method: " << last_supplement_method_;

  std::vector<PathPoint> path_points;
  if (!GenerateReferencePoints(&path_points)) {
    // 两车静止时输入不变，沿用的路径坏了不会自己好：先重拟补充路径，再不行连历史也只留当前点
    AERROR << "Failed to generate path point of lead vehicle, in_his: "
           << is_in_his << ", in_sup: " << is_in_sup
           << ", use_his: " << use_history_data_
           << ", method: " << last_supplement_method_
           << ", sup_pts: " << supplement_points_.size()
           << ", his_pts: " << histroy_trajectory_.size()
           << ", pred_pts: " << prediction_trajectroy_.size()
           << ", speed: " << speed_ << ", rebuild supplement path.";
    RebuildSupplementPath(reference_lines);
    if (!GenerateReferencePoints(&path_points)) {
      AERROR << "Still failed after rebuilding supplement path, keep latest "
                "history point only.";
      KeepLatestHistoryOnly();
      RebuildSupplementPath(reference_lines);
      if (!GenerateReferencePoints(&path_points)) {
        AERROR << "Failed to generate path point of lead vehicle!";
        // 坏的补充路径不留到下一帧，下一帧按刚启动重拟
        supplement_points_.clear();
        last_supplement_coeffs_.resize(0);
        last_supplement_method_ = Method::NO_METHOD;
        return false;
      }
    }
  }
  if (!FLAGS_use_utm_coordinate) {
    for (auto& pt : path_points) {
      double x = pt.x();
      double y = pt.y();
      double theta = pt.theta();
      pnc::TransformLocalToVehicleCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &x, &y, &theta);
      pt.set_x(x);
      pt.set_y(y);
      pt.set_theta(theta);
    }
  }
  reference_line_.set_path_points(path_points);

  pnc::PathPoint ego_pos;
  ego_pos.set_x(TruckStateProvider::tractor_x());
  ego_pos.set_y(TruckStateProvider::tractor_y());
  ego_pos.set_theta(TruckStateProvider::tractor_heading());
  pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
  double width = pnc::TruckConfigProvider::GetConfig().tractor_config().width();
  ego_tractor_box.Extend(0.0, width);
  // 掉头后自车身后的历史段会折到领航车旁边，全局找最近点会投到那段上、
  // 把线截在自车处。领航车只在自车之后的点里找。
  SLPoint ego_sl;
  reference_line_.XYToSL(Vec2d(ego_pos.x(), ego_pos.y()), &ego_sl);
  double leader_s = ego_sl.s();
  double min_dist_sqr = std::numeric_limits<double>::max();
  for (const auto& pt : path_points) {
    if (pt.s() < ego_sl.s()) {
      continue;
    }
    const double dx = pt.x() - leader_pose_in_ego_.x();
    const double dy = pt.y() - leader_pose_in_ego_.y();
    if (dx * dx + dy * dy < min_dist_sqr) {
      min_dist_sqr = dx * dx + dy * dy;
      leader_s = pt.s();
    }
  }
  size_t index = 0;
  for (size_t i = 0; i < path_points.size(); ++i) {
    const pnc::PathPoint& pt = path_points[i];
    if (pt.s() < leader_s + 15.0) {
      continue;
    }

    pnc::Box2d leader_box = pnc::TruckHelper::TractorBox(pt);
    if (ego_tractor_box.IsOverlap(leader_box)) {
      index = i;
      break;
    }
  }
  // 把path_points中序号比index大的点都删除掉，保证生成的参考线不会穿过ego车
  if (index > 0 && index < path_points.size()) {
    path_points.erase(path_points.begin() + index, path_points.end());
    reference_line_.set_path_points(path_points);
  }

  CalculateLaneChangeProperty(*reference_lines);
  bool has_map = reference_lines->empty() ? false : true;
  SetReferenceLineProperties(&reference_line_, has_map);

  reference_lines->push_back(reference_line_);
  return true;
}

void LeadVehicle::RebuildSupplementPath(
    std::list<ReferenceLine>* const reference_lines) {
  ReferenceLine ego_ref_line;
  if (!ConditionSatisfiedForPolyPathOnFrenet(reference_lines, &ego_ref_line)) {
    ADEBUG << "Generate poly path from Caresian";
    PolynomialPathFromCartesian();
  } else {
    last_supplement_coeffs_.resize(0);
    PolynomialPathFromFrenet(ego_ref_line);
  }
}

void LeadVehicle::KeepLatestHistoryOnly() {
  if (histroy_trajectory_.size() <= 1 ||
      histroy_trajectory_.size() != history_datas_.size()) {
    return;
  }
  histroy_trajectory_.erase(histroy_trajectory_.begin(),
                            histroy_trajectory_.end() - 1);
  history_datas_.erase(history_datas_.begin(), history_datas_.end() - 1);
  history_datas_.front().s = 0.0;
  last_history_s_ = 0.0;
  forward_s_ = 0.0;
}

void LeadVehicle::DropPointsFarBehindEgo() {
  // 正常按离自车最近点留 50 m，不会触发；那套裁剪失效时（L4-43777 历史攒到 400 m
  // 超 500 m 门限）按自车纵向兜底，只删开头一段
  const double cos_h = std::cos(ego_heading_);
  const double sin_h = std::sin(ego_heading_);
  auto far_behind = [&](const double x, const double y) {
    return (x - origin_.x()) * cos_h + (y - origin_.y()) * sin_h <
           -kMaxBehindEgoLength;
  };

  std::size_t his_drop = 0;
  if (histroy_trajectory_.size() == history_datas_.size()) {
    // 至少留一个点
    while (his_drop + 1 < histroy_trajectory_.size() &&
           far_behind(histroy_trajectory_[his_drop].x(),
                      histroy_trajectory_[his_drop].y())) {
      ++his_drop;
    }
  }
  if (his_drop > 0) {
    histroy_trajectory_.erase(histroy_trajectory_.begin(),
                              histroy_trajectory_.begin() + his_drop);
    history_datas_.erase(history_datas_.begin(),
                         history_datas_.begin() + his_drop);
    const double start_s = history_datas_.front().s;
    for (auto& data : history_datas_) {
      data.s -= start_s;
    }
    last_history_s_ = std::fmax(last_history_s_ - start_s, 0.0);
    // 补充路径接在原历史起点前面，起点删了它也作废
    supplement_points_.clear();
  }

  std::size_t sup_drop = 0;
  while (sup_drop < supplement_points_.size() &&
         far_behind(supplement_points_[sup_drop].x,
                    supplement_points_[sup_drop].y)) {
    ++sup_drop;
  }
  if (sup_drop > 0) {
    supplement_points_.erase(supplement_points_.begin(),
                             supplement_points_.begin() + sup_drop);
    if (!supplement_points_.empty()) {
      const double start_s = supplement_points_.front().s;
      for (auto& pt : supplement_points_) {
        pt.s -= start_s;
      }
    }
  }

  if (his_drop > 0 || sup_drop > 0) {
    AERROR << "Drop lead path points far behind ego, his: " << his_drop
           << ", sup: " << sup_drop
           << ", his_left: " << histroy_trajectory_.size()
           << ", sup_left: " << supplement_points_.size();
  }
}

bool LeadVehicle::ConditionSatisfiedForPolyPathOnFrenet(
    std::list<ReferenceLine>* const reference_lines,
    ReferenceLine* const ego_ref_line) {
  if (!FLAGS_use_quintic_curve_for_leader_vehicle) {
    return false;
  }

  if (reference_lines->empty()) {
    ADEBUG << "reference_lines is empty";
    return false;
  }

  double heading_diff =
      std::fabs(pnc::NormalizeAngle(current_localize_.theta() - ego_heading_)) *
      180.0 / M_PI;
  constexpr double kHeadingDiffLimit = 100.0;
  if (heading_diff > kHeadingDiffLimit) {
    ADEBUG << "Condition not satisfied, heading_diff: " << heading_diff
           << ", larger than " << kHeadingDiffLimit;
    return false;
  }

  if (!FindEgoReferenceLine(*reference_lines, ego_ref_line)) {
    ADEBUG << "Condition not satisfied, cannot find ego ref line";
    return false;
  }

  if (ego_ref_line->reference_points().size() < 2) {
    ADEBUG << "Condition not satisfied, ego_ref_line points num less than 2";
    return false;
  }
  
  ADEBUG << "ego ref line id: " << ego_ref_line->id();
  SLPoint ego_sl, lv_sl;
  if (FLAGS_use_utm_coordinate) {
    ego_ref_line->XYToSL(origin_, &ego_sl);
    ego_ref_line->XYToSL(Vec2d(current_localize_.x(), current_localize_.y()),
                         &lv_sl);
  } else {
    ego_ref_line->XYToSL(Vec2d(0.0, 0.0), &ego_sl);
    ego_ref_line->XYToSL(Vec2d(current_path_point_.x(), current_path_point_.y()),
                         &lv_sl);
  }

  if (ego_sl.s() < ego_ref_line->reference_points().front().s() ||
      ego_sl.s() > ego_ref_line->reference_points().back().s()) {
    ADEBUG << "Condition not satisfied, ego s out of range of ref line s";
    return false;
  }
  if (lv_sl.s() < ego_ref_line->reference_points().front().s() ||
      lv_sl.s() > ego_ref_line->reference_points().back().s()) {
    ADEBUG << "Condition not satisfied, lv s out of range of ref line s";
    return false;
  }
  constexpr double kLateralThres = 6.0;
  ADEBUG << "ego_l: " << ego_sl.l() << ", lv_l: " << lv_sl.l();
  if (std::fabs(ego_sl.l() - lv_sl.l()) > kLateralThres ||
      std::fabs(ego_sl.l()) > kLateralThres ||
      std::fabs(lv_sl.l()) > kLateralThres) {
    ADEBUG << "Condition not satisfied, lateral offset too large";
    return false;
  }

  auto lv_ref_point = ego_ref_line->GetReferencePoint(lv_sl.s());
  auto ego_ref_point = ego_ref_line->GetReferencePoint(ego_sl.s());
  double lv_theta_diff_to_ref = 0.0;
  double ego_theta_diff_to_ref = 0.0;
  if (FLAGS_use_utm_coordinate) {
    lv_theta_diff_to_ref =
        std::fabs(pnc::NormalizeAngle(lv_ref_point.theta() -
                                      current_localize_.theta())) *
        180 / M_PI;
    ego_theta_diff_to_ref =
        std::abs(pnc::NormalizeAngle(ego_ref_point.theta() - ego_heading_)) *
        180 / M_PI;
  } else {
    lv_theta_diff_to_ref =
        std::fabs(pnc::NormalizeAngle(lv_ref_point.theta() -
                                      current_path_point_.theta())) *
        180 / M_PI;
    ego_theta_diff_to_ref =
        std::abs(pnc::NormalizeAngle(ego_ref_point.theta())) *
        180 / M_PI;
  }
  constexpr double kHeadingDiffToRefLineLimit = 12.0;
  if (lv_theta_diff_to_ref > kHeadingDiffToRefLineLimit ||
      ego_theta_diff_to_ref > kHeadingDiffToRefLineLimit) {
    ADEBUG << "Condition not satisfied, lv_theta_diff_to_ref: "
           << lv_theta_diff_to_ref
           << ", ego_theta_diff_to_ref: " << ego_theta_diff_to_ref
           << ", larger than " << kHeadingDiffToRefLineLimit;
    return false;
  }

  return true;
}

void LeadVehicle::RemoveLastSupplementPoints(const double s) {
  if (!supplement_points_.empty() && supplement_points_.front().s < s) {
    auto it = supplement_points_.begin();
    while (it != supplement_points_.end() &&
           it->s < s) {
      ++it;
    }
    supplement_points_.erase(supplement_points_.begin(), it);
  }

  if (!supplement_points_.empty()) {
    double start_s = supplement_points_.front().s;
    for (auto& pt : supplement_points_) {
      pt.s -= start_s;
    }

    if (supplement_points_.back().s < 1.0) {
      supplement_points_.clear();
    }
  }
}

void LeadVehicle::RemoveOverlappedSegment() {
  if (supplement_points_.empty() || history_datas_.empty()) {
    return;
  }
  HistoryDate history_front = history_datas_.front();
  auto nearest_iter = supplement_points_.begin();
  double nearest_dis = std::numeric_limits<double>::max();
  for (auto iter = supplement_points_.begin(); iter != supplement_points_.end(); ++iter)  {
    double dis = Distance(Vec2d(history_front.x, history_front.y),
                          *iter);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_iter = iter;
    }
  }
  if (nearest_iter != supplement_points_.end() - 1) {
    supplement_points_.erase(nearest_iter, supplement_points_.end());
  }
}

bool LeadVehicle::EgoInHistoryPath() {
  int num = static_cast<int>(histroy_trajectory_.size());
  ADEBUG << "histroy_trajectory_.size: " << histroy_trajectory_.size();
  if (num == 1) {
    return false;
  }

  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::infinity();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, histroy_trajectory_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  if (nearest_index > 0) {
    return true;
  } else {
    constexpr double kMaxDistance = 8.0;
    if (nearest_dis < kMaxDistance) {
      return true;
    }
  }

  return false;
}

bool LeadVehicle::EgoInSupplementPath() {
  ADEBUG << "supplement_points_.size: " << supplement_points_.size();
  if (supplement_points_.empty()) {
    ADEBUG << "supplement path is empty.";
    return false;
  }
  
  int num = static_cast<int>(supplement_points_.size());
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, supplement_points_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }
  
  constexpr double kMaxDistance = 2.0;
  if (nearest_dis > kMaxDistance) {
    ADEBUG << "Ego is too far to supplement path!";
    return false;
  }
  ADEBUG << "Ego is in supplement path!";
  return true;
}

double LeadVehicle::EgoSInSupplementPath() {
  if (supplement_points_.empty()) {
    ADEBUG << "supplement path is empty.";
    return 0.0;
  }
  
  int num = static_cast<int>(supplement_points_.size());
  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, supplement_points_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }
  return supplement_points_[nearest_index].s;
}

SXYPoint LeadVehicle::MatchPointInSupplementPath() {
  if (supplement_points_.empty()) {
    ADEBUG << "supplement path is empty.";
    SXYPoint point{origin_.x(), origin_.y(), 0.0};
    return point;
  }

  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = supplement_points_.size();
  for (int i = 0; i < num; ++i) {
    double dis = Distance(origin_, supplement_points_[i]);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return supplement_points_[index_start];
  }

  double v0x = origin_.x() - supplement_points_[index_start].x;
  double v0y = origin_.y() - supplement_points_[index_start].y;

  double v1x = supplement_points_[index_end].x - supplement_points_[index_start].x;
  double v1y = supplement_points_[index_end].y - supplement_points_[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (supplement_points_[index_end].s - supplement_points_[index_start].s);

  SXYPoint point;
  point.x = (1 - r) * supplement_points_[index_start].x + r * supplement_points_[index_end].x;
  point.y = (1 - r) * supplement_points_[index_start].y + r * supplement_points_[index_end].y;
  point.s = (1 - r) * supplement_points_[index_start].s + r * supplement_points_[index_end].s;
  return point;
}

bool LeadVehicle::FindEgoReferenceLine(
    const std::list<ReferenceLine>& reference_lines,
    ReferenceLine* const ego_ref_line) {
  if (ego_ref_line == nullptr) {
    return false;
  }

  std::string ego_lane_id = "";
  double min_dis = std::numeric_limits<double>::max();

  pnc::SLPoint truck_sl;
  for (const auto& reference_line : reference_lines) {
    if (!(FLAGS_use_utm_coordinate && reference_line.XYToSL(origin_, &truck_sl) || 
          !FLAGS_use_utm_coordinate && reference_line.XYToSL(Vec2d(0.0, 0.0), &truck_sl))) {
      continue;
    }
    if (truck_sl.s() < reference_line.reference_points().front().s() ||
        truck_sl.s() > reference_line.reference_points().back().s()) {
      continue;
    }

    if (std::fabs(truck_sl.l()) < min_dis &&
        std::fabs(std::fabs(truck_sl.l()) - min_dis) > 0.1) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id = reference_line.id();
    }
  }

  if (ego_lane_id == "") {
    return false;
  }

  for (const auto& reference_line : reference_lines) {
    if (ego_lane_id == reference_line.id()) {
      *ego_ref_line = reference_line;
      return true;
    }
  }

  return false;
}

void LeadVehicle::FindLaneOfLeadVehicle(
    const std::list<ReferenceLine>& reference_lines) {
  lane_id_ = "";
  lv_dis2_nearest_lane_ = std::numeric_limits<double>::infinity();
  
  Vec2d lv(current_localize_.x(), current_localize_.y());
  if (!FLAGS_use_utm_coordinate) {
    lv.set_x(current_path_point_.x());
    lv.set_y(current_path_point_.y());
  }
  pnc::SLPoint lv_sl;
  constexpr double longi_offset_thres = 0.0;
  constexpr double longi_tail_extend_thres = 30.0;
  // 汇入/分岔处两条线重合，最近的只差几厘米，不比上一帧的车道近这么多就不换。
  constexpr double kLaneSwitchHysteresis = 0.2;
  double last_lane_dis = std::numeric_limits<double>::infinity();
  for (const auto& reference_line : reference_lines) {
    if (!reference_line.XYToSL(lv, &lv_sl)) {
      continue;
    }
    if (lv_sl.s() < reference_line.reference_points().front().s() -
                        longi_offset_thres ||
        lv_sl.s() > reference_line.reference_points().back().s() +
                        longi_tail_extend_thres) {
      continue;
    }
    if (reference_line.id() == last_lane_id_) {
      last_lane_dis = std::fabs(lv_sl.l());
    }

    if (!RoadTopologyHelper::Instance()->HasOverlap(reference_line.id())) {
      if (!last_lane_id_.empty() && std::fabs(lv_sl.l()) < 2.7 &&
          last_lane_id_ == reference_line.id()) {
        lv_dis2_nearest_lane_ = std::fabs(lv_sl.l());
        lane_id_ = reference_line.id();
        break;
      }
    }

    if (std::fabs(lv_sl.l()) < lv_dis2_nearest_lane_) {
      lv_dis2_nearest_lane_ = std::fabs(lv_sl.l());
      lane_id_ = reference_line.id();
    }
  }
  if (!last_lane_id_.empty() && lane_id_ != last_lane_id_ &&
      last_lane_dis < lv_dis2_nearest_lane_ + kLaneSwitchHysteresis) {
    lv_dis2_nearest_lane_ = last_lane_dis;
    lane_id_ = last_lane_id_;
  }
  if (lv_dis2_nearest_lane_ > 2.8) {
    lane_id_ = "";
    lv_dis2_nearest_lane_ = std::numeric_limits<double>::infinity();
  }
  last_lane_id_ = lane_id_;
  if (!history_datas_.empty()) {
    history_datas_.back().lane_id = lane_id_;
  }
  ADEBUG << "lane_id_: " << lane_id_
         << ", lv_dis2_nearest_lane_: " << lv_dis2_nearest_lane_;
}

void LeadVehicle::PolynomialPathFromCartesian() {
  supplement_points_.clear();

  double lead_x_in_ego = current_localize_.x();
  double lead_y_in_ego = current_localize_.y();
  double lead_theta_in_ego = pnc::NormalizeAngle(current_localize_.theta());
  if (use_history_data_) {
    lead_x_in_ego = histroy_trajectory_.front().x();
    lead_y_in_ego = histroy_trajectory_.front().y();
    lead_theta_in_ego = histroy_trajectory_.front().theta();
  }
  pnc::TransformLocalToVehicleCoord(
      origin_.x(), origin_.y(),
      ego_heading_, &lead_x_in_ego, &lead_y_in_ego,
      &lead_theta_in_ego);
  ADEBUG << "lead_x_in_ego: " << lead_x_in_ego
         << ", lead_y_in_ego: " << lead_y_in_ego
         << ", lead_theta_in_ego: " << lead_theta_in_ego;

  if (lead_x_in_ego > 10.0 && std::fabs(lead_theta_in_ego) < M_PI / 3.0 &&
      std::fabs(lead_y_in_ego / lead_x_in_ego) < 1.0) {
    PolynomialPathByCubicCurve(lead_x_in_ego, lead_y_in_ego, lead_theta_in_ego);
  } else {
    PolynomialPathByDubins();
  }
}

void LeadVehicle::PolynomialPathByDubins() {
  double turn_radius =
      TruckConfigProvider::GetConfig().tractor_config().wheel_base() /
      std::tan(
          TruckConfigProvider::GetConfig().tractor_config().max_steer_angle() /
          TruckConfigProvider::GetConfig().tractor_config().steer_ratio() /
          180.0 * M_PI);

  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_theta = pnc::NormalizeAngle(ego_heading_);

  double lead_theta = pnc::NormalizeAngle(current_localize_.theta());
  double q0[] = {ego_x, ego_y, ego_theta};
  double q1[] = {current_localize_.x() - origin_.x(),
                 current_localize_.y() - origin_.y(), lead_theta};
  if (use_history_data_) {
    q1[0] = histroy_trajectory_.front().x() - origin_.x();
    q1[1] = histroy_trajectory_.front().y() - origin_.y();
    q1[2] = histroy_trajectory_.front().theta();
  }

  double raw_distance = std::hypot(q1[0] - q0[0], q1[1] - q0[1]);
  double distance = std::max(raw_distance, 5.0);

  double dubins_radius = turn_radius * 1.5;
  constexpr double k_thres = 2.2;
  constexpr double gamma = 0.9;
  constexpr int max_iter = 8;

  pnc::dubins::DubinsPath path;
  pnc::dubins::dubins_shortest_path(&path, q0, q1, dubins_radius);

  // limit the maximum allowed Dubins path length to avoid Dubins path producing
  // a large loop, k = 1.5 ~ 2.5 is commonly used
  int iter = 0;
  while (pnc::dubins::dubins_path_length(&path) > k_thres * distance &&
         dubins_radius > turn_radius && iter < max_iter) {
    // shrink radius and recompute
    dubins_radius = dubins_radius * gamma;
    pnc::dubins::dubins_shortest_path(&path, q0, q1, dubins_radius);
    iter++;
  }

  std::vector<pnc::dubins::DubinsPathPoint> dubins_path;
  pnc::dubins::dubins_path_sample_many(&path, 0.2, &dubins_path);

  double streight_line_k = std::tan(ego_theta);
  if (-M_PI_2 < ego_theta && ego_theta < M_PI_2) {
    SXYPoint pt;
    for (double x = -kRetainLength; x < 0.0; x += 0.2) {
      pt.x = x + origin_.x();
      pt.y = streight_line_k * x + origin_.y();
      if (supplement_points_.empty()) {
        pt.s = 0.0;
      } else {
        pt.s = supplement_points_.back().s +
               std::hypot(pt.x - supplement_points_.back().x,
                          pt.y - supplement_points_.back().y);
      }
      supplement_points_.emplace_back(pt);
    }
  } else {
    SXYPoint pt;
    for (double x = kRetainLength; x > 0.0; x -= 0.2) {
      pt.x = x + origin_.x();
      pt.y = streight_line_k * x + origin_.y();
      if (supplement_points_.empty()) {
        pt.s = 0.0;
      } else {
        pt.s = supplement_points_.back().s +
               std::hypot(pt.x - supplement_points_.back().x,
                          pt.y - supplement_points_.back().y);
      }
      supplement_points_.emplace_back(pt);
    }
  }

  if (!supplement_points_.empty() &&
      (supplement_points_.back().s > kRetainLength)) {
    double delete_s = supplement_points_.back().s - kRetainLength;
    auto it = supplement_points_.begin();
    while (it != supplement_points_.end() && it->s < delete_s) {
      ++it;
    }
    supplement_points_.erase(supplement_points_.begin(), it);
  }

  if (!supplement_points_.empty()) {
    double start_s = supplement_points_.front().s;
    for (auto& pt : supplement_points_) {
      pt.s -= start_s;
    }
  }

  SXYPoint pt;
  for (const auto& point : dubins_path) {
    pt.x = point.x + origin_.x();
    pt.y = point.y + origin_.y();
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  last_supplement_method_ = Method::DUBINS;
}

void LeadVehicle::PolynomialPathByCubicCurve(
    const double lead_x,
    const double lead_y,
    const double lead_theta) {
  SLPoint start;
  SLPoint end;
  end.set_s(lead_x);
  end.set_l(lead_y);
  end.set_dl(std::tan(lead_theta));
  auto coeffs = CubicPolynomialCurve(start.l(), start.dl(), end.l(), end.dl(),
                                     end.s() - start.s());

  last_supplement_coeffs_ = coeffs;
  ADEBUG << "coeffs: " << coeffs(3) << ", " << coeffs(2) << ", " << coeffs(1)
         << ", " << coeffs(0);

  auto func = [](const Eigen::VectorXd& coeffs, const double s) {
    return s * (s * (s * coeffs(3) + coeffs(2)) + coeffs(1)) + coeffs(0);
  };

  SLPoint sample_sl_pt;
  Vec2d sample_xy_pt;
  SXYPoint pt;
  double start_s = start.s() - kRetainLength;
  last_retain_s_ = kRetainLength;
  for (double s = start_s; s < end.s(); s += 0.5) {
    sample_sl_pt.set_s(s);
    double delat_s = s - start.s();
    sample_sl_pt.set_l(func(coeffs, delat_s));
    if (delat_s < 0.0) {
      sample_sl_pt.set_l(start.l());
    }

    double pt_x = sample_sl_pt.s();
    double pt_y = sample_sl_pt.l();
    pnc::TransformVehicleToLocalCoord(origin_.x(), origin_.y(), ego_heading_,
                                      &pt_x, &pt_y);
    pt.x = pt_x;
    pt.y = pt_y;
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  last_retain_s_ = MatchPointInSupplementPath().s;
  last_supplement_method_ = Method::CUBIC_POLYNOMIAL;
}

void LeadVehicle::PolynomialPathFromFrenet(
    const ReferenceLine& reference_line) {
  SLPoint start_sl;
  if (last_ego_ref_line_id_ != reference_line.id() ||
      last_supplement_coeffs_.size() != 6) {
    pnc::PathPoint ego_path_point;
    if (FLAGS_use_utm_coordinate) {
      ego_path_point.set_x(origin_.x());
      ego_path_point.set_y(origin_.y());
      ego_path_point.set_theta(ego_heading_);
    } else {
      ego_path_point.set_x(0.0);
      ego_path_point.set_y(0.0);
      ego_path_point.set_theta(0.0);
    }
    pnc::FrenetFramePoint ego_sl =
        reference_line.GetFrenetPoint(ego_path_point);
    start_sl.set_s(ego_sl.s());
    start_sl.set_l(std::abs(ego_sl.l()) > 0.5 ? ego_sl.l() : 0.0);
    start_sl.set_dl(std::abs(ego_sl.l()) > 1.5 ? ego_sl.dl() : 0.0);
    // start_sl.set_l(ego_sl.l());
    // start_sl.set_dl(ego_sl.dl());
    start_sl.set_ddl(0.0);
    last_ego_ref_line_id_ = reference_line.id();
    ADEBUG << "PolynomialPathFromFrenet, start_s: " << start_sl.s()
           << ", start_l: " << start_sl.l() << ", start_dl: " << start_sl.dl()
           << ", start_ddl: " << start_sl.ddl();
  } else {
    SXYPoint nearest_point = MatchPointInSupplementPath();
    double nearest_point_x = nearest_point.x;
    double nearest_point_y = nearest_point.y;
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformLocalToVehicleCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &nearest_point_x, &nearest_point_y);
    }
    reference_line.XYToSL({nearest_point_x, nearest_point_y}, &start_sl);
    ADEBUG << "nearest_point.s: " << nearest_point.s
           << ", start_sl.s: " << start_sl.s()
           << ", start_sl.l: " << start_sl.l();
    double s = std::max(0.0, nearest_point.s - last_retain_s_);
    double l = QuinticPolynomialEvaluate(0, s, last_supplement_coeffs_);
    double dl = QuinticPolynomialEvaluate(1, s, last_supplement_coeffs_);
    double ddl = QuinticPolynomialEvaluate(2, s, last_supplement_coeffs_);
    start_sl.set_l(l);
    start_sl.set_dl(dl);
    start_sl.set_ddl(ddl);
    ADEBUG << "PolynomialPathFromFrenet, start_s: " << start_sl.s()
           << ", start_l: " << start_sl.l() << ", start_dl: " << start_sl.dl()
           << ", start_ddl: " << start_sl.ddl();
  }

  supplement_points_.clear();
  last_supplement_coeffs_.resize(0);

  pnc::PathPoint lv_path_point;
  lv_path_point.set_x(current_localize_.x());
  lv_path_point.set_y(current_localize_.y());
  lv_path_point.set_theta(current_localize_.theta());
  if (use_history_data_) {
    lv_path_point.set_x(histroy_trajectory_.front().x());
    lv_path_point.set_y(histroy_trajectory_.front().y());
    lv_path_point.set_theta(histroy_trajectory_.front().theta());
  }

  if (!FLAGS_use_utm_coordinate) {
    double x = lv_path_point.x();
    double y = lv_path_point.y();
    double theta = lv_path_point.theta();
    pnc::TransformLocalToVehicleCoord(
        prediction_localize_.x(), prediction_localize_.y(),
        prediction_localize_.theta(), &x, &y, &theta);
    lv_path_point.set_x(x);
    lv_path_point.set_y(y);
    lv_path_point.set_theta(theta);
  }

  pnc::FrenetFramePoint lv_sl = reference_line.GetFrenetPoint(lv_path_point);

  ADEBUG << "lv_s: " << lv_sl.s() << ", lv_l: " << lv_sl.l() << ", lv_dl: " << lv_sl.dl();

  auto coeffs = QuinticPolynomialCurve(start_sl.l(), start_sl.dl(),
                                       start_sl.ddl(), lv_sl.l(), lv_sl.dl(),
                                       0.0, lv_sl.s() - start_sl.s());
  last_supplement_coeffs_ = coeffs;
  ADEBUG << "coeffs: " << coeffs(5) << ", " << coeffs(4) << ", " << coeffs(3)
         << ", " << coeffs(2) << ", " << coeffs(1) << ", " << coeffs(0);

  auto func = [](const Eigen::VectorXd& coeffs, const double s) {
    return s * (s * (s * (s * (s * coeffs(5) + coeffs(4)) + coeffs(3)) +
                     coeffs(2)) + coeffs(1)) + coeffs(0);
  };

  SLPoint sample_sl_pt;
  Vec2d sample_xy_pt;
  SXYPoint pt;
  double start_s = std::max(0.0, start_sl.s() - kRetainLength);
  last_retain_s_ = kRetainLength;
  for (double s = start_s; s < lv_sl.s(); s += 0.5) {
    sample_sl_pt.set_s(s);
    double delat_s = s - start_sl.s();
    sample_sl_pt.set_l(func(coeffs, delat_s));
    if (delat_s < 0.0) {
      sample_sl_pt.set_l(start_sl.l());
    }
    reference_line.SLToXY(sample_sl_pt, &sample_xy_pt);

    pt.x = sample_xy_pt.x();
    pt.y = sample_xy_pt.y();
    if (supplement_points_.empty()) {
      pt.s = 0.0;
    } else {
      pt.s = supplement_points_.back().s +
             std::hypot(pt.x - supplement_points_.back().x,
                        pt.y - supplement_points_.back().y);
    }
    supplement_points_.emplace_back(pt);
  }
  if (!FLAGS_use_utm_coordinate) {
    for (auto& pt : supplement_points_) {
      pnc::TransformVehicleToLocalCoord(origin_.x(), origin_.y(), ego_heading_,
                                        &pt.x, &pt.y);
    }
  }
  last_retain_s_ = MatchPointInSupplementPath().s;
  last_supplement_method_ = Method::QUINTIC_POLYNOMIAL;
}

void LeadVehicle::ChangeFitParams(
    double* const weight, double* const seg_length) {
  constexpr double kSpeedMin = 40.0; // kph
  constexpr double kSpeedMax = 90.0; // kph
  constexpr double kWeightMin = 0.0001; 
  constexpr double kWeightMax = 0.01; 
  constexpr double kLengthMin = 5.0; 
  constexpr double kLengthMax = 40.0; 
  double v = pnc::TruckStateProvider::speed();
  double ratio = (v * 3.6 - kSpeedMin) / (kSpeedMax - kSpeedMin);
  double w = kWeightMax * (1 - ratio) + kWeightMin * ratio;
  double l = kLengthMin * (1 - ratio) + kLengthMax * ratio;
  *weight = std::fmin(kWeightMax, std::fmax(kWeightMin, w));
  *seg_length = std::fmin(kLengthMax, std::fmax(kLengthMin, l));
  const double normal_weight = *weight;
  const double normal_segment_length = *seg_length;

  if (v < 15 / 3.6 && std::fabs(current_path_point_.theta()) > (40.0 / 180.0 * M_PI)) {
    *weight = 0.15;
    *seg_length = 3.5;
  }

  if (v < 15 / 3.6 && speed_ < 15 / 3.6) {
    *weight = 0.15;
    *seg_length = 3.5;
  }

  const bool is_left_or_right_turn =
      std::fabs(current_path_point_.theta()) > 40.0 / 180.0 * M_PI;
  const bool original_turn_enter = v < 15.0 / 3.6 &&
                                   is_left_or_right_turn;
  const bool dual_vehicle_low_speed_turn_enter =
      v < 20.0 / 3.6 && speed_ < 20.0 / 3.6 && is_left_or_right_turn;
  const bool turn_enter =
      original_turn_enter || dual_vehicle_low_speed_turn_enter;
  const double motion_kappa = std::fabs(TruckStateProvider::kappa());
  const double wheel_base =
      TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const double steering_kappa =
      wheel_base > pnc::kMathEpsilon
          ? std::fabs(std::tan(TruckStateProvider::front_wheel_angle()) /
                      wheel_base)
          : std::numeric_limits<double>::infinity();
  const auto state_result = reference_fit_state_machine_.Update(
      planning_start_time_, turn_enter, v, motion_kappa, steering_kappa,
      normal_weight, normal_segment_length);
  if (state_result.active) {
    *weight = state_result.weight;
    *seg_length = state_result.segment_length;
  } else {
    ApplyLowSpeedFitParamsPostProcess(v, weight, seg_length);
  }
  ApplyTollGateFitWeight(weight);
  if (internal_ != nullptr) {
    auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
    (*name_value1)["lv.fit.weight"] = *weight;
    (*name_value1)["lv.fit.seg_m"] = *seg_length;
  }
}

void LeadVehicle::ApplyTollGateFitWeight(double* const weight) const {
  constexpr double kTollGateFitWeight = 0.05;
  if (internal_ != nullptr &&
      internal_->planning_status().has_scenario_status() &&
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE &&
      TruckStateProvider::speed() < kLeaderNearStationarySpeed &&
      speed_ < kLeaderNearStationarySpeed) {
    *weight = kTollGateFitWeight;
  }
}

bool LeadVehicle::FindLowSpeedPredictionConnection(
    const std::vector<double>& x_vec, const std::vector<double>& y_vec,
    const std::size_t history_begin,
    std::size_t* const prediction_begin,
    double* const prediction_s_origin,
    double* const connection_distance) const {
  constexpr double kBackwardDistanceM = 0.1;
  constexpr double kMaxConnectionDistanceM = 0.5;
  constexpr double kMinConnectionDirectionCos = 0.5;  // 60 degrees.
  if (!use_history_data_ || prediction_trajectroy_.empty() ||
      !(TruckStateProvider::speed() < kLeaderNearStationarySpeed &&
        speed_ < kLeaderNearStationarySpeed) ||
      x_vec.size() != y_vec.size() || x_vec.size() < 2 ||
      history_begin >= x_vec.size() - 1) {
    return true;
  }

  const double end_x = x_vec.back() + origin_.x();
  const double end_y = y_vec.back() + origin_.y();
  double direction_x = 0.0;
  double direction_y = 0.0;
  bool has_direction = false;
  for (std::size_t i = x_vec.size() - 1; i > history_begin; --i) {
    const double dx = x_vec[i] - x_vec[i - 1];
    const double dy = y_vec[i] - y_vec[i - 1];
    const double length = std::hypot(dx, dy);
    if (std::isfinite(length) && length >= kMinFoldBackSegmentLength) {
      direction_x = dx / length;
      direction_y = dy / length;
      has_direction = true;
      break;
    }
  }
  if (!has_direction) {
    return true;
  }
  const auto& first = prediction_trajectroy_.front();
  const double forward_distance =
      (first.x() - end_x) * direction_x +
      (first.y() - end_y) * direction_y;
  if (!std::isfinite(forward_distance)) {
    return false;
  }
  if (forward_distance >= -kBackwardDistanceM) {
    return true;
  }

  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < prediction_trajectroy_.size(); ++i) {
    const auto& begin = prediction_trajectroy_[i];
    const auto& end = prediction_trajectroy_[i + 1];
    const double dx = end.x() - begin.x();
    const double dy = end.y() - begin.y();
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length) || length < pnc::kMathEpsilon ||
        (dx * direction_x + dy * direction_y) / length <
            kMinConnectionDirectionCos) {
      continue;
    }
    const double ratio =
        ((end_x - begin.x()) * dx + (end_y - begin.y()) * dy) /
        (length * length);
    if (!std::isfinite(ratio) || ratio < 0.0 || ratio > 1.0) {
      continue;
    }
    const double distance = std::hypot(
        begin.x() + ratio * dx - end_x,
        begin.y() + ratio * dy - end_y);
    const double projected_s = begin.s() + ratio * (end.s() - begin.s());
    if (!std::isfinite(distance) || !std::isfinite(projected_s) ||
        distance > kMaxConnectionDistanceM || distance >= best_distance) {
      continue;
    }
    best_distance = distance;
    *prediction_begin = i + 1;
    *prediction_s_origin = projected_s;
    *connection_distance = distance;
  }
  return std::isfinite(best_distance);
}

bool LeadVehicle::GenerateReferencePoints(
  std::vector<pnc::PathPoint>* const smoothed_path_points) {
  if (smoothed_path_points == nullptr) {
    AERROR << "Input ptr is nullptr!";
    return false;
  }

  smoothed_path_points->clear();
  std::vector<double> s_vec, x_vec, y_vec;
  double sampled_end_s = 0.0;
  double seg_length = 5.0;
  double weight_position = 0.01;
  ChangeFitParams(&weight_position, &seg_length);
  ADEBUG << "seg_length, weight_position: " << seg_length << ", " << weight_position;
  SmoothPointsSample(seg_length, supplement_points_, &s_vec, &x_vec, &y_vec,
                     &sampled_end_s);
  if (use_history_data_ && speed_ < kLeaderNearStationarySpeed) {
    TrimFoldBackSamplePoints(&s_vec, &x_vec, &y_vec);
    if (!s_vec.empty()) {
      sampled_end_s = std::min(sampled_end_s, s_vec.back());
    }
  }

  if (s_vec.size() < 4) {
    AERROR << "Sample points is not enought: " << s_vec.size()
           << ", seg_length: " << seg_length
           << ", end_s: " << sampled_end_s;
    return false;
  } else {
    int num = static_cast<int>(s_vec.size());
    for (int i = 1; i < num; ++i) {
      if (s_vec[i] - s_vec[i - 1] <= pnc::kMathEpsilon) {
        AERROR << "s vector is not monotonically increasing at " << i << "/"
               << num << ", s: " << s_vec[i - 1] << " -> " << s_vec[i];
        for (const auto& s : s_vec) {
          ADEBUG << s;
        }
        return false;
      }
    }
  }

  if (sampled_end_s > 500.0) {
    AERROR << "Lead vehicle trajectory sample error.";
    Alarm::Instance()->AddErrorType(ErrorType::kLeadVehicleInPlnningError);
    return false;
  }

  Eigen::Map<Eigen::VectorXd> s_data(s_vec.data(), s_vec.size());
  Eigen::Map<Eigen::VectorXd> x_data(x_vec.data(), x_vec.size());
  Eigen::Map<Eigen::VectorXd> y_data(y_vec.data(), y_vec.size());
  
  pnc::CubicSplineSmoother spline_xs, spline_ys;
  spline_xs.Init(s_data, x_data, weight_position);
  spline_ys.Init(s_data, y_data, weight_position);

  pnc::PathPoint path_point;
  for (double s = s_vec.front(); s <= sampled_end_s; s += 0.5) {
    ConstructPointFromSpline(s, &spline_xs, &spline_ys, &path_point);
    smoothed_path_points->push_back(path_point);
  }

  // bool status = PurePursuitController::Instance()->Track(smoothed_path_points);
  // if (!status) {
  //   AERROR << "PP controller smoother failed!";
  //   return false;
  // }
  
  // last_ref_line_pts_.clear();
  // PoseInfo ref_pose;
  // for (const auto& point : *smoothed_path_points) {
  //   ref_pose.x = point.x();
  //   ref_pose.y = point.y();
  //   ref_pose.theta = point.theta();
  //   ref_pose.s = point.s();
  //   last_ref_line_pts_.emplace_back(ref_pose);
  // }

  return true;
}

void LeadVehicle::TrimFoldBackSamplePoints(
    std::vector<double>* const s_vec,
    std::vector<double>* const x_vec,
    std::vector<double>* const y_vec) {
  if (s_vec == nullptr || x_vec == nullptr || y_vec == nullptr) {
    return;
  }
  if (s_vec->size() != x_vec->size() || s_vec->size() != y_vec->size() ||
      s_vec->size() < 4) {
    return;
  }

  const std::size_t original_size = s_vec->size();
  bool has_reference_direction = false;
  double reference_dx = 0.0;
  double reference_dy = 0.0;
  std::size_t trim_index = original_size;
  double fold_back_cos = 1.0;
  double fold_back_segment_length = 0.0;

  for (std::size_t index = 1; index < original_size; ++index) {
    const double dx = x_vec->at(index) - x_vec->at(index - 1);
    const double dy = y_vec->at(index) - y_vec->at(index - 1);
    const double segment_length = std::hypot(dx, dy);
    if (segment_length < kMinFoldBackSegmentLength) {
      continue;
    }

    const double unit_dx = dx / segment_length;
    const double unit_dy = dy / segment_length;
    if (!has_reference_direction) {
      reference_dx = unit_dx;
      reference_dy = unit_dy;
      has_reference_direction = true;
      continue;
    }

    const double cos_theta = unit_dx * reference_dx + unit_dy * reference_dy;
    if (cos_theta < kFoldBackCosThreshold) {
      trim_index = index;
      fold_back_cos = cos_theta;
      fold_back_segment_length = segment_length;
      break;
    }

    reference_dx = unit_dx;
    reference_dy = unit_dy;
  }

  if (trim_index >= original_size) {
    return;
  }

  s_vec->erase(s_vec->begin() + trim_index, s_vec->end());
  x_vec->erase(x_vec->begin() + trim_index, x_vec->end());
  y_vec->erase(y_vec->begin() + trim_index, y_vec->end());
  AWARN << "Trim near-stationary leader fold-back samples, speed: "
        << speed_ << ", original_size: " << original_size
        << ", trimmed_size: " << s_vec->size()
        << ", trim_index: " << trim_index
        << ", cos_theta: " << fold_back_cos
        << ", segment_length: " << fold_back_segment_length;
}

void LeadVehicle::ConstructPointFromSpline(
    const double s,
    pnc::CubicSplineSmoother* const spline_xs,
    pnc::CubicSplineSmoother* const spline_ys,
    PathPoint* const point) {

  auto get_kappa = [](Eigen::Vector3d const& x_dx_d2x,
                      Eigen::Vector3d const& y_dy_d2y) {
    return (x_dx_d2x(1) * y_dy_d2y(2) - y_dy_d2y(1) * x_dx_d2x(2)) /
           std::pow(x_dx_d2x(1) * x_dx_d2x(1) + y_dy_d2y(1) * y_dy_d2y(1), 1.5);
  };

  size_t piece_idx = spline_xs->CalPieceIndex(s);
  Eigen::Vector3d x_dx_d2x = spline_xs->Evaluate(s, piece_idx);
  Eigen::Vector3d y_dy_d2y = spline_ys->Evaluate(s, piece_idx);
  point->set_x(x_dx_d2x(0) + origin_.x());
  point->set_y(y_dy_d2y(0) + origin_.y());
  point->set_s(s);
  point->set_theta(std::atan2(y_dy_d2y(1), x_dx_d2x(1)));
  point->set_kappa(get_kappa(x_dx_d2x, y_dy_d2y));
  double front = s - 0.0001;
  piece_idx = spline_xs->CalPieceIndex(front);
  Eigen::Vector3d front_x_dx_d2x = spline_xs->Evaluate(front, piece_idx);
  Eigen::Vector3d front_y_dy_d2y = spline_ys->Evaluate(front, piece_idx);
  double back = s + 0.0001;
  piece_idx = spline_xs->CalPieceIndex(back);
  Eigen::Vector3d back_x_dx_d2x = spline_xs->Evaluate(back, piece_idx);
  Eigen::Vector3d back_y_dy_d2y = spline_ys->Evaluate(back, piece_idx);
  double front_kappa = get_kappa(front_x_dx_d2x, front_y_dy_d2y);
  double back_kappa = get_kappa(back_x_dx_d2x, back_y_dy_d2y);
  point->set_dkappa((back_kappa - front_kappa) / 0.0002);
}

void LeadVehicle::SmoothPointsSample(
    const double seg_length,
    const std::vector<SXYPoint>& points,
    std::vector<double>* const s_vec,
    std::vector<double>* const x_vec,
    std::vector<double>* const y_vec,
    double* const sampled_end_s) {
  s_vec->clear();
  x_vec->clear();
  y_vec->clear();

  constexpr double kSplineOrder = 3;

  double supplement_length = points.empty() ? 0.0 : points.back().s - points.front().s;
  double history_length =
      (history_datas_.empty() || !use_history_data_)
          ? 0.0
          : history_datas_.back().s - history_datas_.front().s;
  double preditction_length = (prediction_trajectroy_.empty() ? 
                               0.0 : prediction_trajectroy_.back().s() - 
                                     prediction_trajectroy_.front().s());

  double total_length = supplement_length + history_length + preditction_length;
  *sampled_end_s = total_length + 20.0;

  ADEBUG << "supplement_length: " << supplement_length;
  ADEBUG << "history_length: " << history_length;
  ADEBUG << "preditction_length: " << preditction_length;
  ADEBUG << "total_length: " << total_length;

  const double spline_length = std::fmin(total_length / kSplineOrder, seg_length);
  if (internal_ != nullptr) {
    auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
    (*name_value1)["lv.fit.sample_m"] = spline_length;
  }
  const double history_sample_interval =
      std::min(spline_length, kMaxHistorySampleIntervalM);

  int sampled_sum = 0;
  double s = 0.0;
  for (const auto& pt : points) {
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(pt.x - origin_.x()); 
      y_vec->push_back(pt.y - origin_.y());
      sampled_sum = 1;
    } else if (pt.s -  s_vec->back() >= spline_length) {
      s += (pt.s - s_vec->back());
      s_vec->push_back(s);
      x_vec->push_back(pt.x - origin_.x()); 
      y_vec->push_back(pt.y - origin_.y());
      sampled_sum = 1;
    }

    // if (s_vec->back() > kReferenceLineMaxLength) {
    //   // *sampled_end_s = s_vec->back();
    //   return;
    // }
  }
  ADEBUG << (sampled_sum == 1 ? "sample supplement points" : "NOT sample supplement points");
  const std::size_t history_begin = s_vec->size();

  double sampled_points_length = 0.0;
  if (!s_vec->empty()) {
    sampled_points_length = s_vec->back();
  }

  if (!histroy_trajectory_.empty() && !x_vec->empty() && !y_vec->empty() && use_history_data_) {
    sampled_points_length +=
        std::hypot(histroy_trajectory_.at(0).x() - origin_.x() - x_vec->back(),
                   histroy_trajectory_.at(0).y() - origin_.y() - y_vec->back());
  }
  ADEBUG << "Supplement path, sampled_points_length: " << sampled_points_length;
  int sampled_his = 0;
  if (use_history_data_) {
    int num = static_cast<int>(histroy_trajectory_.size());
    for (int i = 0; i < num; ++i) {
      if (s_vec->empty()) {
        s = 0.0;
        s_vec->push_back(s);
        x_vec->push_back(histroy_trajectory_.at(i).x() - origin_.x());
        y_vec->push_back(histroy_trajectory_.at(i).y() - origin_.y());
        sampled_his = 1;
      } else if (history_datas_.at(i).s + sampled_points_length - s_vec->back() >=
                 history_sample_interval) {
        s = history_datas_.at(i).s + sampled_points_length;
        s_vec->push_back(s);
        x_vec->push_back(histroy_trajectory_.at(i).x() - origin_.x());
        y_vec->push_back(histroy_trajectory_.at(i).y() - origin_.y());
        sampled_his = 1;
      } else if (i == num - 1 &&
                 history_datas_.at(i).s + sampled_points_length - s_vec->back() >=
                     history_sample_interval / 10.0) {
        s = history_datas_.at(i).s + sampled_points_length;
        s_vec->push_back(s);
        x_vec->push_back(histroy_trajectory_.at(i).x() - origin_.x());
        y_vec->push_back(histroy_trajectory_.at(i).y() - origin_.y());
        sampled_his = 1;
      }

      // if (s_vec->back() > kReferenceLineMaxLength) {
      //   // *sampled_end_s = s_vec->back();
      //   return;
      // }
    }
  }
  ADEBUG << (sampled_his == 1 ? "sample history points"
                              : "NOT sample history points");

  std::size_t prediction_begin = 0;
  double prediction_s_origin = 0.0;
  double connection_distance = 0.0;
  const bool allow_prediction = FindLowSpeedPredictionConnection(
      *x_vec, *y_vec, history_begin, &prediction_begin,
      &prediction_s_origin, &connection_distance);
  if (allow_prediction && prediction_begin > 0) {
    // Do not count the backward overlap in the forward reference-line s.
    sampled_points_length =
        s_vec->back() + connection_distance - prediction_s_origin;
  } else if (!prediction_trajectroy_.empty() && !s_vec->empty() && !x_vec->empty() &&
      !y_vec->empty()) {
    sampled_points_length = s_vec->back() + std::hypot(
        prediction_trajectroy_.at(0).x() - origin_.x() - x_vec->back(),
        prediction_trajectroy_.at(0).y() - origin_.y() - y_vec->back());
  }
  ADEBUG << "Supplement + history path, sampled_points_length: " << sampled_points_length;
  int sampled_pre = 0;
  int index = static_cast<int>(prediction_begin);
  // int index_final = 0;
  int pre_num = static_cast<int>(prediction_trajectroy_.size());
  for (; allow_prediction && index < pre_num; ++index) {
    const auto& pt = prediction_trajectroy_[index];
    if (s_vec->empty()) {
      s = 0.0;
      s_vec->push_back(s);
      x_vec->push_back(pt.x() - origin_.x()); 
      y_vec->push_back(pt.y() - origin_.y());
      sampled_pre = 1;
      // index_final = index;
    } else if (pt.s() + sampled_points_length - s_vec->back() >= spline_length) {
      s = pt.s() + sampled_points_length;
      s_vec->push_back(s);
      x_vec->push_back(pt.x() - origin_.x()); 
      y_vec->push_back(pt.y() - origin_.y());
      sampled_pre = 1;
      // index_final = index;
    } else if (index == pre_num - 1
               && pt.s() + sampled_points_length - s_vec->back() >= spline_length / 5.0) {
      s = pt.s() + sampled_points_length;
      s_vec->push_back(s);
      x_vec->push_back(pt.x() - origin_.x()); 
      y_vec->push_back(pt.y() - origin_.y());
      sampled_pre = 1;
      // index_final = index;
    }
    
    // if (s_vec->back() > kReferenceLineMaxLength) {
    //   // *sampled_end_s = s_vec->back();
    //   return;
    // }
  } 
  // if (pre_num >= 1 && index_final < pre_num) {
  //   *sampled_end_s = s_vec->back() + prediction_trajectroy_[pre_num - 1].s() - 
  //                                    prediction_trajectroy_[index_final].s();
  // }
  if (!s_vec->empty()) {
    *sampled_end_s = s_vec->back() + (allow_prediction ? 5.0 : 0.0);
  }
  ADEBUG << (sampled_pre == 1 ? "sample prediction points" : "NOT sample prediction points");
}

bool LeadVehicle::IsMoveBack(const pnc::Vec2d& origin_xy,
                             const double origin_theta, const pnc::Vec2d& pt0,
                             const pnc::Vec2d& pt1) {
  double x0 = pt0.x();
  double y0 = pt0.y();
  pnc::TransformLocalToVehicleCoord(origin_xy.x(), origin_xy.y(), origin_theta,
                                    &x0, &y0);

  double x1 = pt1.x();
  double y1 = pt1.y();
  pnc::TransformLocalToVehicleCoord(origin_xy.x(), origin_xy.y(), origin_theta,
                                    &x1, &y1);

  double delta_x = x1 - x0;
  if (delta_x > pnc::kMathEpsilon) {
    return false;
  }
  return true;
}

void LeadVehicle::SetReferenceLineProperties(
    ReferenceLine* const reference_line,
    const bool has_map) {
  // ID
  reference_line->set_id(std::to_string(virtual_lane_id_));
  reference_line->set_left_lane_id("");
  reference_line->set_right_lane_id("");

  // Width infos
  (void)has_map;
  reference_line->set_lane_width(3.8);

  reference_line->set_left_road_width(reference_line->lane_width() / 2);
  reference_line->set_right_road_width(reference_line->lane_width() / 2);

  // speed infos
  reference_line->set_min_speed_limit(0.0 / 3.6);
  reference_line->set_max_speed_limit(120.0 / 3.6);

  // lane marking infos
  reference_line->set_left_lane_marking_type(pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  reference_line->set_right_lane_marking_type(pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);

  reference_line->set_left_lane_marking_quality(
      pnc::LaneMarkingQuality::MARKING_VALID);
  reference_line->set_right_lane_marking_quality(
      pnc::LaneMarkingQuality::MARKING_VALID);

  // lane property infos
  reference_line->set_lane_order(pnc::LaneOrder::FIRST_LANE);
  reference_line->set_lane_type(pnc::LaneType::LAT_NORMA);
  reference_line->set_restricted_lane_type(pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE);
  reference_line->set_is_emergency_lane(false);
  reference_line->set_is_death_lane(false, 500.0); 
  reference_line->set_is_recommended_lane(true);
  
  double start_x = histroy_trajectory_.front().x();
  double start_y = histroy_trajectory_.front().y();
  double end_x = histroy_trajectory_.back().x();
  double end_y = histroy_trajectory_.back().y();
  if (!FLAGS_use_utm_coordinate) {
    pnc::TransformLocalToVehicleCoord(
        origin_.x(), origin_.y(), ego_heading_,
        &start_x, &start_y);
    pnc::TransformLocalToVehicleCoord(
        origin_.x(), origin_.y(), ego_heading_,
        &end_x, &end_y);
  }

  SLPoint history_path_start_sl, history_path_end_sl;
  reference_line->XYToSL(Vec2d(start_x, start_y),
                         &history_path_start_sl);

  reference_line->XYToSL(Vec2d(end_x, end_y),
                         &history_path_end_sl);

  reference_line->set_platooning_property(
      PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH,
      std::to_string(virtual_lane_id_),
      lane_id_,
      history_path_start_sl.s(),
      history_path_end_sl.s());
}

Eigen::VectorXd LeadVehicle::CalculateCubicPolyCurve(
    const double x_0, const double y_0, const double dy_0,
    const double x_1, const double y_1, const double dy_1) {
  double x_0_2 = x_0 * x_0;
  double x_0_3 = x_0_2 * x_0;
  double x_1_2 = x_1 * x_1;
  double x_1_3 = x_1_2 * x_1;

  Eigen::MatrixXd A(4, 4);
  A << 1, x_0, x_0_2, x_0_3,
       0, 1, 2 * x_0, 3 * x_0_2,
       1, x_1, x_1_2, x_1_3,
       0, 1, 2 * x_1, 3 * x_1_2;

  Eigen::VectorXd y(4);
  y << y_0, dy_0, y_1, dy_1;
  Eigen::VectorXd coeffs = A.colPivHouseholderQr().solve(y);
  return coeffs;
}

Eigen::VectorXd LeadVehicle::CubicPolynomialCurve(const double x0,
                                                  const double dx0,
                                                  const double x1,
                                                  const double dx1,
                                                  const double p) {
  Eigen::VectorXd coeffs(4);
  coeffs(0) = x0;
  coeffs(1) = dx0;
  const double p2 = p * p;
  const double p3 = p * p2;
  coeffs(2) = (3 * x1 - p * dx1 - 3 * x0 - 2 * p * dx0) / p2;
  coeffs(3) = (p * dx1 - 2 * x1 + p * dx0 + 2 * x0) / p3;
  return coeffs;
}

Eigen::VectorXd LeadVehicle::QuinticPolynomialCurve(
    const double x0, const double dx0, const double ddx0, 
    const double x1, const double dx1, const double ddx1, const double p) {
  Eigen::VectorXd coeffs(6);

  coeffs(0) = x0;
  coeffs(1) = dx0;
  coeffs(2) = ddx0 / 2.0;

  const double p2 = p * p;
  const double p3 = p * p2;

  // the direct analytical method is at least 6 times faster than using matrix
  // inversion.
  const double c0 = (x1 - 0.5 * p2 * ddx0 - dx0 * p - x0) / p3;
  const double c1 = (dx1 - ddx0 * p - dx0) / p2;
  const double c2 = (ddx1 - ddx0) / p;

  coeffs(3) = 0.5 * (20.0 * c0 - 8.0 * c1 + c2);
  coeffs(4) = (-15.0 * c0 + 7.0 * c1 - c2) / p;
  coeffs(5) = (6.0 * c0 - 3.0 * c1 + 0.5 * c2) / p2;

  return coeffs;
}

double LeadVehicle::QuinticPolynomialEvaluate(const int& order, const double& p,
                                              const Eigen::VectorXd& coef) {
  switch (order) {
    case 0: {
      return ((((coef(5) * p + coef(4)) * p + coef(3)) * p + coef(2)) * p +
              coef(1)) * p + coef(0);
    }
    case 1: {
      return (((5.0 * coef(5) * p + 4.0 * coef(4)) * p + 3.0 * coef(3)) * p +
              2.0 * coef(2)) * p + coef(1);
    }
    case 2: {
      return (((20.0 * coef(5) * p + 12.0 * coef(4)) * p) + 6.0 * coef(3)) * p +
             2.0 * coef(2);
    }
    case 3: {
      return (60.0 * coef(5) * p + 24.0 * coef(4)) * p + 6.0 * coef(3);
    }
    case 4: {
      return 120.0 * coef(5) * p + 24.0 * coef(4);
    }
    case 5: {
      return 120.0 * coef(5);
    }
    default:
      return 0.0;
  }
}

void LeadVehicle::CreateObstacle() {
  Vec2d center(current_localize_.x(), current_localize_.y());
  double theta = current_localize_.theta();
  if (!FLAGS_use_utm_coordinate) {
    pnc::LocalizePose from;
    pnc::LocalizePose to;
    from.x = prediction_localize_.x();
    from.y = prediction_localize_.y();
    from.heading = prediction_localize_.theta();
    to.x = origin_.x();
    to.y = origin_.y();
    to.heading = ego_heading_;
    pnc::PathPoint point;
    point.set_x(current_path_point_.x());
    point.set_y(current_path_point_.y());
    point.set_theta(current_path_point_.theta());
    pnc::PathPointPropagate(from, to, &point);

    center.set_x(point.x());
    center.set_y(point.y());
    theta = point.theta();
  }
  box_ = pnc::Box2d(
      center.x(), center.y(), theta, length_, width_);
  
  // int num = static_cast<int>(info_.prediction_trajectory_size());
  // std::vector<TrajectoryPoint> prediction_trajectroy;
  // for (int i = 1; i < num; ++i) {
  //   prediction_trajectroy.push_back(info_.prediction_trajectory(i));
  // }
  obstacle_ptr_ = std::move(Obstacle::CreateObstacle(
      id_, speed_, accelerate_, box_, prediction_, maneuver_type_, true));
}

void LeadVehicle::CreateTractorTrailerObstacle() {
  // parameters
  const double rear_axle_to_center =
      TruckConfigProvider::GetConfig().tractor_config().rear_axle_to_center();
  const double tractor_rear_axle_to_hitch =
      TruckConfigProvider::GetConfig().tractor_rear_axle_to_hitch();
  // const double hitch_to_trailer_center =
  //     -TruckConfigProvider::GetConfig().trailer_config().front_axle_to_center();
  const double front_edge_to_center =
      TruckConfigProvider::GetConfig().tractor_config().front_edge_to_center();

  double em_x = info_.position().x();
  double em_y = info_.position().y();
  double em_theta = info_.position().theta();
  double em_length = info_.length();
  double em_width = info_.width();

  double lead_shift_dis =
      em_length / 2 - (front_edge_to_center + rear_axle_to_center);

  double tractor_rear_axle_x = em_x + lead_shift_dis * cos(em_theta);
  double tractor_rear_axle_y = em_y + lead_shift_dis * sin(em_theta);

  double trailer_length =
      em_length -
      (front_edge_to_center + rear_axle_to_center + tractor_rear_axle_to_hitch);
  double trailer_width = em_width;
  double trailer_theta = pnc::NormalizeAngle(em_theta + info_.tralier_angle());

  // tractor
  Vec2d tractor_center(
      tractor_rear_axle_x + rear_axle_to_center * std::cos(em_theta),
      tractor_rear_axle_y + rear_axle_to_center * std::sin(em_theta));
  double tractor_theta = em_theta;

  ADEBUG << "tractor(x, y): "
         << tractor_rear_axle_x + rear_axle_to_center * std::cos(em_theta)
         << ", "
         << tractor_rear_axle_y + rear_axle_to_center * std::sin(em_theta);

  if (!FLAGS_use_utm_coordinate) {
    pnc::LocalizePose from;
    pnc::LocalizePose to;
    from.x = prediction_localize_.x();
    from.y = prediction_localize_.y();
    from.heading = prediction_localize_.theta();
    to.x = origin_.x();
    to.y = origin_.y();
    to.heading = ego_heading_;

    pnc::PathPoint tractor_center_point;
    tractor_center_point.set_x(tractor_center.x());
    tractor_center_point.set_y(tractor_center.y());
    tractor_center_point.set_theta(tractor_theta);
    pnc::PathPointPropagate(from, to, &tractor_center_point);

    tractor_center.set_x(tractor_center_point.x());
    tractor_center.set_y(tractor_center_point.y());
    tractor_theta = tractor_center_point.theta();
  }

  tractor_box_ = pnc::Box2d(tractor_center.x(), tractor_center.y(),
                            tractor_theta, length_, width_);

  tractor_obstacle_ptr_ =
      std::move(Obstacle::CreateObstacle(id_, speed_, accelerate_, tractor_box_,
                                         prediction_, maneuver_type_, true));

  // trailer
  if (is_trailer_valided_) {
    Vec2d hitch_pt(
        tractor_rear_axle_x - tractor_rear_axle_to_hitch * std::cos(em_theta),
        tractor_rear_axle_y - tractor_rear_axle_to_hitch * std::sin(em_theta));

    Vec2d trailer_center(
        hitch_pt.x() - trailer_length / 2 * std::cos(trailer_theta),
        hitch_pt.y() - trailer_length / 2 * std::sin(trailer_theta));

    ADEBUG << "trailer(x, y): "
           << hitch_pt.x() - trailer_length / 2 * std::cos(trailer_theta)
           << ", "
           << hitch_pt.y() - trailer_length / 2 * std::sin(trailer_theta);

    if (!FLAGS_use_utm_coordinate) {
      pnc::LocalizePose from;
      pnc::LocalizePose to;
      from.x = prediction_localize_.x();
      from.y = prediction_localize_.y();
      from.heading = prediction_localize_.theta();
      to.x = origin_.x();
      to.y = origin_.y();
      to.heading = ego_heading_;

      pnc::PathPoint trailer_center_point;
      trailer_center_point.set_x(trailer_center.x());
      trailer_center_point.set_y(trailer_center.y());
      trailer_center_point.set_theta(trailer_theta);
      pnc::PathPointPropagate(from, to, &trailer_center_point);

      trailer_center.set_x(trailer_center_point.x());
      trailer_center.set_y(trailer_center_point.y());
      trailer_theta = trailer_center_point.theta();
    }

    trailer_box_ = pnc::Box2d(trailer_center.x(), trailer_center.y(),
                              trailer_theta, trailer_length, trailer_width);

    trailer_obstacle_ptr_ = std::move(
        Obstacle::CreateObstacle(id_, speed_, accelerate_, trailer_box_,
                                 prediction_, maneuver_type_, true));
  }
}

bool LeadVehicle::IsOvertakeLeadVehicle(
    const std::list<ReferenceLine>& reference_lines) {
  for (const auto& ref_line : reference_lines) {
    if (ref_line.id() == lane_id_) {
        Vec2d lv(current_localize_.x(), current_localize_.y());
        if (!FLAGS_use_utm_coordinate) {
          lv.set_x(current_path_point_.x());
          lv.set_y(current_path_point_.y());
        }
        SLPoint lv_sl, ego_sl;
      if (ref_line.XYToSL(lv, &lv_sl) &&
          ((FLAGS_use_utm_coordinate && ref_line.XYToSL(origin_, &ego_sl)) || 
           (!FLAGS_use_utm_coordinate && ref_line.XYToSL(Vec2d(0.0, 0.0), &ego_sl))) &&
          ego_sl.s() - lv_sl.s() > 50.0) {
        return true;
      }
    }
  }
    
  double x = origin_.x();
  double y = origin_.y();
  pnc::TransformLocalToVehicleCoord(
      current_localize_.x(), current_localize_.y(), current_localize_.theta(),
      &x, &y);
  if (x > 50.0) {
    return true;
  }

  x = current_localize_.x();
  y = current_localize_.y();
  pnc::TransformLocalToVehicleCoord(
      origin_.x(), origin_.y(), ego_heading_,
      &x, &y);
  if (x < -50.0) {
    return true;
  }

  return false;
}

void LeadVehicle::CalculateLaneChangeProperty(
    const std::list<ReferenceLine>& reference_lines) {
  if (history_datas_.empty() ||
      reference_line_.reference_points().empty() ||
      lv_dis2_nearest_lane_ > 5.0) {
    is_lane_change_ = false;
    lane_change_start_point_ = PathPoint();
    lane_change_direction_ = TurnSignal::TURN_NONE;
    return;
  }

  if (is_lane_change_ == false) {
    const int num = static_cast<int>(history_datas_.size());
    SLPoint ego_sl;
    const bool has_ego_sl =
        FLAGS_use_utm_coordinate
            ? reference_line_.XYToSL(origin_, &ego_sl)
            : reference_line_.XYToSL(Vec2d(0.0, 0.0), &ego_sl);
    for (int i = 0; i < num; ) {
      if (history_datas_[i].turn_signal == TurnSignal::TURN_NONE) {
        ++i;
        continue;
      }

      // 以整段连续打灯的第一帧为基准点。原来按"该帧在自车前方"逐点找基准点，
      // 会把基准点每帧重锚到自车正前方，判据退化成"自车-领航车时距内横移 0.5m"，
      // 慢速横移全被滑动窗丢掉（实测窗口只有 1.8s）。
      const TurnSignal seg_signal = history_datas_[i].turn_signal;
      const int seg_end = TurnSignalSegmentEnd(i);

      // 刚结束的那次变道，自车还没开过段末时会被重扫出来，跳过。
      if (history_datas_[i].timestamp <= lane_change_end_time_) {
        ADEBUG << "skip signal segment of the finished lane change, begin="
               << i << " seg_end=" << seg_end;
        i = seg_end + 1;
        continue;
      }

      // 整段都已被自车驶过说明该次变道已经结束，跳过。
      HistoryDate end_data = history_datas_[seg_end];
      if (!FLAGS_use_utm_coordinate) {
        pnc::TransformLocalToVehicleCoord(
            origin_.x(), origin_.y(), ego_heading_,
            &end_data.x, &end_data.y, &end_data.theta);
      }
      SLPoint seg_end_sl;
      if (!has_ego_sl ||
          !reference_line_.XYToSL(Vec2d(end_data.x, end_data.y), &seg_end_sl) ||
          seg_end_sl.s() - ego_sl.s() <= pnc::kMathEpsilon) {
        i = seg_end + 1;
        continue;
      }

      if (!CalculateLaneChangeProperty(reference_lines, seg_signal, seg_end,
                                       &i)) {
        continue;
      }

      // 用段末（领航车当前位置）判断是否路口转弯：原来传的基准点其实落在自车
      // 附近，等于用自车位置判路口，会比领航车实际到达路口晚一个车间距。
      if (IsTurnAlongLane(end_data, reference_lines)) {
        ADEBUG << "lane change vetoed by IsTurnAlongLane";
        is_lane_change_ = false;
        lane_change_start_point_ = PathPoint();
        lane_change_direction_ = TurnSignal::TURN_NONE;
        i = seg_end + 1;
        continue;
      }
      if (IsContinueLastLaneChange(i)) {
        ADEBUG << "lane change vetoed by IsContinueLastLaneChange";
        is_lane_change_ = false;
        lane_change_start_point_ = PathPoint();
        lane_change_direction_ = TurnSignal::TURN_NONE;
      } else {
        ADEBUG << "lead vehicle lane change detected, dir="
               << TurnDirection(lane_change_direction_)
               << ", signal_on_idx=" << i << ", seg_end=" << seg_end;
        last_lane_change_direction_ = TurnSignal::TURN_NONE;
      }
      return;
    }
  } else {
    last_lane_change_direction_ = lane_change_direction_;
    if (IsLaneChangePointDeadth(reference_lines)) {
      if (CompleteLaneChange(reference_lines)) {
        is_lane_change_ = false;
        lane_change_start_point_ = PathPoint();
        lane_change_direction_ = TurnSignal::TURN_NONE;
        lane_change_end_time_ = history_datas_.back().timestamp;
      }
    }
    TransLaneChangePointToCurrent();
  }
}

bool LeadVehicle::CompleteLaneChange(
    const std::list<ReferenceLine>& reference_lines) {

  // 灯灭要持续超过 kMaxTurnSignalGap 才算变道结束，否则一次闪断就会把刚判出来的
  // 变道状态清掉。
  if (current_turn_signal_ != last_lane_change_direction_ &&
      !IsTurnSignalRecentlyOn(last_lane_change_direction_)) {
    return true;
  }

  std::list<ReferenceLine>::const_iterator origin_lane_iter = reference_lines.end();
  for (auto it = reference_lines.begin(); it != reference_lines.end(); ++it) {
    if (it->id() == lane_id_before_lane_change_) {
      origin_lane_iter = it;
      break;
    }
  }

  double x = fist_time_lane_change_start_point_.x();
  double y = fist_time_lane_change_start_point_.y();
  double lv_x = current_localize_.x();
  double lv_y = current_localize_.y();
  if (!FLAGS_use_utm_coordinate) {
    pnc::TransformLocalToVehicleCoord(
        origin_.x(), origin_.y(), ego_heading_,
        &x, &y);

    pnc::TransformLocalToVehicleCoord(
        origin_.x(), origin_.y(), ego_heading_,
        &lv_x, &lv_y);
  }

  constexpr double kKeepLaneChangeThreshold = 2.2;
  if (origin_lane_iter == reference_lines.end()) {
    // use lateral distance between lane_chage_point and current point
    std::list<ReferenceLine>::const_iterator ego_iter = reference_lines.end();
    for (auto it = reference_lines.begin(); it != reference_lines.end(); ++it) {
      if (it->id() == lane_id_) {
        ego_iter = it;
        break;
      }
    }
    if (ego_iter == reference_lines.end()) {
      return true;
    }

    SLPoint lane_change_pt_sl, current_sl;
    if (ego_iter->XYToSL(Vec2d(x, y), &lane_change_pt_sl) &&
        ego_iter->XYToSL(Vec2d(lv_x, lv_y), &current_sl) &&
        std::fabs(current_sl.l() - lane_change_pt_sl.l()) < kKeepLaneChangeThreshold) {
      return false;
    } else {
      return true;
    }
  } else {
    // use lateral distance between origin lane and current point
    SLPoint current_sl;
    if (lane_id_before_lane_change_ == lane_id_) {
      return false;
    } else if (origin_lane_iter->XYToSL(Vec2d(lv_x, lv_y), &current_sl) &&
               std::fabs(current_sl.l()) < kKeepLaneChangeThreshold) {
      return false;
    } else {
      return true;
    }
  }
}

bool LeadVehicle::CalculateLaneChangeProperty(
    const std::list<ReferenceLine>& reference_lines,
    const TurnSignal& turn_direction,
    const int seg_end,
    int* const start_turn_index) {
  std::list<ReferenceLine>::const_iterator ego_iter = reference_lines.end();
  for (auto it = reference_lines.begin(); it != reference_lines.end(); ++it) {
    if (it->id() == lane_id_) {
      ego_iter = it;
      break;
    }
  }

  int num = static_cast<int>(history_datas_.size());
  if (ego_iter == reference_lines.end() || *start_turn_index >= num) {
    *start_turn_index = num;
    return false;
  }

  HistoryDate data = history_datas_[*start_turn_index];
  if (!FLAGS_use_utm_coordinate) {
    pnc::TransformLocalToVehicleCoord(
        origin_.x(), origin_.y(), ego_heading_,
        &data.x, &data.y, &data.theta);
  }
  SLPoint start_sl;
  if (!ego_iter->XYToSL(Vec2d(data.x, data.y),
                        &start_sl)) {
    ++(*start_turn_index);
    return false;
  }

  SLPoint pt_sl;
  const int scan_begin = *start_turn_index;
  double max_dl = 0.0;   // 朝打灯方向的最大横移，仅用于日志
  // 同向变道刚结束时，领航车还会往新车道中心靠，这段横移不算新变道：要越过
  // 车道中心往打灯一侧偏出才算。
  constexpr double kOutwardL = 0.5;
  const bool need_outward = last_lane_change_direction_ == turn_direction;
  for (int i = *start_turn_index + 1; i <= seg_end; ++i) {
    // 段内的短暂灯灭（V2V 灯态会闪断）跳过即可，不清掉已累积的横移。
    if (history_datas_[i].turn_signal != turn_direction) {
      continue;
    }

    HistoryDate data = history_datas_[i];
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformLocalToVehicleCoord(
          origin_.x(), origin_.y(), ego_heading_,
          &data.x, &data.y, &data.theta);
    }

    if (!ego_iter->XYToSL(Vec2d(data.x, data.y), &pt_sl)) {
      continue;
    }

    max_dl = std::fmax(max_dl, turn_direction == TurnSignal::TURN_LEFT
                                   ? pt_sl.l() - start_sl.l()
                                   : start_sl.l() - pt_sl.l());

    if (turn_direction == TurnSignal::TURN_LEFT &&
        pt_sl.l() - start_sl.l() > 0.5 &&
        (!need_outward || pt_sl.l() > kOutwardL)) {
      for (int j = *start_turn_index + 1; j <= i; ++j) {
        HistoryDate ddata = history_datas_[j];
        if (!FLAGS_use_utm_coordinate) {
          pnc::TransformLocalToVehicleCoord(
              origin_.x(), origin_.y(), ego_heading_,
              &ddata.x, &ddata.y, &ddata.theta);
        }
        if (!ego_iter->XYToSL(Vec2d(ddata.x, ddata.y), &pt_sl)) {
          continue;
        }
        if (pt_sl.l() - start_sl.l() > 0.1) {
          is_lane_change_ = true;
          lane_change_start_point_ = reference_line_.GetReferencePoint(ddata.x, ddata.y);
          if (!FLAGS_use_utm_coordinate) {
            double x = lane_change_start_point_.x();
            double y = lane_change_start_point_.y();
            double theta = lane_change_start_point_.theta();
            pnc::TransformVehicleToLocalCoord(
                origin_.x(), origin_.y(), ego_heading_,
                &x, &y, &theta);
            lane_change_start_point_.set_x(x);
            lane_change_start_point_.set_y(y);
            lane_change_start_point_.set_theta(theta);
          }
          lane_change_direction_ = TurnSignal::TURN_LEFT;
          lane_id_before_lane_change_ = ddata.lane_id;
          fist_time_lane_change_start_point_ = lane_change_start_point_;
          return true;
        }
      }
      
    } else if (turn_direction == TurnSignal::TURN_RIGHT &&
               pt_sl.l() - start_sl.l() < -0.5 &&
               (!need_outward || pt_sl.l() < -kOutwardL)) {
      for (int j = *start_turn_index + 1; j <= i; ++j) {
        HistoryDate ddata = history_datas_[j];
        if (!FLAGS_use_utm_coordinate) {
          pnc::TransformLocalToVehicleCoord(
              origin_.x(), origin_.y(), ego_heading_,
              &ddata.x, &ddata.y, &ddata.theta);
        }
        if (!ego_iter->XYToSL(Vec2d(ddata.x, ddata.y), &pt_sl)) {
          continue;
        }
        if (pt_sl.l() - start_sl.l() < -0.1) {
          is_lane_change_ = true;
          lane_change_start_point_ = reference_line_.GetReferencePoint(ddata.x, ddata.y);
          if (!FLAGS_use_utm_coordinate) {
            double x = lane_change_start_point_.x();
            double y = lane_change_start_point_.y();
            double theta = lane_change_start_point_.theta();
            pnc::TransformVehicleToLocalCoord(
                origin_.x(), origin_.y(), ego_heading_,
                &x, &y, &theta);
            lane_change_start_point_.set_x(x);
            lane_change_start_point_.set_y(y);
            lane_change_start_point_.set_theta(theta);
          }
          lane_change_direction_ = TurnSignal::TURN_RIGHT;
          lane_id_before_lane_change_ = ddata.lane_id;
          fist_time_lane_change_start_point_ = lane_change_start_point_;
          return true;
        }
      }
    }
  }
  ADEBUG << "lead vehicle turn signal on but lateral offset < 0.5m, begin="
         << scan_begin << " seg_end=" << seg_end << " dt="
         << history_datas_[seg_end].timestamp -
                history_datas_[scan_begin].timestamp
         << "s start_l=" << start_sl.l() << " max_dl=" << max_dl
         << " end_l=" << pt_sl.l() << " need_outward=" << need_outward
         << " lane=" << lane_id_;
  *start_turn_index = seg_end + 1;
  return false;
}

// 返回从 begin 起这段连续打灯的最后一帧下标。不超过 kMaxTurnSignalGap 的
// 空档仍算同一段，避免累积的横移被闪断的灯态清零。
int LeadVehicle::TurnSignalSegmentEnd(const int begin) const {
  const int num = static_cast<int>(history_datas_.size());
  const TurnSignal dir = history_datas_[begin].turn_signal;
  int end = begin;
  for (int i = begin + 1; i < num; ++i) {
    if (history_datas_[i].turn_signal == dir) {
      end = i;
    } else if (history_datas_[i].turn_signal != TurnSignal::TURN_NONE ||
               history_datas_[i].timestamp - history_datas_[end].timestamp >
                   kMaxTurnSignalGap) {
      break;
    }
  }
  return end;
}

// 最近 kMaxTurnSignalGap 内领航车是否还打过 dir 方向的灯。
bool LeadVehicle::IsTurnSignalRecentlyOn(const TurnSignal& dir) const {
  if (history_datas_.empty()) {
    return false;
  }
  const double now = history_datas_.back().timestamp;
  for (auto it = history_datas_.rbegin(); it != history_datas_.rend(); ++it) {
    if (now - it->timestamp > kMaxTurnSignalGap) {
      break;
    }
    if (it->turn_signal == dir) {
      return true;
    }
  }
  return false;
}

bool LeadVehicle::IsLaneChangePointDeadth(
    const std::list<ReferenceLine>& reference_lines) {
  std::list<ReferenceLine>::const_iterator ego_iter = reference_lines.end();
  for (auto it = reference_lines.begin(); it != reference_lines.end(); ++it) {
    if (it->id() == lane_id_) {
      ego_iter = it;
      break;
    }
  }

  if (ego_iter == reference_lines.end()) {
    return true;
  }

  if (std::fabs(lane_change_start_point_.x()) < pnc::kMathEpsilon &&
      std::fabs(lane_change_start_point_.y()) < pnc::kMathEpsilon) {
    return true;
  }

  int num = static_cast<int>(history_datas_.size());
  int nearest_index = 0;
  double neareast_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < num; ++i) {
    double dis = std::hypot(history_datas_[i].x - lane_change_start_point_.x(),
                            history_datas_[i].y - lane_change_start_point_.y());
    if (dis < neareast_dis) {
      neareast_dis = dis;
      nearest_index = i;
    }
  }

  SLPoint lane_change_pt_sl, ego_sl;
  double x = lane_change_start_point_.x();
  double y = lane_change_start_point_.y();
  if (!FLAGS_use_utm_coordinate) {
    pnc::TransformLocalToVehicleCoord(origin_.x(), origin_.y(), ego_heading_,
                                      &x, &y);
  }
  if (!ego_iter->XYToSL(Vec2d(x, y), &lane_change_pt_sl) ||
      !(FLAGS_use_utm_coordinate && ego_iter->XYToSL(origin_, &ego_sl) ||
        !FLAGS_use_utm_coordinate &&
            ego_iter->XYToSL(Vec2d(0.0, 0.0), &ego_sl))) {
    return true;
  }

  if (nearest_index == 0 &&
      (ego_sl.s() - lane_change_pt_sl.s()) > pnc::kMathEpsilon) {
    return true;
  }
  
  SLPoint ego_sl_on_lv;
  if (!reference_line_.XYToSL(Vec2d(0.0, 0.0), &ego_sl_on_lv)) {
    return true;
  }

  if (std::fabs(ego_sl_on_lv.l()) < 0.5 &&
      ego_sl.s() - lane_change_pt_sl.s() > 30.0) {
    return true;
  }

  return false;
}

bool LeadVehicle::IsContinueLastLaneChange(const int index) {
  if (last_lane_change_direction_ == TurnSignal::TURN_NONE) {
    return false;
  }

  int num = std::min(index, static_cast<int>(history_datas_.size()));
  num = std::max(0, num);
  // 只有灭灯持续超过 kMaxTurnSignalGap 才算新的一段；否则一次闪断会让同一次变道
  // 在完成后被当成新变道重新判出来。
  double gap_start = -1.0;
  for (int i = 0; i < num; ++i) {
    const TurnSignal& signal = history_datas_[i].turn_signal;
    if (signal == last_lane_change_direction_) {
      gap_start = -1.0;
    } else if (signal != TurnSignal::TURN_NONE) {
      return false;
    } else if (gap_start < 0.0) {
      gap_start = history_datas_[i].timestamp;
    } else if (history_datas_[i].timestamp - gap_start > kMaxTurnSignalGap) {
      return false;
    }
  }
  return true;
}

bool LeadVehicle::IsTurnAlongLane(
    const HistoryDate& ponit, 
    const std::list<ReferenceLine>& reference_lines) {
  if (lane_id_ == "" || reference_lines.empty()) {
    return false;
  }

  std::list<ReferenceLine>::const_iterator ego_iter = reference_lines.end();
  for (auto it = reference_lines.begin(); it != reference_lines.end(); ++it) {
    if (it->id() == lane_id_) {
      ego_iter = it;
      break;
    }
  }

  if (ego_iter == reference_lines.end()) {
    return false;
  }
  
  SLPoint pt_sl;
  if(!ego_iter->XYToSL(Vec2d(ponit.x, ponit.y), &pt_sl)) {
    return false;
  }
  
  std::vector<double> distance;
  ego_iter->DistanceToTurn(pt_sl.s(), &distance);
  for (const auto dis : distance) {
    if (dis > -pnc::kMathEpsilon &&
        dis < 30.0 + pnc::kMathEpsilon) {   
      return true;
    }
  }
  return false;
}

void LeadVehicle::DrawDebugInfo() {
  pnc::Debug* debug_info = internal_->mutable_debug_info();
  std::string lead_vehicle_label = "Lead Vehicle";
  std::string ego_label = "Ego Vehicle";
  // add path chart
  if (!lv_pose_his_.empty() || !ego_pose_his_.empty()) {
    double x_min = std::numeric_limits<double>::max();
    double x_max = -std::numeric_limits<double>::max();
    double y_min = std::numeric_limits<double>::max();
    double y_max = -std::numeric_limits<double>::max();

    pnc::Chart* chart_x_y = debug_info->add_charts();

    if (!lv_pose_his_.empty()) {
      pnc::Line* line_1 = chart_x_y->add_line();
      line_1->set_label(lead_vehicle_label);
      (*line_1->mutable_properties())["color"] = "r";
      for (const auto& pt : lv_pose_his_) {
        pnc::Point2D* point2d = line_1->add_point();
        point2d->set_x(pt.x);
        point2d->set_y(pt.y);

        x_min = std::fmin(x_min, pt.x);
        x_max = std::fmax(x_max, pt.x);
        y_min = std::fmin(y_min, pt.y);
        y_max =std::fmax(y_max, pt.y);
      }
    }

    if (!ego_pose_his_.empty()) {
      pnc::Line* line_2 = chart_x_y->add_line();
      line_2->set_label(ego_label);
      (*line_2->mutable_properties())["color"] = "k";
      for (const auto& pt : ego_pose_his_) {
        pnc::Point2D* point2d = line_2->add_point();
        point2d->set_x(pt.x);
        point2d->set_y(pt.y);

        x_min = std::fmin(x_min, pt.x);
        x_max = std::fmax(x_max, pt.x);
        y_min = std::fmin(y_min, pt.y);
        y_max =std::fmax(y_max, pt.y);
      }
    }

    chart_x_y->set_title("Lead vs. Follow Path");
    chart_x_y->mutable_options()->mutable_x()->set_min(x_min - 10.0);
    chart_x_y->mutable_options()->mutable_x()->set_max(x_max + 10.0);
    chart_x_y->mutable_options()->mutable_x()->set_label_string("x(m)");

    chart_x_y->mutable_options()->mutable_y()->set_min(y_min - 10.0);
    chart_x_y->mutable_options()->mutable_y()->set_max(y_max + 10.0);
    chart_x_y->mutable_options()->mutable_y()->set_label_string("y(m)");
  }
  
  // add speed
  if (!lv_speed_his_.empty() || !ego_speed_his_.empty()) {
    double v_min = std::numeric_limits<double>::max();
    double v_max = -std::numeric_limits<double>::max();
    double a_min = std::numeric_limits<double>::max();
    double a_max = -std::numeric_limits<double>::max();
    double t_min = -8.5;
    double t_max = 0.0;
    pnc::Chart* chart_v = debug_info->add_charts();
    pnc::Chart* chart_a = debug_info->add_charts();

    if (!lv_speed_his_.empty()) {
      pnc::Line* line_v_1 = chart_v->add_line();
      line_v_1->set_label(lead_vehicle_label);
      (*line_v_1->mutable_properties())["color"] = "r";

      pnc::Line* line_a_1 = chart_a->add_line();
      line_a_1->set_label(lead_vehicle_label);
      (*line_a_1->mutable_properties())["color"] = "r";

      for (const auto& pt : lv_speed_his_) {
        pnc::Point2D* point2d_v = line_v_1->add_point();
        pnc::Point2D* point2d_a = line_a_1->add_point();
        double t = pt.timestamp - planning_start_time_;
        if (t < t_min) {
          continue;;
        }
        point2d_v->set_x(t);
        point2d_v->set_y(pt.speed);

        point2d_a->set_x(t);
        point2d_a->set_y(pt.acc);

        a_min = std::fmin(a_min, pt.acc);
        a_max = std::fmax(a_max, pt.acc);

        v_min = std::fmin(v_min, pt.speed);
        v_max = std::fmax(v_max, pt.speed);
      }
    }

    if (!ego_speed_his_.empty()) {
      pnc::Line* line_v_2 = chart_v->add_line();
      line_v_2->set_label(ego_label);
      (*line_v_2->mutable_properties())["color"] = "k";

      pnc::Line* line_a_2 = chart_a->add_line();
      line_a_2->set_label(ego_label);
      (*line_a_2->mutable_properties())["color"] = "k";

      for (const auto& pt : ego_speed_his_) {
        pnc::Point2D* point2d_v = line_v_2->add_point();
        pnc::Point2D* point2d_a = line_a_2->add_point();
        double t = pt.timestamp - planning_start_time_;
        if (t < t_min) {
          continue;
        }
        point2d_v->set_x(t);
        point2d_v->set_y(pt.speed);

        point2d_a->set_x(t);
        point2d_a->set_y(pt.acc);

        a_min = std::fmin(a_min, pt.acc);
        a_max = std::fmax(a_max, pt.acc);

        v_min = std::fmin(v_min, pt.speed);
        v_max = std::fmax(v_max, pt.speed);
      }
    }    

    chart_v->set_title("Lead vs. Follow Speed");
    chart_v->mutable_options()->mutable_x()->set_min(t_min);
    chart_v->mutable_options()->mutable_x()->set_max(t_max);
    chart_v->mutable_options()->mutable_x()->set_label_string("t(s)");

    chart_v->mutable_options()->mutable_y()->set_min(v_min);
    chart_v->mutable_options()->mutable_y()->set_max(v_max);
    chart_v->mutable_options()->mutable_y()->set_label_string("v(m/s)");

    chart_a->set_title("Lead vs. Follow Acc");
    chart_a->mutable_options()->mutable_x()->set_min(t_min);
    chart_a->mutable_options()->mutable_x()->set_max(t_max);
    chart_a->mutable_options()->mutable_x()->set_label_string("t(s)");

    chart_a->mutable_options()->mutable_y()->set_min(a_min);
    chart_a->mutable_options()->mutable_y()->set_max(a_max);
    chart_a->mutable_options()->mutable_y()->set_label_string("acc(m/s2)");
  }  
}

double LeadVehicle::FilterV2vAcceleration(
    const pnc::Localization& v2v_localization) {
  constexpr double kWindow = 0.5;      // s
  constexpr double kMinSpan = 0.3;     // s
  constexpr double kHardBrake = -1.5;  // m/s^2
  const double raw = v2v_localization.linear_acceleration().x();
  const double t = v2v_localization.header().timestamp_sec();
  // 回放循环等时间倒退就重来
  if (!v2v_speed_history_.empty() && t < v2v_speed_history_.back().first) {
    v2v_speed_history_.clear();
  }
  if (v2v_localization.has_linear_velocity() &&
      (v2v_speed_history_.empty() || t > v2v_speed_history_.back().first)) {
    v2v_speed_history_.emplace_back(t, v2v_localization.linear_velocity().x());
  }
  while (!v2v_speed_history_.empty() &&
         t - v2v_speed_history_.front().first > kWindow) {
    v2v_speed_history_.pop_front();
  }
  if (v2v_speed_history_.size() < 3 ||
      v2v_speed_history_.back().first - v2v_speed_history_.front().first <
          kMinSpan) {
    return raw;
  }
  // 最小二乘斜率
  const double n = static_cast<double>(v2v_speed_history_.size());
  double mean_t = 0.0;
  double mean_v = 0.0;
  for (const auto& p : v2v_speed_history_) {
    mean_t += p.first / n;
    mean_v += p.second / n;
  }
  double num = 0.0;
  double den = 0.0;
  for (const auto& p : v2v_speed_history_) {
    num += (p.first - mean_t) * (p.second - mean_v);
    den += (p.first - mean_t) * (p.first - mean_t);
  }
  if (den < 1e-9) {
    return raw;
  }
  const double fitted = num / den;
  // 拟合有约 0.25 s 滞后，领航车急刹时不能等它
  const double acc = raw <= kHardBrake && raw < fitted ? raw : fitted;
  ADEBUG << "v2v acc raw: " << raw << ", fitted: " << fitted
         << ", used: " << acc;
  return acc;
}

bool LeadVehicle::EstimatePerceptionAcceleration(const double measure_time,
                                                 double* const acc) {
  // 感知速度有滞后和台阶（L4-43351 一帧掉 1.6 m/s），用位置拟合更稳
  double x = info_.position().x();
  double y = info_.position().y();
  double heading = info_.position().theta();
  pnc::TransformVehicleToLocalCoord(prediction_localize_.x(),
                                    prediction_localize_.y(),
                                    prediction_localize_.theta(), &x, &y,
                                    &heading);
  auto& samples = perception_pose_samples_;
  if (!samples.empty()) {
    const double dt = measure_time - samples.back()[0];
    const double move = std::hypot(x - samples.back()[1], y - samples.back()[2]);
    // 时间倒退、断档、换目标、换源（参考点变）、位置跳都重来
    if (dt < 0.0 || dt > kPerceptionAccWindow ||
        info_.perception_id() != perception_sample_id_ ||
        message_source_ != perception_sample_source_ ||
        move > kPerceptionAccJumpDist + std::fabs(speed_) * dt) {
      samples.clear();
    }
  }
  perception_sample_id_ = info_.perception_id();
  perception_sample_source_ = message_source_;
  // 同一条感知消息不重复加
  if (samples.empty() || measure_time > samples.back()[0]) {
    samples.push_back({measure_time, x, y});
  }
  while (measure_time - samples.front()[0] > kPerceptionAccWindow) {
    samples.pop_front();
  }
  const double span = samples.back()[0] - samples.front()[0];
  if (samples.size() < kPerceptionAccMinSamples ||
      span < kPerceptionAccMinSpan) {
    return false;
  }
  *acc = pnc::Clamp(FitAlongHeadingAcc(samples, heading),
                    FLAGS_longitudinal_acceleration_lower_bound,
                    FLAGS_longitudinal_acceleration_upper_bound);
  return true;
}

double LeadVehicle::FitAlongHeadingAcc(
    const std::deque<std::array<double, 3>>& samples, const double heading) {
  // 时间去均值后，二次基 q = t² - m2 - (m3/m2)·t 与 1、t 正交，
  // 二次项系数 = Σq·p / Σq²，加速度是它的 2 倍
  const double n = static_cast<double>(samples.size());
  double mean_t = 0.0;
  for (const auto& s : samples) {
    mean_t += s[0] / n;
  }
  double m2 = 0.0;
  double m3 = 0.0;
  for (const auto& s : samples) {
    const double dt = s[0] - mean_t;
    m2 += dt * dt / n;
    m3 += dt * dt * dt / n;
  }
  if (m2 < 1e-6) {
    return 0.0;
  }
  const double x0 = samples.back()[1];
  const double y0 = samples.back()[2];
  double qq = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  for (const auto& s : samples) {
    const double dt = s[0] - mean_t;
    const double q = dt * dt - m2 - m3 / m2 * dt;
    qq += q * q;
    qx += q * (s[1] - x0);
    qy += q * (s[2] - y0);
  }
  if (qq < 1e-9) {
    return 0.0;
  }
  const double ax = 2.0 * qx / qq;
  const double ay = 2.0 * qy / qq;
  return ax * std::cos(heading) + ay * std::sin(heading);
}

void LeadVehicle::CheckIsOnHighway() {
  constexpr double highway_speed_threshold_kph = 60.0;
  constexpr double highway_speed_hysteresis_buffer_kph = 5.0;
  double ego_speed = pnc::TruckStateProvider::speed();
  if (is_on_highway_ && ego_speed < (highway_speed_threshold_kph -
                                     highway_speed_hysteresis_buffer_kph) /
                                        3.6) {
    is_on_highway_ = false;
  }
  if (!is_on_highway_ && ego_speed > (highway_speed_threshold_kph +
                                      highway_speed_hysteresis_buffer_kph) /
                                         3.6) {
    is_on_highway_ = true;
  }
  ADEBUG << "LeadVehicle, is_on_highway_: " << is_on_highway_;
}

bool LeadVehicle::IsNeedUseHistoryData(
    const std::list<ReferenceLine>& reference_lines) {
  if (FLAGS_use_leader_history_data) {
    return true;
  }

  if (message_source_ == 2) {
    return true;
  }

  // if (!is_on_highway_) {
  //   return true;
  // }

  // double time_headway = CalculaterTimeHeadway();
  // if (time_headway > 0.0 && time_headway < 10.0 ) {
  //   return true;
  // }

  (void)reference_lines;
  // bool is_on_ramp = false;
  // for (const auto& reference_line : reference_lines) {
  //   auto lane_type = reference_line.lane_type();
  //   if (lane_type == pnc::LaneType::LAT_OFF_RAMP ||
  //       lane_type == pnc::LaneType::LAT_ON_RAMP ||
  //       lane_type == pnc::LaneType::LAT_CONNECT_RAMP) {
  //     is_on_ramp = true;
  //     break;
  //   }
  // }
  // if (is_on_ramp) {
  //   return true;
  // }
  return false;
}

double LeadVehicle::CalculaterTimeHeadway() {
  double time_headway = 0.0;
  double ego_speed = TruckStateProvider::speed();
  double distance = 0.0;
  if (!is_valided_ || ego_speed < pnc::kMathEpsilon) {
    return time_headway;
  }
  double leader_x = current_localize_.x();
  double leader_y = current_localize_.y();
  double leader_heading = pnc::NormalizeAngle(current_localize_.theta());
  pnc::TransformLocalToVehicleCoord(origin_.x(), origin_.y(), ego_heading_,
                                      &leader_x, &leader_y, &leader_heading);
  if (leader_x > 10.0 && std::fabs(leader_heading) < M_PI / 2.0) {
    auto tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();
    distance = std::hypot(leader_x, leader_y) - length_ / 2.0 - tractor_config.wheel_base() - tractor_config.front_overhang_length();
    time_headway = distance / ego_speed;
  }
  ADEBUG << "distance: " << distance << ", time_headway: " << time_headway;
  return time_headway;
}

} // namespace planning
} // namespace deepway
