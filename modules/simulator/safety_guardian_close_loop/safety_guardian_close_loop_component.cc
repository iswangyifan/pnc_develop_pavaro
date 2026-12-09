/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <map>
#include <mutex>
#include <sstream>
#include <string>

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "control_msgs/proto/Control.pb.h"
#include "glog/logging.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "pavaro/component/component.h"
#include "pavaro/executor/timer.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardianDebug.pb.h"

#include "control_arbitration.h"
#include "longitudinal_actuator.h"
#include "steering_actuator.h"
#include "switch_timing.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/interface/ros/safety_close_topic.h"

namespace deepway {
namespace simulator {
namespace {

constexpr char kReplayLocalization[] = "/safety_replay/localization/output";
constexpr char kReplayChassis[] =
    "/safety_replay/data_interface/chassis/chassis_info";
constexpr char kReplayVehicleBody[] =
    "/safety_replay/data_interface/chassis/vehicle_body";
constexpr char kClosedLocalization[] = "/localization/output";
constexpr char kClosedChassis[] = "/data_interface/chassis/chassis_info";
constexpr char kClosedVehicleBody[] = "/data_interface/chassis/vehicle_body";
constexpr char kSimChassis[] =
    "/safety_sim/data_interface/chassis/chassis_info";
constexpr char kSimVehicleBody[] =
    "/safety_sim/data_interface/chassis/vehicle_body";
constexpr char kReplayTrailer[] =
    "/safety_replay/perception/em/inner/lidar_trailer_detection";
constexpr char kClosedTrailer[] =
    "/perception/em/inner/lidar_trailer_detection";
constexpr char kSimTrailer[] =
    "/safety_sim/perception/em/inner/lidar_trailer_detection";
constexpr char kResetTopic[] = "/safety_close/dynamic_model/reset";
constexpr char kGuardianTopic[] = "/pnc/safety_guardian";
constexpr char kBaseControlTopic[] = "/pnc/control";
constexpr char kFinalControlTopic[] = "/safety_close/control_final";

bool EnvEnabled(const char* name, bool default_value = false) {
  const char* value = std::getenv(name);
  if (value == nullptr) {
    return default_value;
  }
  return std::string(value) == "1" || std::string(value) == "true" ||
         std::string(value) == "TRUE";
}

double EnvDouble(const char* name, double default_value) {
  const char* value = std::getenv(name);
  if (value == nullptr || value[0] == '\0') {
    return default_value;
  }
  char* end = nullptr;
  const double parsed = std::strtod(value, &end);
  return end != value ? parsed : default_value;
}

double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

bool IsValidGear(uint32_t gear) {
  return gear == chassis_msgs::msg::ChassisInfo::GEAR_D ||
         gear == chassis_msgs::msg::ChassisInfo::GEAR_R ||
         gear == chassis_msgs::msg::ChassisInfo::GEAR_P ||
         gear == chassis_msgs::msg::ChassisInfo::GEAR_N;
}

bool IsHnpControlActive(int32_t hnp_work_status) {
  return hnp_work_status == chassis_msgs::msg::VehicleBodyInfo::HNP_CONTROL ||
         hnp_work_status == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_1 ||
         hnp_work_status == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_2 ||
         hnp_work_status == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_3;
}

bool ShouldHoldHnp(int32_t status, bool enabled, bool preserve_failure) {
  return enabled && !IsHnpControlActive(status) &&
         !(preserve_failure && status == chassis_msgs::msg::VehicleBodyInfo::HNP_FAILURE);
}

// Optional (--hold-hnp / SAFETY_CLOSE_HOLD_HNP): after SG activates the
// dynamic model, keep hnp_work_status in CONTROL so planning/control/SG
// keep running. Default is passthrough: do not rewrite bag HNP.
void HoldClosedLoopHnpStatus(chassis_msgs::msg::VehicleBodyInfo* body,
                             bool enabled, bool preserve_failure) {
  if (body != nullptr && ShouldHoldHnp(body->hnp_work_status(), enabled, preserve_failure)) {
    body->set_hnp_work_status(chassis_msgs::msg::VehicleBodyInfo::HNP_CONTROL);
  }
}

bool WriteModelEvidence(const char* setting, double now, const char* state = "active") {
  const char* path = std::getenv(setting);
  if (path == nullptr || !*path) return false;
  const std::string temporary = std::string(path) + ".tmp";
  std::ofstream stream(temporary);
  stream << std::setprecision(17) << "{\"state\":\"" << state
         << "\",\"source\":\"model_applied\",\"timestamp_sec\":" << now
         << ",\"run_id\":\"" << SafetyCloseRunId() << "\"}\n";
  stream.close();
  if (stream && std::rename(temporary.c_str(), path) == 0) return true;
  AERROR << "Failed to save closed-loop model evidence: " << path;
  return false;
}

}  // namespace

struct GuardianCommand {
  bool emergency_brake_required = false;
  bool emergency_steering_required = false;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
  uint32_t risk_severity = 0;
};

GuardianCommand ExtractGuardianCommand(
    const safety_guardian_msgs::msg::SafetyGuardian& msg) {
  GuardianCommand command;
  if (msg.has_control()) {
    const auto& control = msg.control();
    command.emergency_brake_required = control.emergency_brake_required();
    command.emergency_steering_required = control.emergency_steering_required();
    command.decelerate_isvalid = control.decelerate_isvalid();
    command.steering_isvalid = control.steering_isvalid();
    command.decelerate = control.decelerate();
    command.steering = control.steering();
    command.steering_rate = control.steering_rate();
  }
  if (msg.has_debug() && msg.debug().has_risk_assessment() &&
      msg.debug().risk_assessment().has_primary_evidence()) {
    command.risk_severity =
        msg.debug().risk_assessment().primary_evidence().severity();
  }
  return command;
}

class SafetyClosedLoopSwitchComponent
    : public apollo::os::computing::Component<> {
 public:
  bool Init(const std::string&) {
    switch_on_warning_ = EnvEnabled("SAFETY_CLOSE_SWITCH_ON_WARNING");
    hold_hnp_ = EnvEnabled("SAFETY_CLOSE_HOLD_HNP");
    close_at_sec_ = EnvDouble("SAFETY_CLOSE_AT_SEC", -1.0);
    if (const char* path = std::getenv("SAFETY_CLOSE_ACTIVATION_FILE")) {
      activation_file_ = path;
    }
    trigger_debounce_sec_ =
        std::max(0.0, EnvDouble("SAFETY_CLOSE_TRIGGER_DEBOUNCE_SEC", 0.0));
    localization_pub_ = _node->CreatePublisher<localization_msgs::msg::LocalizeOutput>(
        kClosedLocalization);
    chassis_pub_ = _node->CreatePublisher<chassis_msgs::msg::ChassisInfo>(
        kClosedChassis);
    vehicle_body_pub_ =
        _node->CreatePublisher<chassis_msgs::msg::VehicleBodyInfo>(
            kClosedVehicleBody);
    trailer_pub_ =
        _node->CreatePublisher<perception_em_msgs::msg::TrailerDetection>(
            kClosedTrailer);
    reset_pub_ = _node->CreatePublisher<localization_msgs::msg::LocalizeOutput>(
        kResetTopic);

    replay_localization_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            kReplayLocalization, [this](const auto& msg) { OnReplayLoc(msg); });
    replay_chassis_sub_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
        kReplayChassis, [this](const auto& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!closed_loop_active_) {
            auto output = std::make_shared<chassis_msgs::msg::ChassisInfo>(*msg);
            chassis_pub_->Publish(output);
          }
        });
    replay_vehicle_body_sub_ =
        _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
            kReplayVehicleBody, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              if (!closed_loop_active_) {
                auto output =
                    std::make_shared<chassis_msgs::msg::VehicleBodyInfo>(*msg);
                vehicle_body_pub_->Publish(output);
              }
            });
    replay_trailer_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            kReplayTrailer, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              if (!closed_loop_active_) {
                auto output = std::make_shared<
                    perception_em_msgs::msg::TrailerDetection>(*msg);
                trailer_pub_->Publish(output);
              }
            });
    sim_localization_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            kModelLocalizationTopic, [this](const auto& msg) { OnSimLoc(msg); });
    sim_chassis_sub_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
        kSimChassis, [this](const auto& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (closed_loop_active_) {
            auto output = std::make_shared<chassis_msgs::msg::ChassisInfo>(*msg);
            chassis_pub_->Publish(output);
          }
        });
    sim_vehicle_body_sub_ =
        _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
            kSimVehicleBody, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              if (closed_loop_active_) {
                auto output =
                    std::make_shared<chassis_msgs::msg::VehicleBodyInfo>(*msg);
                HoldClosedLoopHnpStatus(output.get(), hold_hnp_, close_at_sec_ > 0.0);
                vehicle_body_pub_->Publish(output);
              }
            });
    sim_trailer_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            kSimTrailer, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              if (closed_loop_active_) {
                auto output = std::make_shared<
                    perception_em_msgs::msg::TrailerDetection>(*msg);
                trailer_pub_->Publish(output);
              }
            });
    guardian_sub_ = _node->CreateSubscriber<
        safety_guardian_msgs::msg::SafetyGuardian>(
        kGuardianTopic, [this](const auto& msg) { OnGuardian(msg); });
    AINFO << "Safety closed-loop switch initialized topic=" << kGuardianTopic
          << " hold_hnp=" << hold_hnp_
          << " trigger_debounce_sec=" << trigger_debounce_sec_;
    return true;
  }

 private:
  void OnReplayLoc(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_replay_localization_ = *msg;
    has_replay_localization_ = true;
    if (!closed_loop_active_) {
      auto output =
          std::make_shared<localization_msgs::msg::LocalizeOutput>(*msg);
      localization_pub_->Publish(output);
    }
    if (closed_loop_active_ || !HasUsableResetPose(*msg)) return;
    // Use bag UTC, not wall time or elapsed time since a seek/jump.
    const double replay_time = ReplayLocalizationTime(*msg);
    if (switch_pending_) {
      if (close_at_sec_ > 0.0 && replay_time - last_reset_request_sec_ >= 0.15) {
        RequestSwitchLocked(switch_reason_);
      }
    } else if (close_at_sec_ > 0.0 && replay_time >= close_at_sec_ &&
               replay_time <= close_at_sec_ + 0.3) {
      RequestSwitchLocked("scheduled");
    }
  }

  void OnSimLoc(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (switch_pending_) {
      closed_loop_active_ = true;
      switch_pending_ = false;
      WriteActivationLocked(msg->utc_time_sec());
      AWARN << "Safety closed loop activated after dynamic-model reset reason="
            << switch_reason_ << " timestamp_sec=" << std::fixed
            << std::setprecision(6) << msg->utc_time_sec();
    }
    if (closed_loop_active_) {
      auto output =
          std::make_shared<localization_msgs::msg::LocalizeOutput>(*msg);
      localization_pub_->Publish(output);
    }
  }

  void OnGuardian(
      const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg) {
    const GuardianCommand command = ExtractGuardianCommand(*msg);
    const bool brake = command.decelerate_isvalid;
    const bool steer = command.steering_isvalid;
    const bool warning =
        switch_on_warning_ &&
        command.risk_severity >=
            safety_guardian_msgs::msg::RISK_SEVERITY_WARNING;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!brake && !steer && !warning) {
      trigger_candidate_active_ = false;
      return;
    }
    if (closed_loop_active_ || switch_pending_ || !has_replay_localization_ ||
        (close_at_sec_ > 0.0 && !HasUsableResetPose(latest_replay_localization_))) {
      return;
    }
    const double now = pnc::Time::NowInSeconds();
    if (trigger_debounce_sec_ > 0.0) {
      if (!trigger_candidate_active_) {
        trigger_candidate_active_ = true;
        trigger_candidate_start_sec_ = now;
        AWARN << "Safety intervention candidate started; waiting debounce_sec="
              << trigger_debounce_sec_;
        return;
      }
      if (now - trigger_candidate_start_sec_ < trigger_debounce_sec_) {
        return;
      }
    }
    RequestSwitchLocked(warning && !brake && !steer ? "guardian_warning"
                                                  : "guardian_command");
  }

  // Caller holds mutex_; the same reset drives the hybrid PNC gateway.
  void RequestSwitchLocked(const std::string& reason) {
    switch_reason_ = reason;
    switch_pending_ = true;
    last_reset_request_sec_ = ReplayLocalizationTime(latest_replay_localization_);
    auto reset = std::make_shared<localization_msgs::msg::LocalizeOutput>(
        latest_replay_localization_);
    reset_pub_->Publish(reset);
    AWARN << "Safety intervention triggered dynamic-model reset reason=" << reason;
  }

  void WriteActivationLocked(double timestamp_sec) {
    if (activation_file_.empty()) return;
    const std::string temporary = activation_file_ + ".tmp";
    std::ofstream stream(temporary);
    stream << std::setprecision(17)
           << "{\"schema\":\"safety_close.activation.v1\",\"state\":\"active\","
           << "\"reason\":\"" << switch_reason_ << "\",\"timestamp_sec\":"
           << timestamp_sec << ",\"requested_timestamp_sec\":" << close_at_sec_
           << ",\"run_id\":\"" << SafetyCloseRunId() << "\""
           << ",\"requires_live_handoff\":"
           << ((close_at_sec_ > 0.0 && std::getenv("SAFETY_CLOSE_MODE") != nullptr &&
                std::string(std::getenv("SAFETY_CLOSE_MODE")) == "hybrid") ? "true" : "false")
           << "}\n";
    stream.close();
    if (!stream || std::rename(temporary.c_str(), activation_file_.c_str()) != 0) {
      AERROR << "Failed to save closed-loop activation: " << activation_file_;
    }
  }

  bool switch_on_warning_ = false;
  bool hold_hnp_ = false;
  bool closed_loop_active_ = false;
  bool switch_pending_ = false;
  bool has_replay_localization_ = false;
  bool trigger_candidate_active_ = false;
  double close_at_sec_ = -1.0;
  double last_reset_request_sec_ = 0.0;
  std::string activation_file_;
  std::string switch_reason_;
  double trigger_candidate_start_sec_ = 0.0;
  double trigger_debounce_sec_ = 0.0;
  std::mutex mutex_;
  localization_msgs::msg::LocalizeOutput latest_replay_localization_;
  std::shared_ptr<apollo::os::computing::Publisher<localization_msgs::msg::LocalizeOutput>> localization_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<chassis_msgs::msg::ChassisInfo>> chassis_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<chassis_msgs::msg::VehicleBodyInfo>> vehicle_body_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<perception_em_msgs::msg::TrailerDetection>> trailer_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<localization_msgs::msg::LocalizeOutput>> reset_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> replay_localization_sub_, sim_localization_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>> replay_chassis_sub_, sim_chassis_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>> replay_vehicle_body_sub_, sim_vehicle_body_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>> replay_trailer_sub_, sim_trailer_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<safety_guardian_msgs::msg::SafetyGuardian>> guardian_sub_;
};

class SafetyControlArbitratorComponent
    : public apollo::os::computing::Component<> {
 public:
  bool Init(const std::string&) {
    output_pub_ = _node->CreatePublisher<control_msgs::msg::Control>(
        kFinalControlTopic);
    guardian_sub_ = _node->CreateSubscriber<
        safety_guardian_msgs::msg::SafetyGuardian>(
        kGuardianTopic, [this](const auto& msg) { OnGuardian(msg); });
    control_sub_ = _node->CreateSubscriber<control_msgs::msg::Control>(
        deepway::pnc::SafetyClosePncInputTopic(kBaseControlTopic),
        [this](const auto& msg) { OnControl(msg); });
    return true;
  }

 private:
  void OnGuardian(
      const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    guardian_ = ExtractGuardianCommand(*msg);
    guardian_time_sec_ = pnc::Time::NowInSeconds();
    has_guardian_ = true;
    if (has_control_) {
      PublishOverriddenLocked(last_control_);
    } else if (guardian_.steering_isvalid || guardian_.decelerate_isvalid) {
      control_msgs::msg::Control stub;
      PublishOverriddenLocked(stub);
    }
  }

  void OnControl(const std::shared_ptr<control_msgs::msg::Control>& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_control_ = *msg;
    has_control_ = true;
    PublishOverriddenLocked(*msg);
  }

  void PublishOverriddenLocked(const control_msgs::msg::Control& base) {
    auto output = std::make_shared<control_msgs::msg::Control>(base);
    const double now = pnc::Time::NowInSeconds();
    const bool fresh = has_guardian_ && now - guardian_time_sec_ <= 0.3;
    const bool brake_overridden = fresh && guardian_.decelerate_isvalid &&
        ApplyStrongerLongitudinalBrake(base, guardian_.decelerate, output.get());
    const bool guardian_brake_selected = brake_overridden &&
        guardian_.decelerate <= output->decelerate();
    const bool steer_overridden = fresh && guardian_.steering_isvalid;
    if (steer_overridden) {
      output->set_steering(guardian_.steering);
      output->set_steering_rate(guardian_.steering_rate);
      output->set_steering_isvalid(true);
    }
    const bool guardian_selected = guardian_brake_selected || steer_overridden;
    if (guardian_selected) {
      output->mutable_common_header()->set_module_name(
          base.common_header().module_name() == kHybridLiveControlSource
              ? kHybridGuardianControlSource : kGuardianControlSource);
    }
    if (guardian_selected != last_guardian_selected_ ||
        now - last_log_time_sec_ >= 1.0) {
      AINFO << "Safety arbitrator source="
            << (guardian_selected ? "guardian" : "control")
            << " guardian_fresh=" << fresh
            << " brake_overridden=" << brake_overridden
            << " guardian_brake_selected=" << guardian_brake_selected
            << " steer_overridden=" << steer_overridden
            << " raw_brake=" << base.emergency_brake_flag()
            << " raw_acceleration=" << base.acceleration()
            << " raw_decelerate=" << base.decelerate()
            << " raw_steer=" << base.steering()
            << " guardian_decelerate=" << guardian_.decelerate
            << " guardian_steer=" << guardian_.steering
            << " final_brake=" << output->emergency_brake_flag()
            << " final_acceleration=" << output->acceleration()
            << " final_decelerate=" << output->decelerate()
            << " final_steer=" << output->steering();
      last_guardian_selected_ = guardian_selected;
      last_log_time_sec_ = now;
    }
    output_pub_->Publish(output);
  }

  std::mutex mutex_;
  bool has_guardian_ = false;
  bool has_control_ = false;
  double guardian_time_sec_ = 0.0;
  bool last_guardian_selected_ = false;
  double last_log_time_sec_ = -1.0;
  GuardianCommand guardian_;
  control_msgs::msg::Control last_control_;
  std::shared_ptr<apollo::os::computing::Publisher<control_msgs::msg::Control>> output_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::Control>> control_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<safety_guardian_msgs::msg::SafetyGuardian>> guardian_sub_;
};

class SafetyDynamicModelComponent
    : public apollo::os::computing::Component<> {
 public:
  bool Init(const std::string&) {
    hold_hnp_ = EnvEnabled("SAFETY_CLOSE_HOLD_HNP");
    scheduled_run_ = EnvEnabled("SAFETY_CLOSE_IGNORE_DRIVER_OVERRIDE");
    const double configured_tau = EnvDouble(
        "SAFETY_CLOSE_LONGITUDINAL_TAU_SEC", kDefaultLongitudinalTimeConstantSec);
    longitudinal_tau_sec_ = std::isfinite(configured_tau) && configured_tau >= 0.0
        ? configured_tau : kDefaultLongitudinalTimeConstantSec;
    const double configured_delay = EnvDouble(
        "SAFETY_CLOSE_LONGITUDINAL_DELAY_SEC", kDefaultLongitudinalDelaySec);
    longitudinal_delay_sec_ =
        std::isfinite(configured_delay) && configured_delay >= 0.0
            ? configured_delay
            : kDefaultLongitudinalDelaySec;
    // <= 0 applies the steering command immediately.
    const double configured_t95 =
        EnvDouble("SAFETY_CLOSE_STEERING_T95_SEC", kDefaultSteeringT95Sec);
    steering_t95_sec_ = std::isfinite(configured_t95)
        ? configured_t95 : kDefaultSteeringT95Sec;
    localization_pub_ = _node->CreatePublisher<localization_msgs::msg::LocalizeOutput>(kModelLocalizationTopic);
    chassis_pub_ = _node->CreatePublisher<chassis_msgs::msg::ChassisInfo>(kSimChassis);
    vehicle_body_pub_ = _node->CreatePublisher<chassis_msgs::msg::VehicleBodyInfo>(kSimVehicleBody);
    trailer_pub_ =
        _node->CreatePublisher<perception_em_msgs::msg::TrailerDetection>(
            kSimTrailer);
    replay_localization_sub_ =
        _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
            kReplayLocalization, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              replay_localization_template_ = *msg;
              has_replay_localization_template_ = true;
            });
    replay_chassis_sub_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
        kReplayChassis, [this](const auto& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          replay_chassis_template_ = *msg;
          has_replay_chassis_template_ = true;
        });
    replay_vehicle_body_sub_ =
        _node->CreateSubscriber<chassis_msgs::msg::VehicleBodyInfo>(
            kReplayVehicleBody, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              replay_vehicle_body_template_ = *msg;
              has_replay_vehicle_body_template_ = true;
            });
    replay_trailer_sub_ =
        _node->CreateSubscriber<perception_em_msgs::msg::TrailerDetection>(
            kReplayTrailer, [this](const auto& msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              replay_trailer_template_ = *msg;
              has_replay_trailer_template_ = true;
            });
    reset_sub_ = _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(kResetTopic, [this](const auto& msg) { Reset(msg); });
    control_sub_ = _node->CreateSubscriber<control_msgs::msg::Control>(kFinalControlTopic, [this](const auto& msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      control_acceleration_cmd_ = msg->acceleration();
      guardian_deceleration_cmd_ = msg->decelerate();
      guardian_brake_active_ =
          msg->emergency_brake_flag() && msg->decelerate_isvalid();
      if (msg->steering_isvalid()) {
        has_final_steering_cmd_ = true;
        final_steering_cmd_deg_ = msg->steering();
        steering_cmd_deg_ = final_steering_cmd_deg_;
      }
      steering_rate_degps_ = msg->steering_rate();
      if (IsValidGear(msg->gear_position())) {
        gear_command_ = msg->gear_position();
      } else if (++unknown_gear_command_count_ % 100 == 1) {
        AWARN << "Ignoring unknown control gear_position="
              << msg->gear_position() << "; retaining command gear="
              << gear_command_;
      }
      parking_brake_command_ = msg->parking_brake();
      standstill_brake_command_ = msg->standstill_brake();
      last_acceleration_command_ = msg->acceleration();
      last_deceleration_command_ = msg->decelerate();
      const auto& source = msg->common_header().module_name();
      live_control_ = source == kHybridLiveControlSource || source == kHybridGuardianControlSource;
      guardian_control_ = source == kGuardianControlSource || source == kHybridGuardianControlSource;
    });
    timer_ = apollo::os::computing::Timer::Instance()->AddTask(
        [this] { Step(); }, _node, std::chrono::milliseconds(10));
    AINFO << "Safety dynamic model initialized hold_hnp=" << hold_hnp_
          << " longitudinal_tau_sec=" << longitudinal_tau_sec_
          << " longitudinal_delay_sec=" << longitudinal_delay_sec_
          << " steering_t95_sec=" << steering_t95_sec_;
    return timer_ != nullptr;
  }

 private:
  void Reset(const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (initialized_ || time_rewound_ ||
        !(scheduled_run_ ? HasUsableResetPose(*msg) : msg->has_local_localize_result())) {
      return;
    }
    replay_localization_template_ = *msg;
    has_replay_localization_template_ = true;
    const auto& result = msg->local_localize_result();
    x_ = result.position().x();
    y_ = result.position().y();
    heading_ = result.euler_ypr().x();
    speed_ = std::fabs(result.velocity_in_vehicle().x());
    acceleration_ = result.linear_acceleration_in_vehicle().x();
    if (has_replay_chassis_template_) {
      speed_ = std::fabs(replay_chassis_template_.speed());
      acceleration_ = replay_chassis_template_.acceleration();
      control_acceleration_cmd_ = acceleration_;
      acceleration_cmd_ = acceleration_;
      // The steering actuator starts from the replayed actual wheel angle and
      // rate, then follows the closed-loop command with its response delay.
      steering_wheel_deg_ =
          replay_chassis_template_.steer_angle_actual() * 180.0 / M_PI;
      const double replay_rate_radps =
          replay_chassis_template_.steer_angle_speed();
      steering_rate_actual_degps_ = std::isfinite(replay_rate_radps)
          ? replay_rate_radps * 180.0 / M_PI : 0.0;
      if (IsValidGear(replay_chassis_template_.gearbox_actual())) {
        gear_state_ = static_cast<chassis_msgs::msg::ChassisInfo::GearType>(
            replay_chassis_template_.gearbox_actual());
        gear_command_ = replay_chassis_template_.gearbox_actual();
      }
    } else {
      if (has_final_steering_cmd_) {
        steering_wheel_deg_ = final_steering_cmd_deg_;
      }
      steering_rate_actual_degps_ = 0.0;
    }
    steering_cmd_deg_ =
        has_final_steering_cmd_ ? final_steering_cmd_deg_ : steering_wheel_deg_;
    steering_angle_speed_radps_ = steering_rate_actual_degps_ * M_PI / 180.0;
    UpdateGearStateLocked();
    trailer_heading_ = heading_;
    initialized_ = true;
    last_time_sec_ = pnc::Time::NowInSeconds();
    longitudinal_delay_buffer_.Reset(acceleration_, last_time_sec_);
    last_actuator_log_time_sec_ = -1.0;
    PublishLocked(last_time_sec_);
  }

  void Step() {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = pnc::Time::NowInSeconds();
    if (!initialized_) {
      if (scheduled_run_ && waiting_for_clock_after_zero_ && now > 0.0) {
        waiting_for_clock_after_zero_ = false;
        WriteModelEvidence("SAFETY_CLOSE_HANDOFF_FILE", now, "clock_rewound");
      }
      return;
    }
    const double dt = now - last_time_sec_;
    if (dt <= 0.0) {
      if (dt < -0.001) {
        // A replay loop/seek invalidates the integrated state.  A new reset
        // from the switch seeds the model from the corresponding replay pose.
        initialized_ = false;
        time_rewound_ = true;
        if (scheduled_run_) {
          // PlayEbag clears the simulation clock at EOF. Preserve the completed
          // handoff unless playback actually resumes after that zero.
          waiting_for_clock_after_zero_ = now == 0.0;
          if (!waiting_for_clock_after_zero_) {
            WriteModelEvidence("SAFETY_CLOSE_HANDOFF_FILE", now, "clock_rewound");
          }
        }
        AWARN << "Safety dynamic model time moved backwards; waiting for reset";
        return;
      }
      // PlayEbag may seek or loop to an earlier simulation timestamp.  Reset
      // the integration origin instead of waiting for time to catch up.
      last_time_sec_ = now;
      PublishLocked(now);
      return;
    }
    if (dt > 0.2) {
      last_time_sec_ = now;
      return;
    }
    UpdateGearStateLocked();
    UpdateAccelerationCommandLocked();
    constexpr double kStandstillBrakeLockSpeedMps = 0.3;
    // Control may request EPB (parking_brake == 1) as auxiliary braking while
    // moving; only lock the vehicle at low speed instead of zeroing speed in
    // one step.
    const bool locked =
        gear_state_ == chassis_msgs::msg::ChassisInfo::GEAR_P ||
        ((parking_brake_command_ == 1 || standstill_brake_command_) &&
         speed_ <= kStandstillBrakeLockSpeedMps);
    longitudinal_delay_buffer_.Push(now, acceleration_cmd_);
    const double delayed_acceleration_cmd =
        longitudinal_delay_buffer_.Sample(now, longitudinal_delay_sec_);
    const auto response = UpdateLongitudinalActuator(
        acceleration_, delayed_acceleration_cmd, dt, longitudinal_tau_sec_);
    acceleration_ = locked ? 0.0 : response.acceleration_mps2;
    speed_ = locked ? 0.0 : std::max(0.0, speed_ + response.delta_speed_mps);
    if (last_actuator_log_time_sec_ < 0.0 ||
        now - last_actuator_log_time_sec_ >= 0.02) {
      std::ostringstream trace;
      trace << "Safety actuator response t=" << std::fixed << std::setprecision(6)
            << now << " dt=" << dt << " tau=" << longitudinal_tau_sec_
            << " target_acceleration=" << response.target_acceleration_mps2
            << " actual_acceleration=" << acceleration_
            << " speed=" << speed_ << " locked=" << locked
            << " steer_cmd_deg=" << steering_cmd_deg_
            << " steer_actual_deg=" << steering_wheel_deg_;
      AINFO << trace.str();
      last_actuator_log_time_sec_ = now;
    }
    const auto steering = UpdateSteeringActuator(
        steering_wheel_deg_, steering_rate_actual_degps_, steering_cmd_deg_,
        dt, steering_t95_sec_);
    steering_wheel_deg_ = steering.angle_deg;
    steering_rate_actual_degps_ = steering.rate_degps;
    steering_angle_speed_radps_ = steering_rate_actual_degps_ * M_PI / 180.0;
    const double front_angle = steering_wheel_deg_ * M_PI / 180.0 / 20.0;
    const double yaw_rate = motion_sign_ * speed_ * std::tan(front_angle) / 5.2;
    heading_ = NormalizeAngle(heading_ + yaw_rate * dt);
    x_ += motion_sign_ * speed_ * std::cos(heading_) * dt;
    y_ += motion_sign_ * speed_ * std::sin(heading_) * dt;
    const double articulation = NormalizeAngle(heading_ - trailer_heading_);
    trailer_heading_ = NormalizeAngle(
        trailer_heading_ + motion_sign_ * speed_ * std::sin(articulation) / 8.0 * dt);
    last_time_sec_ = now;
    PublishLocked(now);
    if (live_control_ && !live_control_recorded_) {
      live_control_recorded_ = WriteModelEvidence("SAFETY_CLOSE_HANDOFF_FILE", now);
    }
    if (guardian_control_ && !guardian_control_recorded_) {
      guardian_control_recorded_ = WriteModelEvidence("SAFETY_CLOSE_GUARDIAN_APPLIED_FILE", now);
    }
  }

  void UpdateGearStateLocked() {
    if (IsValidGear(gear_command_)) {
      gear_state_ =
          static_cast<chassis_msgs::msg::ChassisInfo::GearType>(gear_command_);
    }
    motion_sign_ = gear_state_ == chassis_msgs::msg::ChassisInfo::GEAR_R ? -1.0 : 1.0;
  }

  void UpdateAccelerationCommandLocked() {
    int32_t hnp_work_status =
        has_replay_vehicle_body_template_
            ? replay_vehicle_body_template_.hnp_work_status()
            : chassis_msgs::msg::VehicleBodyInfo::HNP_OFF;
    if (ShouldHoldHnp(hnp_work_status, hold_hnp_, scheduled_run_)) {
      hnp_work_status = chassis_msgs::msg::VehicleBodyInfo::HNP_CONTROL;
    }
    const bool hnp_active = IsHnpControlActive(hnp_work_status);
    const char* source = "hnp_inactive_coast";
    if (!hnp_active) {
      acceleration_cmd_ = 0.0;
    } else if (guardian_brake_active_) {
      acceleration_cmd_ = guardian_deceleration_cmd_;
      source = "guardian_decelerate";
    } else {
      acceleration_cmd_ = control_acceleration_cmd_;
      source = "control_acceleration";
    }
    if (last_acceleration_source_ != source ||
        last_hnp_work_status_ != hnp_work_status) {
      AINFO << "Safety dynamic model acceleration source=" << source
            << " hnp_work_status=" << hnp_work_status
            << " control_acceleration=" << control_acceleration_cmd_
            << " guardian_decelerate=" << guardian_deceleration_cmd_
            << " acceleration_cmd=" << acceleration_cmd_;
      last_acceleration_source_ = source;
      last_hnp_work_status_ = hnp_work_status;
    }
  }

  void PublishLocked(double now) {
    auto loc = std::make_shared<localization_msgs::msg::LocalizeOutput>(
        has_replay_localization_template_ ? replay_localization_template_
                                          : localization_msgs::msg::LocalizeOutput());
    WarnMissingTemplateOnce(has_replay_localization_template_, "localization");
    loc->mutable_common_header()->set_sequence_num(++sequence_);
    loc->mutable_common_header()->set_timestamp_sec(now);
    loc->mutable_common_header()->set_module_name("safety_dynamic_model");
    loc->mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(now));
    loc->mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>((now - std::floor(now)) * 1.0e9));
    loc->set_sequence(sequence_);
    loc->set_sys_time_us(now * 1.0e6);
    loc->set_utc_time_sec(now);
    // Keep replay global health/map anchors so Planning can pass localization
    // readiness checks; the lightweight model only owns local kinematics below.
    loc->set_local_localize_state(localization_msgs::msg::LocalizeOutput::TRACKING_L);
    auto* result = loc->mutable_local_localize_result();
    result->set_sys_time_us(now * 1.0e6);
    result->mutable_position()->set_x(x_);
    result->mutable_position()->set_y(y_);
    result->mutable_euler_ypr()->set_x(heading_);
    result->mutable_rotation()->set_qz(std::sin(heading_ * 0.5));
    result->mutable_rotation()->set_qw(std::cos(heading_ * 0.5));
    result->mutable_velocity()->set_x(motion_sign_ * speed_ * std::cos(heading_));
    result->mutable_velocity()->set_y(motion_sign_ * speed_ * std::sin(heading_));
    result->mutable_velocity_in_vehicle()->set_x(motion_sign_ * speed_);
    result->mutable_linear_acceleration_in_vehicle()->set_x(acceleration_);
    result->mutable_angular_velocity_in_vehicle()->set_z(
        motion_sign_ * speed_ * std::tan(steering_wheel_deg_ * M_PI / 180.0 / 20.0) / 5.2);
    localization_pub_->Publish(loc);

    auto chassis = std::make_shared<chassis_msgs::msg::ChassisInfo>(
        has_replay_chassis_template_ ? replay_chassis_template_
                                     : chassis_msgs::msg::ChassisInfo());
    WarnMissingTemplateOnce(has_replay_chassis_template_, "chassis");
    chassis->mutable_common_header()->set_sequence_num(sequence_);
    chassis->mutable_common_header()->set_timestamp_sec(now);
    chassis->mutable_common_header()->set_module_name("safety_dynamic_model");
    chassis->mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(now));
    chassis->mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>((now - std::floor(now)) * 1.0e9));
    chassis->set_isvalid(true);
    chassis->set_speed(speed_);
    chassis->set_acceleration(acceleration_);
    chassis->set_steer_angle_actual(steering_wheel_deg_ * M_PI / 180.0);
    chassis->set_steer_angle_command(steering_cmd_deg_ * M_PI / 180.0);
    chassis->set_steer_angle_isvalid(true);
    chassis->set_steer_angle_speed(steering_angle_speed_radps_);
    chassis->set_steer_angle_speed_isvalid(true);
    chassis->set_gearbox_actual(gear_state_);
    chassis->set_gearbox_command(gear_command_);
    chassis->set_direction(speed_ < 0.05 ? chassis_msgs::msg::ChassisInfo::STANDSTILL :
                           (motion_sign_ < 0.0 ? chassis_msgs::msg::ChassisInfo::BACKWARD : chassis_msgs::msg::ChassisInfo::FORWARD));
    chassis->set_hmi_speed(speed_ * 3.6);
    const double wheel_speed_kph = speed_ * 3.6;
    chassis->set_front_left_speed(wheel_speed_kph); chassis->set_front_right_speed(wheel_speed_kph);
    chassis->set_rear_left_speed(wheel_speed_kph); chassis->set_rear_right_speed(wheel_speed_kph);
    chassis->set_front_left_valid(true); chassis->set_front_right_valid(true);
    chassis->set_rear_left_valid(true); chassis->set_rear_right_valid(true);
    chassis->set_motor_torque_vaild(false); chassis->set_motor_torque_actual(0.0);
    chassis->set_deceleration_command(last_deceleration_command_);
    chassis->set_deceleration_actual(acceleration_);
    if (scheduled_run_) {
      // Counterfactual driver-free run only: preserve fault bits, remove the
      // recorded driver's overrides rather than replaying the intervention.
      chassis->set_throttle_override(false);
      chassis->set_steer_override(false);
      chassis->set_ebs_override(false);
      chassis->set_epb_override(false);
      chassis->set_gearbox_override(false);
      chassis->set_pedal_actual(0.0);
      chassis->set_pedal_output(0.0);
    }
    chassis_pub_->Publish(chassis);

    auto body = std::make_shared<chassis_msgs::msg::VehicleBodyInfo>(
        has_replay_vehicle_body_template_ ? replay_vehicle_body_template_
                                          : chassis_msgs::msg::VehicleBodyInfo());
    WarnMissingTemplateOnce(has_replay_vehicle_body_template_, "vehicle_body");
    body->mutable_common_header()->set_sequence_num(sequence_);
    body->mutable_common_header()->set_timestamp_sec(now);
    body->mutable_header()->mutable_stamp()->set_sec(
        static_cast<int32_t>(now));
    body->mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>((now - std::floor(now)) * 1.0e9));
    if (!has_replay_vehicle_body_template_) body->set_is_trailer_jointed(true);
    if (scheduled_run_) body->set_manual_emergency_brake(false);
    HoldClosedLoopHnpStatus(body.get(), hold_hnp_, scheduled_run_);
    vehicle_body_pub_->Publish(body);

    auto trailer = std::make_shared<perception_em_msgs::msg::TrailerDetection>(
        has_replay_trailer_template_ ? replay_trailer_template_
                                     : perception_em_msgs::msg::TrailerDetection());
    WarnMissingTemplateOnce(has_replay_trailer_template_, "trailer_detection");
    trailer->mutable_common_header()->set_sequence_num(sequence_);
    trailer->mutable_common_header()->set_timestamp_sec(now);
    trailer->mutable_common_header()->set_module_name("safety_dynamic_model");
    trailer->mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(now));
    trailer->mutable_header()->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>((now - std::floor(now)) * 1.0e9));
    trailer->set_valid(true);
    trailer->set_angle(NormalizeAngle(trailer_heading_ - heading_));
    trailer->clear_localize_state();
    trailer->clear_head_pts();
    trailer->clear_body_pts();
    trailer_pub_->Publish(trailer);

    if (sequence_ % 100 == 0) {
      AINFO << "Safety dynamic model gear=" << gear_state_
                << " direction=" << chassis->direction()
                << " speed_mps=" << speed_
                << " signed_speed_mps=" << motion_sign_ * speed_
                << " steer_rad=" << chassis->steer_angle_actual()
                << " wheel_speed_kph=" << wheel_speed_kph
                << " hnp_work_status=" << body->hnp_work_status()
                << " trailer_angle_rad=" << trailer->angle();
    }
  }

  void WarnMissingTemplateOnce(bool has_template, const char* name) {
    if (has_template || missing_template_warning_[name]) return;
    missing_template_warning_[name] = true;
    AWARN << "Safety dynamic model has no replay " << name
                 << " template; publishing a sparse fallback";
  }

  std::mutex mutex_;
  bool initialized_ = false;
  bool hold_hnp_ = false;
  bool scheduled_run_ = false;
  bool time_rewound_ = false;
  bool waiting_for_clock_after_zero_ = false;
  bool live_control_ = false;
  bool guardian_control_ = false;
  bool live_control_recorded_ = false;
  bool guardian_control_recorded_ = false;
  uint64_t sequence_ = 0;
  double last_time_sec_ = 0.0;
  double longitudinal_tau_sec_ = kDefaultLongitudinalTimeConstantSec;
  double longitudinal_delay_sec_ = kDefaultLongitudinalDelaySec;
  LongitudinalCommandDelayBuffer longitudinal_delay_buffer_;
  double last_actuator_log_time_sec_ = -1.0;
  double x_ = 0.0, y_ = 0.0, heading_ = 0.0;
  double trailer_heading_ = 0.0, speed_ = 0.0, acceleration_ = 0.0;
  double acceleration_cmd_ = 0.0, steering_wheel_deg_ = 0.0;
  double control_acceleration_cmd_ = 0.0, guardian_deceleration_cmd_ = 0.0;
  double steering_rate_degps_ = 0.0, last_acceleration_command_ = 0.0;
  double steering_angle_speed_radps_ = 0.0;
  // Steering actuator: steering_wheel_deg_ is the delayed actual angle.
  double steering_cmd_deg_ = 0.0, steering_rate_actual_degps_ = 0.0;
  double steering_t95_sec_ = kDefaultSteeringT95Sec;
  bool guardian_brake_active_ = false;
  bool has_final_steering_cmd_ = false;
  double final_steering_cmd_deg_ = 0.0;
  double last_deceleration_command_ = 0.0, motion_sign_ = 1.0;
  int32_t last_hnp_work_status_ = -1;
  std::string last_acceleration_source_;
  uint32_t gear_command_ = chassis_msgs::msg::ChassisInfo::GEAR_D;
  uint64_t unknown_gear_command_count_ = 0;
  uint32_t parking_brake_command_ = 2;
  bool standstill_brake_command_ = false;
  chassis_msgs::msg::ChassisInfo::GearType gear_state_ =
      chassis_msgs::msg::ChassisInfo::GEAR_D;
  bool has_replay_localization_template_ = false;
  bool has_replay_chassis_template_ = false;
  bool has_replay_vehicle_body_template_ = false;
  bool has_replay_trailer_template_ = false;
  std::map<std::string, bool> missing_template_warning_;
  localization_msgs::msg::LocalizeOutput replay_localization_template_;
  chassis_msgs::msg::ChassisInfo replay_chassis_template_;
  chassis_msgs::msg::VehicleBodyInfo replay_vehicle_body_template_;
  perception_em_msgs::msg::TrailerDetection replay_trailer_template_;
  std::shared_ptr<apollo::os::computing::TaskBase> timer_;
  std::shared_ptr<apollo::os::computing::Publisher<localization_msgs::msg::LocalizeOutput>> localization_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<chassis_msgs::msg::ChassisInfo>> chassis_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<chassis_msgs::msg::VehicleBodyInfo>> vehicle_body_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<perception_em_msgs::msg::TrailerDetection>> trailer_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> reset_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> replay_localization_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>> replay_chassis_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>> replay_vehicle_body_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>> replay_trailer_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::Control>> control_sub_;
};

APOLLO_REGISTER_COMPONENT(SafetyClosedLoopSwitchComponent)
APOLLO_REGISTER_COMPONENT(SafetyControlArbitratorComponent)
APOLLO_REGISTER_COMPONENT(SafetyDynamicModelComponent)

}  // namespace simulator
}  // namespace deepway
