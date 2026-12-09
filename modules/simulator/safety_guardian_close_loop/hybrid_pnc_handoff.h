/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_HYBRID_PNC_HANDOFF_H_
#define MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_HYBRID_PNC_HANDOFF_H_

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "control_msgs/proto/Control.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "switch_timing.h"

namespace deepway {
namespace simulator {

// Only this gateway publishes the hybrid inputs consumed by Guardian and the
// simulator's control arbitrator. Live planning/control keep their usual topics.
class HybridPncHandoff {
 public:
  using Planning = planning_msgs::msg::Planning;
  using ReferenceLines = planning_msgs::msg::ReferenceLines;
  using Control = control_msgs::msg::Control;
  template <typename T>
  using Publish = std::function<void(const std::shared_ptr<T>&)>;

  HybridPncHandoff(Publish<Planning> planning,
                   Publish<ReferenceLines> reference_lines,
                   Publish<Control> control,
                   std::function<void()> on_switched)
      : publish_planning_(std::move(planning)),
        publish_reference_lines_(std::move(reference_lines)),
        publish_control_(std::move(control)),
        on_switched_(std::move(on_switched)) {}

  bool OnReplay(const std::shared_ptr<Planning>& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_active_) return false;
    publish_planning_(message);
    return true;
  }

  bool OnReplay(const std::shared_ptr<ReferenceLines>& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!live_active_) {
      if (!handoff_requested_) require_lead_ = HasReference(*message, true);
      publish_reference_lines_(message);
      return true;
    }
    return false;
  }

  bool OnReplay(const std::shared_ptr<Control>& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_active_) return false;
    publish_control_(message);
    return true;
  }

  void OnLive(const std::shared_ptr<Planning>& message, double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_active_) {
      publish_planning_(message);
      return;
    }
    planning_ = message;
    planning_valid_ = message->trajectory_point_size() >= 2;
    for (const auto& point : message->trajectory_point()) {
      planning_valid_ = planning_valid_ && point.has_path_point() &&
          std::isfinite(point.path_point().x()) &&
          std::isfinite(point.path_point().y()) &&
          std::isfinite(point.path_point().theta()) &&
          std::isfinite(point.relative_time()) && std::isfinite(point.v());
    }
    TrySwitch(now);
  }

  void OnLive(const std::shared_ptr<ReferenceLines>& message, double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_active_) {
      publish_reference_lines_(message);
      return;
    }
    reference_lines_ = message;
    reference_valid_ = HasReference(*message, false);
    lead_valid_ = HasReference(*message, true);
    TrySwitch(now);
  }

  void OnLive(const std::shared_ptr<Control>& message, double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_active_) {
      PublishLiveControl(message);
      return;
    }
    control_ = message;
    control_valid_ = message->has_acceleration() && message->has_steering() &&
        message->error_code() == 0 && std::isfinite(message->acceleration()) &&
        std::isfinite(message->decelerate()) &&
        std::isfinite(message->steering()) &&
        std::isfinite(message->steering_rate());
    TrySwitch(now);
  }

  // A reset may precede warm-up completion. Keep forwarding transformed replay
  // data until all live inputs are ready; never delay Guardian intervention.
  void RequestHandoff(double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    handoff_requested_ = true;
    TrySwitch(now);
  }

  std::string WaitingReason(double now) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return WaitingReasonLocked(now);
  }

  bool ReplayActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !live_active_;
  }

 private:
  static bool HasReference(const ReferenceLines& message, bool lead_only) {
    for (const auto& line : message.reference_lines()) {
      if (lead_only &&
          line.type() != planning_msgs::msg::ReferenceLine::LEAD_VEHICLE) {
        continue;
      }
      int valid_count = 0;
      for (const auto& point : line.reference_points()) {
        if (std::isfinite(point.x()) && std::isfinite(point.y())) {
          if (++valid_count >= 2) return true;
        }
      }
    }
    return false;
  }

  static bool Fresh(double stamp, double now) {
    return std::isfinite(now) && std::isfinite(stamp) && stamp > 0.0 &&
        now - stamp <= 0.3 && stamp - now <= 0.1;
  }

  std::string WaitingReasonLocked(double now) const {
    if (live_active_) return "";
    if (!planning_ || !planning_valid_ ||
        !Fresh(planning_->common_header().timestamp_sec(), now)) {
      return "live planning not ready";
    }
    if (!reference_lines_ || !reference_valid_ ||
        !Fresh(reference_lines_->common_header().timestamp_sec(), now)) {
      return "live reference lines not ready";
    }
    if (require_lead_ && !lead_valid_) return "live lead reference not ready";
    if (!control_ || !control_valid_ ||
        !Fresh(control_->common_header().timestamp_sec(), now)) {
      return "live control not ready";
    }
    const double planning_stamp = planning_->common_header().timestamp_sec();
    const double reference_stamp =
        reference_lines_->common_header().timestamp_sec();
    const double control_stamp = control_->common_header().timestamp_sec();
    if (std::max({planning_stamp, reference_stamp, control_stamp}) -
        std::min({planning_stamp, reference_stamp, control_stamp}) > 0.2) {
      return "live PNC timestamps not aligned";
    }
    return "";
  }

  void TrySwitch(double now) {
    if (live_active_ || !handoff_requested_ ||
        !WaitingReasonLocked(now).empty()) {
      return;
    }
    // Serialize replay publication and this initial live bundle, so a replay
    // callback already transforming its message cannot publish after handoff.
    live_active_ = true;
    publish_reference_lines_(reference_lines_);
    publish_planning_(planning_);
    PublishLiveControl(control_);
    if (on_switched_) on_switched_();
    planning_.reset();
    reference_lines_.reset();
    control_.reset();
  }

  void PublishLiveControl(const std::shared_ptr<Control>& message) {
    auto tagged = std::make_shared<Control>(*message);
    tagged->mutable_common_header()->set_module_name(kHybridLiveControlSource);
    publish_control_(tagged);
  }

  mutable std::mutex mutex_;
  bool handoff_requested_ = false;
  bool live_active_ = false;
  bool require_lead_ = false;
  bool planning_valid_ = false;
  bool reference_valid_ = false;
  bool lead_valid_ = false;
  bool control_valid_ = false;
  std::shared_ptr<Planning> planning_;
  std::shared_ptr<ReferenceLines> reference_lines_;
  std::shared_ptr<Control> control_;
  Publish<Planning> publish_planning_;
  Publish<ReferenceLines> publish_reference_lines_;
  Publish<Control> publish_control_;
  std::function<void()> on_switched_;
};

}  // namespace simulator
}  // namespace deepway

#endif  // MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_HYBRID_PNC_HANDOFF_H_
