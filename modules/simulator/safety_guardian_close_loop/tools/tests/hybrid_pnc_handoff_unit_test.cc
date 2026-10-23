/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "hybrid_pnc_handoff.h"

#include <future>
#include <iostream>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "common/interface/ros/safety_close_topic.h"

namespace {

using Handoff = deepway::simulator::HybridPncHandoff;
int failures = 0;

void Check(bool result, const std::string& message) {
  if (!result) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

template <typename T>
std::shared_ptr<T> Message(double stamp, uint64_t sequence = 100) {
  auto message = std::make_shared<T>();
  message->mutable_common_header()->set_timestamp_sec(stamp);
  message->mutable_common_header()->set_sequence_num(sequence);
  if constexpr (std::is_same<T, Handoff::Control>::value) {
    message->set_acceleration(0);
    message->set_steering(0);
  }
  return message;
}

std::shared_ptr<Handoff::Planning> Plan(double stamp) {
  auto message = Message<Handoff::Planning>(stamp);
  for (int i = 0; i < 2; ++i) {
    auto* point = message->add_trajectory_point();
    point->mutable_path_point()->set_x(i);
    point->mutable_path_point()->set_y(0);
    point->mutable_path_point()->set_theta(0);
    point->set_relative_time(i * 0.1);
    point->set_v(10);
  }
  return message;
}

std::shared_ptr<Handoff::ReferenceLines> References(
    double stamp, bool lead, uint64_t sequence = 100) {
  auto message = Message<Handoff::ReferenceLines>(stamp, sequence);
  auto* line = message->add_reference_lines();
  line->set_type(lead ? planning_msgs::msg::ReferenceLine::LEAD_VEHICLE
                      : planning_msgs::msg::ReferenceLine::LANE);
  for (int i = 0; i < 2; ++i) {
    auto* point = line->add_reference_points();
    point->set_x(i);
    point->set_y(0);
  }
  return message;
}

struct Fixture {
  std::vector<std::string> output;
  int switches = 0;
  Handoff handoff{
      [this](const auto& message) { Record("P", message); },
      [this](const auto& message) { Record("R", message); },
      [this](const auto& message) { Record("C", message); },
      [this]() { ++switches; }};

  template <typename T>
  void Record(const char* label, const std::shared_ptr<T>& message) {
    output.push_back(std::string(label) +
                     std::to_string(message->common_header().sequence_num()));
  }

  void Warm(double stamp, bool lead = true) {
    handoff.OnLive(Plan(stamp), stamp);
    handoff.OnLive(References(stamp, lead), stamp);
    handoff.OnLive(Message<Handoff::Control>(stamp), stamp);
  }
};

void TestWarmupIsolationAndHandoff() {
  Fixture f;
  f.handoff.OnReplay(References(10, true, 10));
  f.handoff.OnReplay(Message<Handoff::Planning>(10, 10));
  f.handoff.OnReplay(Message<Handoff::Control>(10, 10));
  f.Warm(10);
  Check(f.switches == 0 && f.output ==
        std::vector<std::string>({"R10", "P10", "C10"}),
        "warming live PNC must not replace any replay input");
  f.handoff.RequestHandoff(10);
  Check(f.switches == 1 && !f.handoff.ReplayActive() && f.output ==
        std::vector<std::string>({"R10", "P10", "C10", "R100", "P100", "C100"}),
        "reset must publish the complete ready live bundle immediately");
  Check(!f.handoff.OnReplay(References(10, true, 11)) &&
        !f.handoff.OnReplay(Message<Handoff::Planning>(10, 11)) &&
        !f.handoff.OnReplay(Message<Handoff::Control>(10, 11)),
        "late replay callbacks must be rejected for all three topics");
  f.handoff.RequestHandoff(10);
  Check(f.switches == 1, "repeated reset must not replay the initial bundle");
  f.handoff.OnLive(References(10.1, false, 101), 10.1);
  Check(f.output.back() == "R101" && f.switches == 1,
        "after handoff propagate real reference loss without stale fallback");
}

void TestEarlyResetAndLeadReadiness() {
  Fixture f;
  f.handoff.OnReplay(References(20, true, 10));
  f.handoff.RequestHandoff(20);
  f.Warm(20, false);
  Check(f.handoff.ReplayActive() &&
        f.handoff.WaitingReason(20) == "live lead reference not ready",
        "startup lane-only references must not replace a recorded lead line");
  Check(f.handoff.OnReplay(References(20.1, true, 11)),
        "early reset must continue forwarding transformed replay input");
  f.handoff.OnLive(References(20.1, true), 20.1);
  Check(f.switches == 1 && f.output ==
        std::vector<std::string>({"R10", "R11", "R100", "P100", "C100"}),
        "the missing lead input becoming ready must complete pending handoff");

  Fixture without_lead;
  without_lead.handoff.OnReplay(References(20, false, 10));
  without_lead.Warm(20, false);
  without_lead.handoff.RequestHandoff(20);
  Check(without_lead.switches == 1,
        "scenes with no recorded lead line must not wait for one forever");
}

void TestFreshnessAndValidity() {
  Fixture f;
  f.handoff.OnReplay(References(30, true, 10));
  f.Warm(30);
  f.handoff.RequestHandoff(30.4);
  Check(f.switches == 0 && f.handoff.ReplayActive(),
        "a stale warm-up bundle must not be accepted");
  f.Warm(30.4);
  Check(f.switches == 1, "fresh updates must unblock a pending handoff");

  Fixture skew;
  skew.handoff.OnReplay(References(40, true, 10));
  skew.handoff.OnLive(Plan(40), 40.25);
  skew.handoff.OnLive(References(40.25, true), 40.25);
  skew.handoff.OnLive(Message<Handoff::Control>(40.25), 40.25);
  skew.handoff.RequestHandoff(40.25);
  Check(skew.handoff.WaitingReason(40.25) == "live PNC timestamps not aligned",
        "individually fresh but mismatched PNC timestamps must wait");
  skew.handoff.OnLive(Plan(40.25), 40.25);
  Check(skew.switches == 1, "aligned planning must unblock handoff");

  Fixture invalid;
  invalid.handoff.OnReplay(References(50, true, 10));
  auto plan = Plan(50);
  plan->mutable_trajectory_point(0)->mutable_path_point()->set_x(
      std::numeric_limits<double>::quiet_NaN());
  invalid.handoff.OnLive(plan, 50);
  invalid.handoff.OnLive(References(50, true), 50);
  invalid.handoff.OnLive(Message<Handoff::Control>(50), 50);
  invalid.handoff.RequestHandoff(50);
  Check(invalid.switches == 0, "nonfinite trajectory must not pass readiness");
  auto reference = References(50, true);
  reference->mutable_reference_lines(0)->mutable_reference_points(0)->set_y(
      std::numeric_limits<double>::quiet_NaN());
  invalid.handoff.OnLive(reference, 50);
  invalid.handoff.OnLive(Plan(50), 50);
  Check(invalid.switches == 0, "lead line needs at least two finite points");
  auto control = Message<Handoff::Control>(50);
  control->set_steering(std::numeric_limits<double>::infinity());
  invalid.handoff.OnLive(control, 50);
  invalid.handoff.OnLive(References(50, true), 50);
  Check(invalid.switches == 0, "nonfinite control must not pass readiness");
  invalid.handoff.OnLive(Message<Handoff::Control>(50), 50);
  Check(invalid.switches == 1, "valid replacements must complete handoff");

  Fixture missing_fields;
  missing_fields.Warm(55);
  auto empty_control = Message<Handoff::Control>(55);
  empty_control->clear_acceleration();
  empty_control->clear_steering();
  missing_fields.handoff.OnLive(empty_control, 55);
  missing_fields.handoff.RequestHandoff(55);
  Check(missing_fields.switches == 0,
        "a timestamp-only control message must not complete handoff");
  auto failed_control = Message<Handoff::Control>(55);
  failed_control->set_error_code(1002);
  missing_fields.handoff.OnLive(failed_control, 55);
  Check(missing_fields.switches == 0,
        "a control compute error must not complete handoff");
  missing_fields.handoff.OnLive(Message<Handoff::Control>(55), 55);
  Check(missing_fields.switches == 1,
        "control recovery must complete the pending handoff");
}

void TestConcurrentReplayDuringCommit() {
  std::promise<void> publication_started;
  std::promise<void> allow_publication;
  auto release = allow_publication.get_future().share();
  std::vector<std::string> output;
  Handoff handoff(
      [&](const auto&) { output.push_back("live planning"); },
      [&](const auto& message) {
        if (message->common_header().sequence_num() == 100) {
          publication_started.set_value();
          release.wait();
          output.push_back("live references");
        } else {
          output.push_back("replay references");
        }
      },
      [&](const auto&) { output.push_back("live control"); }, []() {});
  handoff.OnReplay(References(60, true, 10));
  handoff.OnLive(Plan(60), 60);
  handoff.OnLive(References(60, true), 60);
  handoff.OnLive(Message<Handoff::Control>(60), 60);
  auto commit = std::async(std::launch::async, [&]() {
    handoff.RequestHandoff(60);
  });
  publication_started.get_future().wait();
  auto late_replay = std::async(std::launch::async, [&]() {
    return handoff.OnReplay(References(60, true, 11));
  });
  allow_publication.set_value();
  commit.get();
  Check(!late_replay.get() && output == std::vector<std::string>(
      {"replay references", "live references", "live planning", "live control"}),
      "a replay callback racing with commit must not overwrite live inputs");
}

void TestSimulationOnlyTopics() {
  const char* previous = std::getenv("SAFETY_CLOSE_MODE");
  const bool had_previous = previous != nullptr;
  const std::string saved = previous ? previous : "";
  unsetenv("SAFETY_CLOSE_MODE");
  Check(deepway::pnc::SafetyClosePncInputTopic("/pnc/planning") ==
        "/pnc/planning", "ordinary run must retain original subscription");
  setenv("SAFETY_CLOSE_MODE", "full", 1);
  Check(deepway::pnc::SafetyClosePncInputTopic("/pnc/ref_lines") ==
        "/pnc/ref_lines", "full mode must retain original subscription");
  setenv("SAFETY_CLOSE_MODE", "hybrid", 1);
  for (const auto* topic : {"/pnc/planning", "/pnc/ref_lines", "/pnc/control"}) {
    Check(deepway::pnc::SafetyClosePncInputTopic(topic) ==
          std::string("/safety_close/selected") + topic,
          "hybrid PNC input must use the selected source");
  }
  Check(deepway::pnc::SafetyClosePncInputTopic("/localization/output") ==
        "/localization/output", "sensor topic must retain its original path");
  if (had_previous) setenv("SAFETY_CLOSE_MODE", saved.c_str(), 1);
  else unsetenv("SAFETY_CLOSE_MODE");
}

}  // namespace

int main() {
  TestWarmupIsolationAndHandoff();
  TestEarlyResetAndLeadReadiness();
  TestFreshnessAndValidity();
  TestConcurrentReplayDuringCommit();
  TestSimulationOnlyTopics();
  if (failures != 0) return 1;
  std::cout << "hybrid_pnc_handoff_unit_test passed\n";
  return 0;
}
