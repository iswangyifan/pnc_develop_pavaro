/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/stage_pipeline.h"

#include <chrono>
#include <sstream>
#include <utility>

namespace deepway {
namespace safety_guardian {
namespace {

std::string TraceRiskName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

TaskTraceDebug SnapshotTaskTrace(const std::string& stage_name,
                                 const std::string& task_name,
                                 const Frame& frame,
                                 const GuardianOutput& output) {
  TaskTraceDebug trace;
  trace.name = stage_name + "/" + task_name;
  trace.evidence_count_before = frame.safety_codriver_model().risk_ledger.evidences().size();
  trace.selected_trajectory_count_before =
      output.selected_trajectory_id == 0 ? 0 : 1;
  trace.risk_before = TraceRiskName(output.risk_severity);
  trace.brake_before = output.emergency_brake_required;
  trace.steer_before = output.emergency_steering_required;
  return trace;
}

void FinishTaskTrace(const Frame& frame, const GuardianOutput& output,
                     bool success, double duration_ms, TaskTraceDebug* trace) {
  if (trace == nullptr) {
    return;
  }
  trace->success = success;
  trace->duration_ms = duration_ms;
  trace->evidence_count_after = frame.safety_codriver_model().risk_ledger.evidences().size();
  trace->selected_trajectory_count_after =
      output.selected_trajectory_id == 0 ? 0 : 1;
  trace->risk_after = TraceRiskName(output.risk_severity);
  trace->brake_after = output.emergency_brake_required;
  trace->steer_after = output.emergency_steering_required;

  std::ostringstream summary;
  if (trace->evidence_count_after != trace->evidence_count_before) {
    summary << "evidence " << trace->evidence_count_before << "->"
            << trace->evidence_count_after;
  }
  if (trace->selected_trajectory_count_after !=
      trace->selected_trajectory_count_before) {
    if (summary.tellp() > 0) {
      summary << ", ";
    }
    summary << "trajectories " << trace->selected_trajectory_count_before
            << "->" << trace->selected_trajectory_count_after;
  }
  if (trace->risk_after != trace->risk_before) {
    if (summary.tellp() > 0) {
      summary << ", ";
    }
    summary << "risk " << trace->risk_before << "->" << trace->risk_after;
  }
  if (trace->brake_after != trace->brake_before) {
    if (summary.tellp() > 0) {
      summary << ", ";
    }
    summary << "brake " << (trace->brake_before ? "on" : "off") << "->"
            << (trace->brake_after ? "on" : "off");
  }
  if (trace->steer_after != trace->steer_before) {
    if (summary.tellp() > 0) {
      summary << ", ";
    }
    summary << "steer " << (trace->steer_before ? "on" : "off") << "->"
            << (trace->steer_after ? "on" : "off");
  }
  trace->summary = summary.str();
}

}  // namespace

void StagePipeline::AddStep(const std::shared_ptr<Task>& task) {
  children_.emplace_back(task);
}

bool StagePipeline::Init() {
  for (const auto& child : children_) {
    if (child == nullptr || !child->Init()) {
      return false;
    }
  }
  return true;
}

void StagePipeline::Reset() {
  for (const auto& child : children_) {
    if (child != nullptr) {
      child->Reset();
    }
  }
}

bool StagePipeline::Run(const std::string& stage_name, Frame* frame,
                        GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  for (const auto& child : children_) {
    if (child == nullptr) {
      return false;
    }
    auto trace = SnapshotTaskTrace(stage_name, child->name(), *frame, *output);
    const auto begin = std::chrono::steady_clock::now();
    const bool success = child->Execute(frame, output);
    const auto end = std::chrono::steady_clock::now();
    const double duration_ms =
        std::chrono::duration<double, std::milli>(end - begin).count();
    FinishTaskTrace(*frame, *output, success, duration_ms, &trace);
    frame->mutable_task_trace_debug()->emplace_back(std::move(trace));
    if (!success) {
      return false;
    }
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
