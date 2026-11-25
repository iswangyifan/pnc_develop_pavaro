/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning.h"

#include <cmath>
#include <iostream>
#include <queue>

#include "common/file/file.h"
#include "common/logger.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common//trajectory_stitcher/trajectory_stitcher.h"
#include "common/interface/ros/slave_topic.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/trajectory/publishable_trajectory.h"
#include "tasks/task_factory.h"
#include "scenarios/scenario_factory.h"
#include "pnc_map/data_pool.h"
#include "common/alarm/alarm.h"
#include "common/alarm/alarm_reporter.h"
#include "common/util/coordinate.h"
#include "patterns/pattern_fsm.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "platoon/platoon_instruction.h"
#include "common/gflags/global_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "pavaro/time/time.h"

namespace deepway {
namespace planning {

using TrajectoryPoint = pnc::TrajectoryPoint;

bool Planning::Init(const std::string& proto_config_file_path) {
  Init();
  pnc::File::GetProtoConfig<PlanningConfig>(proto_config_file_path, &config_);
  AINFO << "planning config: ";
  AINFO << config_.DebugString();
  TaskFactory::Init(config_, internal_);
  if (config_.has_truck_state_config()) {
    pnc::TruckStateProvider::Init(config_.truck_state_config());
  } else {
    AERROR << "Loss Truck State Config.";
    return false;
  }
  ScenarioFactory::Init();
  pattern_manager_.Init(internal_);
  reference_line_provider_ptr_->Start();
  
  LeadVehicle::Instance()->Init(internal_);
  PatternFsm::Instance()->Init(internal_);
  return true;
}

void Planning::Init() {
  internal_ = std::make_shared<PlanningInternal>();
  frame_ = std::make_unique<Frame>();
  reference_line_provider_ptr_ = std::make_unique<ReferenceLineProvider>();
  internal_->Init();
}

Planning::~Planning() {
  if (reference_line_provider_ptr_) {
    reference_line_provider_ptr_->Stop();
  }
  AERROR << "call planning::~planning";
}

bool Planning::Process(const LocalView& local_view,
                       ADCTrajectory* const ptr_trajectory_pb) {
  auto t0 = apollo::os::computing::time::NowRealMs();
  Alarm::Instance()->clear();
  internal_->clear_debug_info();
  frame_.reset(new Frame());
  if (frame_ == nullptr) {
    AERROR << "Frame ptr is nullptr.";
    GenerateFallbackTrajectory(ptr_trajectory_pb);
    FillBrakePrefill(ptr_trajectory_pb);
    return false;
  }
  auto t1 = apollo::os::computing::time::NowRealMs();
  local_view_ = local_view;

  const double start_timestamp = pnc::Time::NowInSeconds();
  if (!CheckInput()) {
    AERROR << "LocalView Input Check Failed.";
    GenerateFallbackTrajectory(ptr_trajectory_pb);
    FillBrakePrefill(ptr_trajectory_pb);
    AlarmReporter::Instance()->ReportResolved(
        Alarm::Instance()->error_codes());
    return false;
  }

  // Ego HMI towing decides whether a trailer is attached (L4-46255)
  if (local_view_.lead_vehicles != nullptr &&
      local_view_.lead_vehicles->has_vehicle_config() &&
      local_view_.lead_vehicles->vehicle_config().has_towing()) {
    pnc::TruckStateProvider::SetHmiTowing(
        local_view_.lead_vehicles->vehicle_config().towing());
  }
  bool status = pnc::TruckStateProvider::Update(
      *(local_view_.localization), *(local_view_.chassis_info),
      *(local_view_.trailer_detection));
  auto t2 = apollo::os::computing::time::NowRealMs(); 
  if (local_view_.control_command) {
    pnc::TruckStateProvider::UpdateVehicleMass(local_view_.control_command->vehicle_mass());
  }

  if (!status) {
    AERROR << "Truck State Provider Update Failed.";
    GenerateFallbackTrajectory(ptr_trajectory_pb);
    FillBrakePrefill(ptr_trajectory_pb);
    AlarmReporter::Instance()->ReportResolved(Alarm::Instance()->error_codes());
    return false;
  }

  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  pnc::LocalizePose localize_pose = pnc::TruckStateProvider::localize_pose();
  auto t3= apollo::os::computing::time::NowRealMs();
  ADEBUG << "truck localization: " << localize_pose.x << " " << localize_pose.y
         << " " << localize_pose.heading;
  if (!FLAGS_use_utm_coordinate) {
    TransformLastPublishedTrajectory(last_localize_pose_, localize_pose,
                                     internal_->mutable_publishable_trajectory());
  }

  if (FLAGS_use_utm_coordinate && frame_->GetLastGobalLocalizationState() !=
      local_view_.localization->global_state()) {
    TransformLastTrajForLocalStateChange(
        last_localize_pose_, localize_pose,
        internal_->mutable_publishable_trajectory());
  }
  auto t4 = apollo::os::computing::time::NowRealMs();
  last_localize_pose_ = localize_pose;

  const double planning_cycle_time =
      1.0 / static_cast<double>(FLAGS_planning_loop_rate);
  bool is_replan = false;
  std::string replan_reason = "";
  std::vector<pnc::TrajectoryPoint> stitching_trajectory =
      TrajectoryStitcher::ComputeStitchingTrajectory(
          truck_state, local_view_.HNP_status.get(),
          local_view_.safety_output.get(),
          local_view_.safety_guardian_request,
          internal_->planning_status().lane_break_decider_status(),
          local_view_.localization->global_state(),
          frame_->GetLastHNPStatus(),
          start_timestamp,
          local_view_.master_control_time, planning_cycle_time,
          internal_->mutable_publishable_trajectory(),
          &is_replan, &replan_reason);

  // To enter platoon mode at any time, it is necessary to compute at all times.
  AINFO << "platoon_state->vehicle_pos: "
        << local_view_.platoon_state->vehicle_pos();
  if (!IsHNPStatuReady()) {
    LeadVehicle::Instance()->reset();
  }
  if (local_view_.platoon_state->vehicle_pos() != 0) {
    LeadVehicle::Instance()->UpdateInfo(start_timestamp,
                                        *local_view_.lead_vehicles,
                                        *local_view_.platoon_state,
                                        *local_view_.v2v_localization);
  } else {
    LeadVehicle::Instance()->reset();
  }
  auto t5 = apollo::os::computing::time::NowRealMs();
  PlatoonInstruction::Instance()->Update(*local_view_.platoon_state,
                                         *local_view_.lead_vehicles, internal_);
  // Pattern Fsm and Platton Fsm
  PatternFsm::Instance()->Update(*local_view_.platoon_state,
                                 *local_view_.lead_vehicles);

  //TODO(mpt): reference line and scenario are irrelevant
  // reference line and route are relevant
  std::list<ReferenceLine> reference_lines;
  status = reference_line_provider_ptr_->CreateReferenceLines(
      local_view_.routing, local_view_.em_lanes, &reference_lines);
  if (!status) {
    AERROR << "Create Reference Lines Failed.";
    GenerateFallbackTrajectory(ptr_trajectory_pb);
    FillBrakePrefill(ptr_trajectory_pb);
    AlarmReporter::Instance()->ReportResolved(Alarm::Instance()->error_codes());
    return false;
  }
  // debug
  // DrawEmLanes();

  frame_->Init(start_timestamp, truck_state,
               reference_lines, local_view_, internal_, is_replan, &stitching_trajectory);
  PlatoonInstruction::Instance()->UpdateHornRequest(
      frame_.get(), internal_->planning_status());

  // if (frame_->nearest_stop_line_distance() < 40.0) {
  //   PlatoonInstruction::Instance()->modify_safe_following_distance(6.0);
  // }
  auto t6 = apollo::os::computing::time::NowRealMs();
  status = Plan(start_timestamp, stitching_trajectory, ptr_trajectory_pb);

  if (status) {
    // update stitcher info just when plan successfully, before update msg stitcher info
    CalStitherInfo(stitching_trajectory);
    CalFollowVehicleID();

    FillPlanningPb(is_replan, replan_reason, ptr_trajectory_pb);
    FillCandidateTrajectory(start_timestamp, ptr_trajectory_pb);
    HoldStillWhenEpbApply(ptr_trajectory_pb);
    internal_->mutable_last_planning_status()->CopyFrom(
        internal_->planning_status());
    internal_->set_fallback_counter(0);
  } else {
    GenerateFallbackTrajectory(ptr_trajectory_pb);
  }
  HoldSteerWhenStopped(ptr_trajectory_pb);
  FillBrakePrefill(ptr_trajectory_pb);
  // 本帧错误码收齐后再判断恢复，每个出口都要调
  AlarmReporter::Instance()->ReportResolved(Alarm::Instance()->error_codes());
  auto t7 = apollo::os::computing::time::NowRealMs();
  AERROR << "LOG ERROR: " << Alarm::Instance()->GetErrorString();
  if (t7 - t0 > 100) {
    AERROR << "pnc process time stamp: " << t1-t0 << ", " << t2-t1 << ", " << t3-t2
      << ", " << t4-t3 << ", " << t5-t4 << ", " << t6-t5 << ", " << t7-t6;
  }
  return true;
}

bool Planning::IsHNPStatuReady() {
  if (!local_view_.HNP_status->has_status()) {
    return false;
  }
  if (local_view_.HNP_status->status() == pnc::HNPStatus::HNP_OFF ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_REJECT ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_READY ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_FAILURE) {
    return false;
  } 
  return true;
}

bool Planning::CheckInput() {
  bool is_input_ok = true;

  if (!local_view_.localization->has_header()) {
    AERROR << "Input localization is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kLocalizationLost);
    is_input_ok = false;
  }

  if (!local_view_.chassis_info->brake_info().has_header()) {
    AERROR << "Input brake_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kBrakeInfoLost);
    is_input_ok = false;
  } 
  
  if (!local_view_.chassis_info->gear_info().has_header()) {
    AERROR << "Input gear_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kGearInfoLost);
    is_input_ok = false;
  } 
  
  if (!local_view_.chassis_info->steer_info().has_header()) {
    AERROR << "Input steer_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kSteerInfoLost);
    is_input_ok = false;
  }

  if (!local_view_.chassis_info->throttle_info().has_header()) {
    AERROR << "Input throttle_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kThrottleInfoLost);
    is_input_ok = false;
  }
  
  if (!local_view_.chassis_info->vehicle_speed_info().has_header()) {
    AERROR << "Input vehicle_speed_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kVehicleSpeedInfoLost);
    is_input_ok = false;
  }
  
  if (!local_view_.chassis_info->vehicle_body_info().has_header()) {
    AERROR << "Input vehicle_body_info is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kVehicleBodyInfoLost);
    is_input_ok = false;
  }

  if (!local_view_.em_lanes->has_header()) {
    AERROR << "Input em_lanes is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kEmLanesLost);
    // is_input_ok = false;
  }

  if (!local_view_.prediction_obstacles->has_header()) {
    AERROR << "Input prediction_obstacles is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kPredictionLost);
    is_input_ok = false;
  }

  const double now = pnc::Time::NowInSeconds();

  if (std::fabs(now - local_view_.localization->header().timestamp_sec()) >
       FLAGS_localize_msg_delay_threshold) {
    AERROR << "Input localization is delay! delay time: "
           << now - local_view_.localization->header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kLocalizationDelay);
    if (!FLAGS_ignore_localize_message_delay) {
      is_input_ok = false;
    }
  }

  if (std::fabs(now - local_view_.chassis_info->brake_info().header().timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input brake_info is delay! delay time: "
           << now - local_view_.chassis_info->brake_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kBrakeInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    }
  } 
  
  if (std::fabs(now - local_view_.chassis_info->gear_info().header().timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input gear_info is delay! delay time: "
           << now - local_view_.chassis_info->gear_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kGearInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    }
  } 
  
  if (std::fabs(now - local_view_.chassis_info->steer_info().header().timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input steer_info is delay! delay time: "
           << now - local_view_.chassis_info->steer_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kSteerInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    }
  } 
  
  if (std::fabs(now - local_view_.chassis_info->throttle_info().header().timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input throttle_info is delay! delay time: "
           << now - local_view_.chassis_info->throttle_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kThrottleInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    } 
  } 
  
  if (std::fabs(now - local_view_.chassis_info->vehicle_speed_info().header().timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input vehicle_speed_info is delay! delay time: "
           << now - local_view_.chassis_info->vehicle_speed_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kVehicleSpeedInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    }  
  } 
  
  if (std::fabs(now - local_view_.chassis_info->vehicle_body_info().header() .timestamp_sec()) >
        FLAGS_chassis_msg_delay_threshold) {
    AERROR << "Input vehicle_body_info is delay! delay time: "
           << now - local_view_.chassis_info->vehicle_body_info().header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kVehicleBodyInfoDelay);
    if (!FLAGS_ignore_chassis_message_delay) {
      is_input_ok = false;
    }
  }


  if (std::fabs(now - local_view_.prediction_obstacles->header().timestamp_sec()) >
       FLAGS_prediction_msg_delay_threshold) {
    AERROR << "Input prediction_obstacles is delay! delay time: "
           << now - local_view_.prediction_obstacles->header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kPredictionDelay);
    if (!FLAGS_ignore_prediction_message_delay) {
      is_input_ok = false;
    }
  }

  if (std::fabs(now - local_view_.em_lanes->header().timestamp_sec()) >
       FLAGS_emlanes_msg_delay_threshold) {
    AERROR << "Input em_lanes is delay! delay time: "
           << now - local_view_.em_lanes->header().timestamp_sec();
    Alarm::Instance()->AddErrorType(ErrorType::kEmLanesDelay);
    if (!FLAGS_ignore_emlanes_message_delay) {
      is_input_ok = false;
    }
  }

  if (!local_view_.trailer_detection->has_header()) {
    AERROR << "Input trailer_detection is not ready!";
    // Alarm::Instance()->AddErrorType(ErrorType::kTrailerDetectionLost);
    if (!FLAGS_ignore_trailer_message_delay) {
      is_input_ok = false;
    }
  }

  if (std::fabs(now - local_view_.trailer_detection->header().timestamp_sec()) >
         FLAGS_trailer_msg_delay_threshold) {
    AERROR << "Input trailer_detection is delay! delay time: "
           << now - local_view_.trailer_detection->header().timestamp_sec();
    // Alarm::Instance()->AddErrorType(ErrorType::kTrailerDetectionDelay);
    if (!FLAGS_ignore_trailer_message_delay) {
      is_input_ok = false;
    }
  }

  if (!local_view_.routing->has_header()) {
    AERROR << "Input routing is not ready!";
    // Alarm::Instance()->AddErrorType(ErrorType::kRoutingLost);
    if (!FLAGS_ignore_routing_message_delay) {
      is_input_ok = false;
    }
  }

  if (std::fabs(now - local_view_.routing->header().timestamp_sec()) > 
          FLAGS_routing_msg_delay_threshold) {
    AERROR << "Input routing is delay! delay time: "
           << now - local_view_.routing->header().timestamp_sec();
    // Alarm::Instance()->AddErrorType(ErrorType::kRoutingDelay);
    if (!FLAGS_ignore_routing_message_delay) {
      is_input_ok = false;
    }
  }

  if (local_view_.localization->global_state() ==
      pnc::GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT) {
    AERROR << "Global localization is not ready!";
    Alarm::Instance()->AddErrorType(ErrorType::kLocalizationNotReady);
    is_input_ok = false;
  } else if (local_view_.localization->global_state() ==
             pnc::GlobalLocalizeState::AHRS_WAIT_GPS) {
    AERROR << "Global localization losing GPS!";
    Alarm::Instance()->AddErrorType(ErrorType::kLocalizationGpsLost);
  } else if (local_view_.localization->global_state() ==
             pnc::GlobalLocalizeState::AHRS_INITIALIZING) {
    AERROR << "Global localization initializing!";
    Alarm::Instance()->AddErrorType(ErrorType::kLocalizationInitializing);
  }

  return is_input_ok;
}

bool Planning::Plan(
    const double timestamp,
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
    ADCTrajectory* const ptr_trajectory_pb) {
  pattern_manager_.Update(*frame_);
  auto pattern = pattern_manager_.current_pattern();
  DiscretizedTrajectory trajectory;
  Pattern::Status status = pattern->Process(frame_.get(), &trajectory);
  if (status == Pattern::Status::UNKNOWN) {
    AERROR << "Pattern Process ERROR!";
    return false;
  }
  auto* const history = internal_->mutable_stitching_frenet_l_history();
  const auto best_reference_line_info = frame_->FindDriveReferenceLineInfo();
  if (best_reference_line_info == nullptr) {
    history->Clear();
  } else {
    history->UpdateFromTrajectory(
        best_reference_line_info->reference_line().id(), timestamp,
        best_reference_line_info->trajectory(),
        best_reference_line_info->path_data());
  }
  // auto best_reference_line_info = frame_->FindDriveReferenceLineInfo();
  // if (!best_reference_line_info) {
  //   AERROR << "Do not find best reference line info!";
  //   return false;
  // }
  // DiscretizedTrajectory trajectory = best_reference_line_info->trajectory();
  trajectory.PrependTrajectoryPoints(std::vector<TrajectoryPoint>(
      stitching_trajectory.begin(), stitching_trajectory.end() - 1));

  auto publishable_trajectory = PublishableTrajectory(timestamp, trajectory);

  internal_->set_publishable_trajectory(publishable_trajectory);

  publishable_trajectory.PopulateTrajectoryProtobuf(ptr_trajectory_pb);
  return true;
}

void Planning::FillPlanningPb(const bool replan,
                              const std::string& replan_reason,
                              ADCTrajectory* const ptr_trajectory_pb) {
  double start_time = ptr_trajectory_pb->header().timestamp_sec();
  FillHeader(ptr_trajectory_pb);
  // modify trajectory relative time due to the timestamp change in header
  const double dt = start_time - ptr_trajectory_pb->header().timestamp_sec();
  for (auto& p : *ptr_trajectory_pb->mutable_trajectory_point()) {
    p.set_relative_time(p.relative_time() + dt);
  }

  ptr_trajectory_pb->set_replan_reason(replan_reason);
  ptr_trajectory_pb->set_is_replan(replan);
  ptr_trajectory_pb->mutable_scenario_status()->CopyFrom(
      internal_->planning_status().scenario_status());
  ptr_trajectory_pb->set_direction(pnc::Direction::FORWARD);
  ptr_trajectory_pb->set_min_stop_distance(-1.0);
  if (!frame_->ego_lane_id().empty()) {
    ptr_trajectory_pb->set_lane_id(std::stoi(frame_->ego_lane_id()));
  }

  auto best_reference_line_info = frame_->FindDriveReferenceLineInfo();
  if (best_reference_line_info) {
    ptr_trajectory_pb->set_target_lane_id(
        std::stoi(best_reference_line_info->reference_line().id()));
    ptr_trajectory_pb->set_target_speed(
        best_reference_line_info->cruise_speed());
    ptr_trajectory_pb->set_trajectory_type(
        best_reference_line_info->trajectory_type());
    ptr_trajectory_pb->mutable_latency_stats()->MergeFrom(
        best_reference_line_info->latency_stats());
    ptr_trajectory_pb->set_min_stop_distance(
        best_reference_line_info->min_stop_distance());
  }

  ptr_trajectory_pb->mutable_object_decision()->Clear();
  if (best_reference_line_info) {
    if (LeadVehicle::Instance()->is_valided()) {
      auto obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr();
      if (obstacle_ptr && obstacle_ptr->HasLongitudinalDecision() || 
          obstacle_ptr->HasLateralDecision()) {
        auto* object_decision = ptr_trajectory_pb->add_object_decision();

        if (obstacle_ptr->HasLongitudinalDecision()) {
          object_decision->mutable_decision()->CopyFrom(
              obstacle_ptr->longitudinal_decision());
        } else if (obstacle_ptr->HasLateralDecision()) {
          object_decision->mutable_decision()->CopyFrom(
              obstacle_ptr->lateral_decision());
        }

        object_decision->set_id(obstacle_ptr->id());
        if (obstacle_ptr->is_virtual()) {
          object_decision->set_obstacle_id(-1);
        } else {
          object_decision->set_obstacle_id(obstacle_ptr->perception_id());
        }
      }
    }
    auto& obstacles = best_reference_line_info->path_decision()->obstacles();
    for (const auto* obstacle : obstacles.Items()) {
      if (!obstacle) {
        continue;
      }
      if (obstacle->HasLongitudinalDecision() ||
          obstacle->HasLateralDecision()) {
        auto* object_desision = ptr_trajectory_pb->add_object_decision();

        if (obstacle->HasLongitudinalDecision()) {
          object_desision->mutable_decision()->CopyFrom(
              obstacle->longitudinal_decision());
        } else if (obstacle->HasLateralDecision()) {
          object_desision->mutable_decision()->CopyFrom(
              obstacle->lateral_decision());
        }

        object_desision->set_id(obstacle->id());
        if (obstacle->is_virtual()) {
          object_desision->set_obstacle_id(-1);
        } else {
          object_desision->set_obstacle_id(obstacle->perception_id());
        }
      } else {
        continue;
      }
    }
  }

  const double total_time_ms =
      (pnc::Time::NowInSeconds() - start_time) * 1000.0;
  ptr_trajectory_pb->mutable_latency_stats()->set_total_time_ms(total_time_ms);
  ptr_trajectory_pb->mutable_latency_stats()->set_refline_info_build(frame_->GetReflineInfoBuildTime());

  auto* pnc_map_task =
      ptr_trajectory_pb->mutable_latency_stats()->add_task_stats();
  pnc_map_task->set_name("pnc_map");
  pnc_map_task->set_time_ms(reference_line_provider_ptr_->time_delay_ms());

  if (internal_->planning_status().has_scenario_status()) {
    ptr_trajectory_pb->mutable_scenario_status()->CopyFrom(
        internal_->planning_status().scenario_status());
  }

  if (internal_->planning_status().has_lateral_shift_status()) {
    ptr_trajectory_pb->mutable_lateral_shift_status()->CopyFrom(
        internal_->planning_status().lateral_shift_status());
  }

  if (internal_->planning_status().has_lane_change_status()) {
    ptr_trajectory_pb->mutable_lane_change_status()->CopyFrom(
        internal_->planning_status().lane_change_status());
  }

  if (internal_->planning_status().has_lane_borrow_status()) {
    ptr_trajectory_pb->mutable_lane_borrow_status()->CopyFrom(
        internal_->planning_status().lane_borrow_status());
  }

  if (internal_->planning_status().has_platooning_status()) {
    ptr_trajectory_pb->mutable_platooning_status()->CopyFrom(
        internal_->planning_status().platooning_status());
  }

  FillVehicleSignal(ptr_trajectory_pb);

  FillIptsFunctionMode(ptr_trajectory_pb);

  if (internal_->planning_status().has_parking_space()) {
    ptr_trajectory_pb->mutable_parking_space()->CopyFrom(
        internal_->planning_status().parking_space());
  }

  ptr_trajectory_pb->mutable_debug()->Swap(internal_->mutable_debug_info());
  auto* localize_pose = ptr_trajectory_pb->mutable_localize_pose();
  localize_pose->set_x(last_localize_pose_.x);
  localize_pose->set_y(last_localize_pose_.y);
  localize_pose->set_theta(last_localize_pose_.heading);

  ptr_trajectory_pb->set_error_code(
    static_cast<uint64_t>(Alarm::Instance()->error_code()));
  
  ptr_trajectory_pb->mutable_path_point()->Clear();
  if (best_reference_line_info) {
    const auto& planned_path =
        best_reference_line_info->raw_path_data().planned_path();
    ptr_trajectory_pb->mutable_path_point()->CopyFrom(
        {planned_path.begin(), planned_path.end()});
  }
  ptr_trajectory_pb->mutable_stitcher_info()->CopyFrom(sticher_info_);

  ptr_trajectory_pb->set_follow_vehicle_id(follow_vehicle_id_);
}

void Planning::FillHeader(ADCTrajectory* const ptr_trajectory_pb) {
  double now_time = pnc::Time::NowInSeconds();
  auto* header = ptr_trajectory_pb->mutable_header();
  header->set_module_name("planning");
  header->set_timestamp_sec(now_time);
  if (local_view_.prediction_obstacles->has_header()) {
    ptr_trajectory_pb->mutable_header()->set_lidar_timestamp(
        local_view_.prediction_obstacles->header().lidar_timestamp());
    ptr_trajectory_pb->mutable_header()->set_camera_timestamp(
        local_view_.prediction_obstacles->header().camera_timestamp());
    ptr_trajectory_pb->mutable_header()->set_radar_timestamp(
        local_view_.prediction_obstacles->header().radar_timestamp());
  }
  header->set_sequence_num(++sequence_num_);
  header->set_frame_id("vehicle");
}

void Planning::FillBrakePrefill(ADCTrajectory* const ptr_trajectory_pb) {
  // 每个出口（含兜底）都按最终下发的轨迹判；控制直接透传，只在自动驾驶控车时请求
  bool hnp_controlling = false;
  if (local_view_.HNP_status != nullptr) {
    const auto hnp = local_view_.HNP_status->status();
    hnp_controlling = hnp == pnc::HNPStatus::HNP_CONTROL ||
                      hnp == pnc::HNPStatus::HNP_MRM_1 ||
                      hnp == pnc::HNPStatus::HNP_MRM_2 ||
                      hnp == pnc::HNPStatus::HNP_MRM_3;
  }
  const auto drive_info =
      frame_ == nullptr ? nullptr : frame_->FindDriveReferenceLineInfo();
  brake_prefill_decider_.Process(frame_.get(), drive_info.get(),
                                 hnp_controlling, ptr_trajectory_pb);
}

void Planning::FillCandidateTrajectory(const double start_timestamp,
                                       ADCTrajectory* const ptr_trajectory_pb) {
  // 和主轨迹同一车体系；relative_time 原以 start_timestamp 为基准，换到 header 时间
  const double dt =
      start_timestamp - ptr_trajectory_pb->header().timestamp_sec();
  for (const auto& future : frame_->eudm_data()->opt_future()) {
    if (future.realized_scenarios_size() == 0) {
      continue;
    }
    auto* candidate = ptr_trajectory_pb->add_candidate_trajectory();
    candidate->set_cost(future.cost());
    candidate->mutable_action_sequence()->CopyFrom(future.action_sequence());
    for (const auto& p : future.realized_scenarios(0).ego_trajectory()) {
      auto* point = candidate->add_trajectory_point();
      point->mutable_path_point()->CopyFrom(p.path_point());
      point->set_v(p.v());
      point->set_a(p.a());
      point->set_relative_time(p.relative_time() + dt);
    }
  }
}

void Planning::FillVehicleSignal(ADCTrajectory* const ptr_trajectory_pb) {
  auto hnp_status = local_view_.HNP_status->status();
  if (hnp_status == pnc::HNPStatus::HNP_OFF ||
      hnp_status == pnc::HNPStatus::HNP_REJECT ||
      hnp_status == pnc::HNPStatus::HNP_READY) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(pnc::EpbRequest::INVALID);
    return;
  }

  ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(pnc::EpbRequest::RELEASE);

  // turn signal
  auto turn_signal =
      internal_->planning_status().lane_change_status().turn_signal();

  pnc::ScenarioType scenario_type =
      internal_->planning_status().scenario_status().scenario_type();
  pnc::StageType stage_type =
      internal_->planning_status().scenario_status().stage_type();
  if (scenario_type == pnc::ScenarioType::PLATOON) {
    if (stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE &&
        turn_signal == pnc::TurnSignal::TURN_NONE) {
      if (PlatoonInstruction::Instance()->command().lane_change_direction() ==
          planning::PlatoonCommand::LEFT) {
        turn_signal = pnc::TurnSignal::TURN_LEFT;
      } else if (PlatoonInstruction::Instance()->command().lane_change_direction() ==
                 planning::PlatoonCommand::RIGHT) {
        turn_signal = pnc::TurnSignal::TURN_RIGHT;
      } else {
        turn_signal = pnc::TurnSignal::TURN_NONE;
      }
    }
  }

  // if (stage_type == pnc::StageType::EMERGENCY_PULL_OVER_APPROACH ||
  //     stage_type == pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN) {
  //   turn_signal = pnc::TurnSignal::TURN_RIGHT;
  // }

  auto cur_reference_line_info = frame_->GetCurrentReferenceLineInfo();
  if (cur_reference_line_info && turn_signal == pnc::TurnSignal::TURN_NONE &&
      scenario_type == pnc::ScenarioType::LANE_FOLLOW) {
    // trick for open turn light
    // pnc::RestrictedLaneType type;
    // double preview_s =
    //     cur_reference_line_info->tractor_sl_boundary().end_s() + 15.0;
    // if (cur_reference_line_info->reference_line().GetRestrictedLaneType(
    //         preview_s, &type)) {
    //   if (type == 0) {
    //     turn_signal = pnc::TurnSignal::TURN_NONE;
    //   } else if (type == 2) {
    //     turn_signal = pnc::TurnSignal::TURN_LEFT;
    //   } else if (type == 4) {
    //     turn_signal = pnc::TurnSignal::TURN_RIGHT;
    //   } else {
    //     turn_signal = pnc::TurnSignal::TURN_NONE;
    //   }
    // }

    if (cur_reference_line_info->reference_line().lane_type() ==
        pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      turn_signal = pnc::TurnSignal::TURN_RIGHT;
    } else if (cur_reference_line_info->reference_line().lane_type() ==
               pnc::LaneType::LAT_LEFT_TURN_AREA) {
      turn_signal = pnc::TurnSignal::TURN_LEFT;
    }  else if (cur_reference_line_info->reference_line().lane_type() ==
               pnc::LaneType::LAT_ON_RAMP) {
      turn_signal = pnc::TurnSignal::TURN_LEFT;
    } else if (cur_reference_line_info->reference_line().lane_type() ==
               pnc::LaneType::LAT_OFF_RAMP) {
      turn_signal = pnc::TurnSignal::TURN_RIGHT;
    } 
  }

  const auto& steer_info = frame_->GetSteerInfo();
  double steer_angle = steer_info.steer_angle_actual() * 180 / M_PI;
  if (turn_signal == pnc::TurnSignal::TURN_NONE) {
    if (steer_angle > 180) {
      turn_signal = pnc::TurnSignal::TURN_LEFT;
    } else if (steer_angle < -180) {
      turn_signal = pnc::TurnSignal::TURN_RIGHT;
    } else {
      turn_signal = pnc::TurnSignal::TURN_NONE;
    }
  }
  
  // platoon follow stage, 确保与platoon instruction的转向灯指令一致
  if (scenario_type == pnc::ScenarioType::PLATOON &&
      stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE) {
    if (PlatoonInstruction::Instance()->command().lane_change_direction() ==
            planning::PlatoonCommand::LEFT &&
        turn_signal != pnc::TurnSignal::TURN_LEFT) {
      turn_signal = pnc::TurnSignal::TURN_LEFT;
    } else if (PlatoonInstruction::Instance()
                       ->command()
                       .lane_change_direction() ==
                   planning::PlatoonCommand::RIGHT &&
               turn_signal != pnc::TurnSignal::TURN_RIGHT) {
      turn_signal = pnc::TurnSignal::TURN_RIGHT;
    }
  }

  ptr_trajectory_pb->mutable_vehicle_body_control()->set_turn_signal(turn_signal);

  if (scenario_type == pnc::ScenarioType::PLATOON ||
      scenario_type == pnc::ScenarioType::PLATOON_TOLL_GATE) {
    // beam_lamp
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_low_beam(
        PlatoonInstruction::Instance()->command().low_beam());
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_high_beam(
        PlatoonInstruction::Instance()->command().high_beam());
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_front_fog_light(
        PlatoonInstruction::Instance()->command().front_fog_light());
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_overtake_light(
        PlatoonInstruction::Instance()->command().overtake_light());
    // wiper
    if (PlatoonInstruction::Instance()->command().wiper_valid()) {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_wiper(
          PlatoonInstruction::Instance()->command().wiper());
    }
    // horn
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_horn(
        PlatoonInstruction::Instance()->command().horn());
    // weight learn request
    ptr_trajectory_pb->set_vehicle_weight_learn_request(
        PlatoonInstruction::Instance()->command().ipts_leadveh_weight_learn_set());
    // lead vehicle set following vehicle's gear position
    ptr_trajectory_pb->set_gear_request(
        PlatoonInstruction::Instance()->command().gear_request());
  }

  // 急停、靠边停车停稳后挂 N
  if ((stage_type == pnc::StageType::EMERGENCY_STOP_STANDBY ||
       stage_type == pnc::StageType::EMERGENCY_PULL_OVER_STANDBY) &&
      local_view_.chassis_info->vehicle_speed_info().speed() <
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .max_abs_speed_when_stopped()) {
    ptr_trajectory_pb->set_gear_request(pnc::GearPosition::GEAR_N);
  }
  ADEBUG << "gear_request: " << ptr_trajectory_pb->gear_request()
         << ", stage: " << pnc::StageType_Name(stage_type);

  // emergency signal
  ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(false);
  if (stage_type == pnc::StageType::EMERGENCY_PULL_OVER_STANDBY ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN ||
      stage_type == pnc::StageType::EMERGENCY_PULL_OVER_APPROACH ||
      scenario_type == pnc::ScenarioType::EMERGENCY_STOP) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        true);
  } else if (scenario_type == pnc::ScenarioType::PLATOON) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        PlatoonInstruction::Instance()->command().emergency_light());
  } else {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        false);
  }

  if (ptr_trajectory_pb->trajectory_type() ==
          ADCTrajectory::TRAJECTORY_FALLBACK &&
      (local_view_.chassis_info->has_vehicle_speed_info() &&
       local_view_.chassis_info->vehicle_speed_info().has_speed() &&
       local_view_.chassis_info->vehicle_speed_info().speed() <
           pnc::TruckConfigProvider::GetConfig()
               .tractor_config()
               .max_abs_speed_when_stopped())) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        true);
  }

  // temporary_stop_request/parking epb status
  double now = pnc::Time::NowInSeconds();
  static double temporary_stop_request_start_time = pnc::Time::NowInSeconds();
  auto break_decider_signal =
      internal_->planning_status().lane_break_decider_status().status();
 
  if (break_decider_signal == LaneBreakDeciderStatus::BREAK) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_temporary_stop_request(
        true);
  } else if (break_decider_signal == LaneBreakDeciderStatus::FINALPOINTBREAK) {
    ptr_trajectory_pb->mutable_vehicle_body_control()
        ->set_temporary_stop_request(false);
    ADEBUG << "Lane break status is in final point break."; 
  } else {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_temporary_stop_request(
        false);
  }
  bool is_temporary_stop_request =
      ptr_trajectory_pb->vehicle_body_control().temporary_stop_request();
  static bool is_temporary_stop_request_flag = false;
  if (is_temporary_stop_request && !is_temporary_stop_request_flag) {
    temporary_stop_request_start_time = now;
    is_temporary_stop_request_flag = true;
  } else if (!is_temporary_stop_request) {
    is_temporary_stop_request_flag = false;
    temporary_stop_request_start_time = now;
  }

  if (break_decider_signal == LaneBreakDeciderStatus::FINALPOINTBREAK) {
    // ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
    //     true);
    // ptr_trajectory_pb->set_reach_destination_stop(true);
  }

  if (stage_type == pnc::StageType::EMERGENCY_PULL_OVER_STANDBY ||
      stage_type == pnc::StageType::EMERGENCY_STOP_STANDBY ||
      (stage_type == pnc::StageType::EMERGENCY_STOP_APPROACH &&
       break_decider_signal == LaneBreakDeciderStatus::BREAK) ||
      (stage_type == pnc::StageType::EMERGENCY_PULL_OVER_APPROACH &&
       break_decider_signal == LaneBreakDeciderStatus::BREAK) ||
      break_decider_signal == LaneBreakDeciderStatus::FINALPOINTBREAK ||
      (ptr_trajectory_pb->trajectory_type() ==
           ADCTrajectory::TRAJECTORY_FALLBACK &&
       local_view_.chassis_info->has_vehicle_speed_info() &&
       local_view_.chassis_info->vehicle_speed_info().has_speed() &&
       local_view_.chassis_info->vehicle_speed_info().speed() <
           pnc::TruckConfigProvider::GetConfig()
               .tractor_config()
               .max_abs_speed_when_stopped())) {
    ptr_trajectory_pb->set_reach_destination_stop(true);
  }

  if ((FLAGS_enable_emergency_light_for_temparory_stop &&
       (now - temporary_stop_request_start_time) >=
           FLAGS_temparory_stop_time_for_emergency_light_threshold)) {
    auto cur_reference_line_info = frame_->GetCurrentReferenceLineInfo();
    auto left_reference_line_info = frame_->GetLeftReferenceLineInfo();
    auto right_reference_line_info = frame_->GetRightReferenceLineInfo();
    bool cur_lane_has_obst = false;
    bool left_lane_has_obst = false;
    bool right_lane_has_obst = false;

    if (cur_reference_line_info) {
      double ego_end_s =
          cur_reference_line_info->tractor_sl_boundary().end_s();
      auto cur_obsts =
          cur_reference_line_info->path_decision()->obstacles().Items();
      for (auto obstacle_ptr : cur_obsts) {
        if (!obstacle_ptr->is_static() || obstacle_ptr->is_virtual() ||
            obstacle_ptr->is_occ()) {
          continue;
        }
        double delta_s = obstacle_ptr->sl_boundary().start_s() - ego_end_s;
        if (delta_s > 0.0 && delta_s < 30.0 &&
            cur_reference_line_info->reference_line().IsOnLane(
                obstacle_ptr->sl_boundary(), 0.5)) {
          cur_lane_has_obst = true;
          break;
        }
      }
    }
    if (left_reference_line_info) {
      double ego_end_s =
          left_reference_line_info->tractor_sl_boundary().end_s();
      auto left_obsts =
          left_reference_line_info->path_decision()->obstacles().Items();
      for (auto obstacle_ptr : left_obsts) {
        if (!obstacle_ptr->is_static() || obstacle_ptr->is_virtual() ||
            obstacle_ptr->is_occ()) {
          continue;
        }
        double delta_s = obstacle_ptr->sl_boundary().start_s() - ego_end_s;
        if (delta_s > 0.0 && delta_s < 30.0 &&
            left_reference_line_info->reference_line().IsOnLane(
                obstacle_ptr->sl_boundary(), 0.5)) {
          left_lane_has_obst = true;
          break;
        }
      }
    }
    if (right_reference_line_info) {
      double ego_end_s =
          right_reference_line_info->tractor_sl_boundary().end_s();
      auto right_obsts =
          right_reference_line_info->path_decision()->obstacles().Items();
      for (auto obstacle_ptr : right_obsts) {
        if (!obstacle_ptr->is_static() || obstacle_ptr->is_virtual() ||
            obstacle_ptr->is_occ()) {
          continue;
        }
        double delta_s = obstacle_ptr->sl_boundary().start_s() - ego_end_s;
        if (delta_s > 0.0 && delta_s < 30.0 &&
            right_reference_line_info->reference_line().IsOnLane(
                obstacle_ptr->sl_boundary(), 0.5)) {
          right_lane_has_obst = true;
          break;
        }
      }
    }
    ADEBUG << "cur_lane_has_obst: " << cur_lane_has_obst
           << ", right_lane_has_obst: " << right_lane_has_obst
           << ", left_lane_has_obst: " << left_lane_has_obst;

    auto& lane_change_status =
        internal_->planning_status().lane_change_status();
    if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE_PREPARE ||
        lane_change_status.status() == LaneChangeStatus::LANE_FOLLOW &&
            scenario_type == pnc::ScenarioType::LANE_FOLLOW) {
      if ((cur_lane_has_obst && !left_reference_line_info &&
           !right_reference_line_info) ||
          (cur_lane_has_obst && left_lane_has_obst &&
           !right_reference_line_info) ||
          (cur_lane_has_obst && right_lane_has_obst /* &&
           !left_reference_line_info */) ||
          (cur_lane_has_obst && right_lane_has_obst && left_lane_has_obst)) {
        ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
            true);
        if (std::get<0>(frame_->nearest_stop_line())) {
          ptr_trajectory_pb->mutable_vehicle_body_control()
              ->set_emergency_light(false);
        }
      }
    } else if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE &&
               scenario_type == pnc::ScenarioType::LANE_FOLLOW) {
      bool target_lane_has_obst = false;
      auto best_reference_line_info = frame_->FindDriveReferenceLineInfo();
      if (best_reference_line_info) {
        if (right_reference_line_info != nullptr &&
            best_reference_line_info->reference_line().id() ==
                right_reference_line_info->reference_line().id()) {
          target_lane_has_obst = right_lane_has_obst;
        } else if (left_reference_line_info != nullptr &&
                   best_reference_line_info->reference_line().id() ==
                       left_reference_line_info->reference_line().id()) {
          target_lane_has_obst = left_lane_has_obst;
        }
        ADEBUG << "target_lane_has_obst: " << target_lane_has_obst;
        if (cur_lane_has_obst && target_lane_has_obst) {
          ptr_trajectory_pb->mutable_vehicle_body_control()
              ->set_emergency_light(true);
        }
      }
    }
  }

  if ((now - temporary_stop_request_start_time) >=
          FLAGS_temparory_stop_time_for_epb_threshold ||
      ptr_trajectory_pb->reach_destination_stop()) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::APPLY);
  } else {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::RELEASE);
  }

  if (PlatoonInstruction::Instance()->command().manual_emergency_brake()) {
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("LEADER_MANUAL_EMERGENCY_BRAKE");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        true);
    if (local_view_.chassis_info->vehicle_speed_info().speed() <
        pnc::TruckConfigProvider::GetConfig()
            .tractor_config()
            .max_abs_speed_when_stopped()) {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::APPLY);
    }
  } else if (local_view_.chassis_info->vehicle_body_info()
                 .manual_emergency_brake() ||
             hnp_status == pnc::HNPStatus::HNP_MRM_3) {
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("EGO_MANUAL_EMERGENCY_BRAKE");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        true);
    if (local_view_.chassis_info->vehicle_speed_info().speed() <
        pnc::TruckConfigProvider::GetConfig()
            .tractor_config()
            .max_abs_speed_when_stopped()) {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::APPLY);
    }
  } else if (hnp_status == pnc::HNPStatus::HNP_MRM_1 ||
             hnp_status == pnc::HNPStatus::HNP_MRM_2) {
    // pnc::EStop estop;
    // estop.set_is_estop(false);
    // estop.set_reason("EGO_MRM1 OR_MRM2");
    // ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_emergency_light(
        true);
    if (local_view_.chassis_info->vehicle_speed_info().speed() <
        pnc::TruckConfigProvider::GetConfig()
            .tractor_config()
            .max_abs_speed_when_stopped()) {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::APPLY);
    }
  }

  if (scenario_type == pnc::ScenarioType::PLATOON &&
      (PlatoonInstruction::Instance()->command().platoon_epb_mode_req() ==
           planning::PlatoonCommand::EPB_PARKING ||
       LeadVehicle::Instance()->brake_info().epb_status() ==
           pnc::BrakeInfo::APPLIED) &&
      local_view_.chassis_info->vehicle_speed_info().speed() <
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .max_abs_speed_when_stopped()) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
        pnc::EpbRequest::APPLY);
  }

  // EPB 保持锁：一旦规划请求 APPLY，锁住直到底盘反馈 D 档才允许释放。
  if (ptr_trajectory_pb->vehicle_body_control().epb_request() ==
      pnc::EpbRequest::APPLY) {
    epb_holding_ = true;
  }
  if (epb_holding_) {
    const bool gear_is_d =
        local_view_.chassis_info->gear_info().has_gearbox_actual() &&
        local_view_.chassis_info->gear_info().gearbox_actual() ==
            pnc::GearPosition::GEAR_D;
    if (gear_is_d) {
      epb_holding_ = false;
      AINFO << "EPB hold released: gear feedback is D, resume normal logic.";
    } else {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::APPLY);
    }
  }

  if (ptr_trajectory_pb->estop().is_estop() &&
      (ptr_trajectory_pb->estop().reason() == "EGO_MANUAL_EMERGENCY_BRAKE" ||
       ptr_trajectory_pb->estop().reason() ==
           "LEADER_MANUAL_EMERGENCY_BRAKE") &&
      local_view_.chassis_info->vehicle_speed_info().speed() > 1.5) {
    ptr_trajectory_pb->mutable_vehicle_body_control()->set_horn(
        pnc::HornType::HORN_AIR);
  }

  // 从板接管（主板控制已断、HNP 进 MRM）后一直鸣笛，停稳就停，本次接管内不再响
  const bool slave_taking_over =
      pnc::IsSlaveBoard() &&
      (hnp_status == pnc::HNPStatus::HNP_MRM_1 ||
       hnp_status == pnc::HNPStatus::HNP_MRM_2 ||
       hnp_status == pnc::HNPStatus::HNP_MRM_3) &&
      !TrajectoryStitcher::IsSlaveStandby(local_view_.HNP_status.get(),
                                          pnc::Time::NowInSeconds(),
                                          local_view_.master_control_time);
  if (!slave_taking_over) {
    slave_takeover_stopped_ = false;
  } else {
    if (local_view_.chassis_info->vehicle_speed_info().speed() <
        pnc::TruckConfigProvider::GetConfig()
            .tractor_config()
            .max_abs_speed_when_stopped()) {
      slave_takeover_stopped_ = true;
    }
    if (!slave_takeover_stopped_) {
      ptr_trajectory_pb->mutable_vehicle_body_control()->set_horn(
          pnc::HornType::HORN_AIR);
    }
  }
  if (pnc::IsSlaveBoard()) {
    ADEBUG << "slave takeover: " << slave_taking_over
           << ", stopped: " << slave_takeover_stopped_ << ", horn: "
           << ptr_trajectory_pb->vehicle_body_control().horn();
  }
}

// 停稳后要拉 EPB 时轨迹改成原地不动，否则控制会顶着 EPB 出驱动扭矩
void Planning::HoldStillWhenEpbApply(ADCTrajectory* const ptr_trajectory_pb) {
  if (ptr_trajectory_pb->vehicle_body_control().epb_request() !=
          pnc::EpbRequest::APPLY ||
      ptr_trajectory_pb->trajectory_point_size() == 0 ||
      local_view_.chassis_info->vehicle_speed_info().speed() >=
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .max_abs_speed_when_stopped()) {
    return;
  }
  // 取当前时刻对应的点作为停车位置
  pnc::PathPoint hold_point =
      ptr_trajectory_pb->trajectory_point(0).path_point();
  for (const auto& p : ptr_trajectory_pb->trajectory_point()) {
    if (p.relative_time() >= 0.0) {
      hold_point = p.path_point();
      break;
    }
  }
  for (auto& p : *ptr_trajectory_pb->mutable_trajectory_point()) {
    p.mutable_path_point()->CopyFrom(hold_point);
    p.set_v(0.0);
    p.set_a(0.0);
    p.set_da(0.0);
  }
  ptr_trajectory_pb->set_total_path_length(hold_point.s());
  // 同步内部轨迹，下一帧拼接也从静止开始
  internal_->set_publishable_trajectory(
      PublishableTrajectory(*ptr_trajectory_pb));
  AINFO << "EPB apply, hold still trajectory, s: " << hold_point.s();
}

// Stay-stopped plans keep the wheels where they are; recentering here makes
// the restart of a tight turn infeasible (L4-46436)
void Planning::HoldSteerWhenStopped(ADCTrajectory* const ptr_trajectory_pb) {
  constexpr double kStoppedPlanSpeed = 0.1;
  if (ptr_trajectory_pb->trajectory_point_size() == 0 ||
      local_view_.chassis_info->vehicle_speed_info().speed() >=
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .max_abs_speed_when_stopped()) {
    return;
  }
  for (const auto& p : ptr_trajectory_pb->trajectory_point()) {
    if (std::fabs(p.v()) >= kStoppedPlanSpeed) {
      return;
    }
  }
  const double kappa =
      TrajectoryStitcher::SteerKappa(pnc::TruckStateProvider::steering_angle());
  for (auto& p : *ptr_trajectory_pb->mutable_trajectory_point()) {
    p.mutable_path_point()->set_kappa(kappa);
    p.mutable_path_point()->set_dkappa(0.0);
  }
  ADEBUG << "Stopped, hold steer kappa: " << kappa;
}

void Planning::FillPlatooningStatus(ADCTrajectory* const ptr_trajectory_pb) {
  if (internal_->planning_status().has_platooning_status()) {
    ptr_trajectory_pb->mutable_platooning_status()->CopyFrom(
        internal_->planning_status().platooning_status());
  }
}

void Planning::FillIptsFunctionMode(ADCTrajectory* const ptr_trajectory_pb) {
  auto hnp_status = local_view_.HNP_status->status();
  if (hnp_status != pnc::HNPStatus::HNP_CONTROL &&
      hnp_status != pnc::HNPStatus::HNP_MRM_1 &&
      hnp_status != pnc::HNPStatus::HNP_MRM_2 &&
      hnp_status != pnc::HNPStatus::HNP_MRM_3) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_NULL_MODE);
    return;
  }

  if (!internal_->planning_status().has_scenario_status()) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_NULL_MODE);
    return;
  }

  auto scenario_status = internal_->planning_status().scenario_status();
  if (scenario_status.scenario_type() == pnc::ScenarioType::PLATOON) {
    if (scenario_status.stage_type() ==
        pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE) {
      ptr_trajectory_pb->set_ipts_function_mode(
          planning::IptsFunctionMode::IPTS_LANE_CRUISE_MODE);
    } else if (scenario_status.stage_type() ==
               pnc::StageType::PLATOON_FOLLOW_STAGE) {
      ptr_trajectory_pb->set_ipts_function_mode(
          planning::IptsFunctionMode::IPTS_PLATOON_FOLLOW_MODE);
    }
  } else if (scenario_status.scenario_type() ==
             pnc::ScenarioType::LANE_FOLLOW) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_LANE_CRUISE_MODE);
  } else if (scenario_status.scenario_type() ==
             pnc::ScenarioType::VEHICLE_FOLLOW) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_VEHICLE_FOLLOW_MODE);
  } else if (scenario_status.scenario_type() ==
                 pnc::ScenarioType::EMERGENCY_STOP ||
             scenario_status.scenario_type() ==
                 pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_MRC_MODE);
  } else if (scenario_status.scenario_type() ==
             pnc::ScenarioType::PLATOON_TOLL_GATE) {
    ptr_trajectory_pb->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_PLATOON_FOLLOW_MODE);
  }
  return;
}

void Planning::FillScenarioStatus(ADCTrajectory* const ptr_trajectory_pb) {
  if (!internal_->planning_status().has_scenario_status()) {
    return;
  }
  ptr_trajectory_pb->mutable_scenario_status()->CopyFrom(
      internal_->planning_status().scenario_status());
}

void Planning::GenerateFallbackTrajectory(ADCTrajectory* ptr_trajectory_pb) {
  FillHeader(ptr_trajectory_pb);

  // 
  ptr_trajectory_pb->clear_path_point();
  ptr_trajectory_pb->mutable_stitcher_info()->CopyFrom(sticher_info_);
  ptr_trajectory_pb->set_follow_vehicle_id(follow_vehicle_id_);

  auto platoon_status = internal_->planning_status().platooning_status();
  auto scenario_status = internal_->planning_status().scenario_status();

  internal_->mutable_planning_status()->CopyFrom(
      internal_->last_planning_status());
  internal_->mutable_planning_status()->mutable_platooning_status()->CopyFrom(
      platoon_status);
  internal_->mutable_planning_status()->mutable_scenario_status()->CopyFrom(
      scenario_status);

  PublishableTrajectory* last_trajectory_ptr =
      internal_->mutable_publishable_trajectory();
  if (!last_trajectory_ptr || last_trajectory_ptr->empty()) {
    ptr_trajectory_pb->clear_trajectory_point();
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("Last trajectory is empty");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->mutable_debug()->Swap(internal_->mutable_debug_info());
    ptr_trajectory_pb->set_trajectory_type(ADCTrajectory::TRAJECTORY_FALLBACK);
    // internal_->Clear();
    FillVehicleSignal(ptr_trajectory_pb);
    FillPlatooningStatus(ptr_trajectory_pb);
    FillIptsFunctionMode(ptr_trajectory_pb);
    FillScenarioStatus(ptr_trajectory_pb);
    ptr_trajectory_pb->set_error_code(
        static_cast<uint64_t>(Alarm::Instance()->error_code()));
    AERROR << "Generate fallback trajectory, last trajectory is empty, estop.";
    return;
  }

  // this condition occurs when no localize anytime
  if (!last_localize_pose_.is_valid) {
    ptr_trajectory_pb->clear_trajectory_point();
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("Localize is unvalid");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->mutable_debug()->Swap(internal_->mutable_debug_info());
    ptr_trajectory_pb->set_trajectory_type(ADCTrajectory::TRAJECTORY_FALLBACK);
    // internal_->Clear();
    FillVehicleSignal(ptr_trajectory_pb);
    FillPlatooningStatus(ptr_trajectory_pb);
    FillIptsFunctionMode(ptr_trajectory_pb);
    FillScenarioStatus(ptr_trajectory_pb);
    ptr_trajectory_pb->set_error_code(
        static_cast<uint64_t>(Alarm::Instance()->error_code()));
    AERROR << "Generate fallback trajectory, localize is unvalid, estop.";
    return;
  }

  if (scenario_status.scenario_type() == pnc::ScenarioType::EMERGENCY_STOP) {
    ptr_trajectory_pb->mutable_trajectory_point()->CopyFrom(
        {last_trajectory_ptr->begin(), last_trajectory_ptr->end()});
    double dt = last_trajectory_ptr->header_time() -
                ptr_trajectory_pb->header().timestamp_sec();
    for (auto& p : *ptr_trajectory_pb->mutable_trajectory_point()) {
      p.set_relative_time(p.relative_time() + dt);
    }
    std::string replan_reason = "";
    FillPlanningPb(false, replan_reason, ptr_trajectory_pb);
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("emergency_stop");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    ptr_trajectory_pb->set_trajectory_type(ADCTrajectory::TRAJECTORY_FALLBACK);
    // internal_->Clear();

    FillVehicleSignal(ptr_trajectory_pb);
    FillPlatooningStatus(ptr_trajectory_pb);
    FillIptsFunctionMode(ptr_trajectory_pb);
    FillScenarioStatus(ptr_trajectory_pb);

    ptr_trajectory_pb->set_error_code(
        static_cast<uint64_t>(Alarm::Instance()->error_code()));
    AERROR << "Generate fallback trajectory in EMERGENCY_STOP scenario, estop.";
    last_trajectory_ptr->set_header_time(
        ptr_trajectory_pb->header().timestamp_sec());
    last_trajectory_ptr->UpdateRelativeTime(dt);
    return;
  }

  ptr_trajectory_pb->mutable_trajectory_point()->CopyFrom(
      {last_trajectory_ptr->begin(), last_trajectory_ptr->end()});
  double dt = last_trajectory_ptr->header_time() -
              ptr_trajectory_pb->header().timestamp_sec();
  for (auto& p : *ptr_trajectory_pb->mutable_trajectory_point()) {
    p.set_relative_time(p.relative_time() + dt);
  }
  std::string replan_reason = "";
  FillPlanningPb(false, replan_reason, ptr_trajectory_pb);
  ptr_trajectory_pb->set_trajectory_type(ADCTrajectory::TRAJECTORY_FALLBACK);

  int fallback_counter = internal_->fallback_counter() + 1;
  internal_->set_fallback_counter(fallback_counter);
  if (fallback_counter >= FLAGS_fallback_counter_threshold) {
    AERROR << "Fallback counter: " << fallback_counter
           << " exceeds threshold: " << FLAGS_fallback_counter_threshold
           << ", set is_report_mrm to true.";
    pnc::EStop estop;
    estop.set_is_estop(true);
    estop.set_reason("trajectory_fallback");
    ptr_trajectory_pb->mutable_estop()->CopyFrom(estop);
    internal_->set_is_report_mrm(true);
  }

  last_trajectory_ptr->set_header_time(
      ptr_trajectory_pb->header().timestamp_sec());
  last_trajectory_ptr->UpdateRelativeTime(dt);
  AERROR << "Generate fallback trajectory, use last trajectory.";
}

void Planning::TransformLastPublishedTrajectory(
    const pnc::LocalizePose& last_localize_pose,
    const pnc::LocalizePose& current_localize_pose,
    PublishableTrajectory* const prev_trajectory) {
  if (!last_localize_pose.is_valid || !current_localize_pose.is_valid) {
    return;
  }

  double x_diff_map = current_localize_pose.x - last_localize_pose.x;
  double y_diff_map = current_localize_pose.y - last_localize_pose.y;

  double cos_map_veh = std::cos(last_localize_pose.heading);
  double sin_map_veh = std::sin(last_localize_pose.heading);

  double x_diff_veh = cos_map_veh * x_diff_map + sin_map_veh * y_diff_map;
  double y_diff_veh = -sin_map_veh * x_diff_map + cos_map_veh * y_diff_map;

  double heading_diff =
      current_localize_pose.heading - last_localize_pose.heading;

  ADEBUG << "x_diff_veh, y_diff_veh, heading_diff: " 
         << x_diff_veh << ", "
         << y_diff_veh << ", "
         << heading_diff * 57.3;

  TrajectoryStitcher::TransformLastPublishedTrajectory(
      x_diff_veh, y_diff_veh, heading_diff, prev_trajectory);
}

void Planning::TransformLastTrajForLocalStateChange(
    const pnc::LocalizePose& last_localize_pose,
    const pnc::LocalizePose& current_localize_pose,
    PublishableTrajectory* const prev_trajectory) {
  if (!prev_trajectory) {
    return;
  }
  if ((frame_->GetLastGobalLocalizationState() !=
           pnc::GlobalLocalizeState::AHRS_INITIALIZING &&
       local_view_.localization->global_state() ==
           pnc::GlobalLocalizeState::AHRS_INITIALIZING)) {
    AINFO << "global localize state changed, last: "
          << frame_->GetLastGobalLocalizationState()
          << ", current: " << local_view_.localization->global_state()
          << ", transform last trajectory";
    ADEBUG << "last_localize_pose: " << last_localize_pose.x << ", "
           << last_localize_pose.y << ", " << last_localize_pose.heading;
    ADEBUG << "current_localize_pose: " << current_localize_pose.x << ", "
           << current_localize_pose.y << ", " << current_localize_pose.heading;
    for (auto iter = prev_trajectory->begin(); iter < prev_trajectory->end();
         ++iter) {
      double x = iter->path_point().x();
      double y = iter->path_point().y();
      double theta = iter->path_point().theta();
      pnc::TransformLocalToVehicleCoord(
          last_localize_pose.x, last_localize_pose.y,
          last_localize_pose.heading - M_PI / 2, &x, &y, &theta);
      iter->mutable_path_point()->set_x(x);
      iter->mutable_path_point()->set_y(y);
      iter->mutable_path_point()->set_theta(theta);
    }
  } else if ((frame_->GetLastGobalLocalizationState() ==
                  pnc::GlobalLocalizeState::AHRS_INITIALIZING &&
              local_view_.localization->global_state() !=
                  pnc::GlobalLocalizeState::AHRS_INITIALIZING)) {
    AINFO << "global localize state changed, last: "
          << frame_->GetLastGobalLocalizationState()
          << ", current: " << local_view_.localization->global_state()
          << ", transform last trajectory";
    ADEBUG << "last_localize_pose: " << last_localize_pose.x << ", "
           << last_localize_pose.y << ", " << last_localize_pose.heading;
    ADEBUG << "current_localize_pose: " << current_localize_pose.x << ", "
           << current_localize_pose.y << ", " << current_localize_pose.heading;
    for (auto iter = prev_trajectory->begin(); iter < prev_trajectory->end();
         ++iter) {
      double x = iter->path_point().x();
      double y = iter->path_point().y();
      double theta = iter->path_point().theta();
      pnc::TransformVehicleToLocalCoord(
          current_localize_pose.x, current_localize_pose.y,
          current_localize_pose.heading - M_PI / 2, &x, &y, &theta);
      iter->mutable_path_point()->set_x(x);
      iter->mutable_path_point()->set_y(y);
      iter->mutable_path_point()->set_theta(theta);
    }
  }
}

void Planning::CalStitherInfo(
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory) {
  sticher_info_.mutable_stitcher_point()->CopyFrom(stitching_trajectory.back());
  sticher_info_.set_index(
    static_cast<int>(stitching_trajectory.size() - 1));
}

void Planning::CalFollowVehicleID() {
  const auto& scenario_status = internal_->planning_status().scenario_status();
  if (scenario_status.scenario_type() == pnc::ScenarioType::PLATOON) {
    if (scenario_status.stage_type() == pnc::StageType::PLATOON_FOLLOW_STAGE) {
      if (LeadVehicle::Instance()->is_valided()) {
        follow_vehicle_id_ = LeadVehicle::Instance()->vehicle_id();
      } else {
        follow_vehicle_id_ = "-1";
      }
    } else {
      follow_vehicle_id_ = "-1";
    }
  } else if (scenario_status.scenario_type() == pnc::ScenarioType::VEHICLE_FOLLOW) {
    if (TargetVehicle::Instance()->has_target_vehicle()) {
      follow_vehicle_id_ = TargetVehicle::Instance()->target_vehicle_obstacle()->id();
    }
  } else {
    follow_vehicle_id_ = "-1";
  }
}

void Planning::DrawEmLanes() {
  pnc::Debug* debug_info = internal_->mutable_debug_info();

  std::queue<std::vector<std::vector<pnc::Point2D>>> 
      multi_frame_lanes = DataPool::Instance()->multi_frame_lanes();

  auto distance = [&](const std::vector<pnc::Point2D>& line) {
    double min_distance = std::numeric_limits<double>::max();
    for (const auto& pt : line) {
      double dis = std::hypot(pt.x() - last_localize_pose_.x, 
                              pt.y() - last_localize_pose_.y);
      if (dis < min_distance) {
        min_distance = dis;
      }
    }
    return min_distance;
  };

  // add s-l chart
  pnc::Chart* chart = debug_info->add_charts();
  double x_min = std::numeric_limits<double>::infinity();
  double x_max = std::numeric_limits<double>::lowest();
  double y_min = std::numeric_limits<double>::infinity();
  double y_max = std::numeric_limits<double>::lowest();
  
  int frame_num = static_cast<int>(multi_frame_lanes.size());
  int frame = 1;
  while (!multi_frame_lanes.empty()) {
    std::vector<std::vector<pnc::Point2D>> center_lines = multi_frame_lanes.front();
    multi_frame_lanes.pop();
    for (const auto& center_line : center_lines) {
      if (distance(center_line) > 2.0) {
        continue;
      }
      pnc::Line* line = chart->add_line();
      line->set_label(std::to_string(frame));
      if (frame == 1) {
        (*line->mutable_properties())["color"] = "r";
      } else if (frame == frame_num) {
        (*line->mutable_properties())["color"] = "b";
      } else if (frame == 2) {
        (*line->mutable_properties())["color"] = "g";
      }
      
      for (const auto& pt : center_line) {
        pnc::Point2D* point2d = line->add_point();
        double x = pt.x();
        double y = pt.y();
        pnc::TransformLocalToVehicleCoord(
            last_localize_pose_.x, last_localize_pose_.y, last_localize_pose_.heading,
            &x, &y);
        point2d->set_x(x);
        point2d->set_y(y);
        x_min = std::fmin(x_min, x);
        x_max = std::fmax(x_max, x);
        y_min = std::fmin(y_min, y);
        y_max = std::fmax(y_max, y);
      }
    }
    ++frame;
  }

  if (x_min > 1e10 || x_max < -1e10 || y_min > 1e10 || y_max < -1e10) {
    debug_info->mutable_charts()->RemoveLast();
    return;
  }

  chart->set_title("em-lanes");
  chart->mutable_options()->mutable_x()->set_min(x_min);
  chart->mutable_options()->mutable_x()->set_max(x_max);
  chart->mutable_options()->mutable_x()->set_label_string("x(m)");

  chart->mutable_options()->mutable_y()->set_min(y_min);
  chart->mutable_options()->mutable_y()->set_max(y_max);
  chart->mutable_options()->mutable_y()->set_label_string("y(m)");
}

}  // namespace planning
}  // namespace deepway
