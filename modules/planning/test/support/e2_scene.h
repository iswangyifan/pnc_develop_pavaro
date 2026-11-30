#ifndef PLANNING_TEST_SUPPORT_E2_SCENE_H_
#define PLANNING_TEST_SUPPORT_E2_SCENE_H_

#include <cmath>
#include <memory>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/planning_internal/planning_internal.h"
#include "common/truck_state/truck_state_provider.h"
#include "eudm.pb.h"
#include "gflags/gflags.h"
#include "planning_status.pb.h"
#include "support/b_scene.h"
#include "support/d_scene.h"
#include "support/planning_test_env.h"
#include "task_config.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Scene edits for EUDM tests. Copied from the eudm_scene intent; that header
// is read-only and has no definitions.
class E2Scene {
 public:
  static constexpr int kWarmFrames = 8;

  static pnc::TaskConfig EudmConfig(bool enabled) {
    pnc::TaskConfig config;
    PlanningTestEnv::DefaultTaskConfig(pnc::EUDM, &config);
    config.mutable_eudm_config()->set_enabled(enabled);
    return config;
  }

  // Replay warm-up, then a frame on the snapshot internal (not TaskFactory).
  static bool Warm(BScene* scene) {
    if (!scene->Init(kWarmFrames)) {
      return false;
    }
    return scene->Build();
  }

  static void UseLaneFollow(BScene* scene) {
    scene->SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                       pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  }

  static void UsePlatoon(BScene* scene) {
    scene->SetScenario(pnc::ScenarioType::PLATOON,
                       pnc::StageType::PLATOON_FOLLOW_STAGE);
  }

  static void AddCar(BScene* scene, int id, double x, double y, double speed) {
    BScene::Obs obs;
    obs.id = id;
    obs.x = x;
    obs.y = y;
    obs.heading = 0.0;
    obs.length = 4.5;
    obs.width = 2.0;
    obs.speed = speed;
    obs.is_static = speed < 0.2;
    scene->AddObstacle(obs);
  }

  // TruckStateProvider keeps a 3-sample median, so speed is applied three times.
  // Warm replay leaves a previous trajectory; the stitcher would keep that
  // speed, so reinit from the truck state before the three builds.
  static void PrimeSpeed(BScene* scene, double speed) {
    google::SetCommandLineOption("enable_trajectory_stitcher", "false");
    DScene::SetEgoSpeed(scene->local_view(), speed);
    for (int i = 0; i < 3; ++i) {
      scene->Build();
    }
  }

  // ahead is forward, lateral is left. heading_offset is added to the tractor heading.
  static void AddAgent(BScene* scene, int id, double ahead, double lateral, double speed,
                       double heading_offset, pnc::PerceptionObstacle::SubType sub_type,
                       double length, double width) {
    const double heading = pnc::TruckStateProvider::tractor_heading();
    BScene::Obs obs;
    obs.id = id;
    obs.x = pnc::TruckStateProvider::tractor_x() + ahead * std::cos(heading) -
            lateral * std::sin(heading);
    obs.y = pnc::TruckStateProvider::tractor_y() + ahead * std::sin(heading) +
            lateral * std::cos(heading);
    obs.heading = heading + heading_offset;
    obs.length = length;
    obs.width = width;
    obs.speed = speed;
    obs.is_static = speed < 0.2;
    obs.sub_type = sub_type;
    if (sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN) {
      obs.type = pnc::PerceptionObstacle::PEDESTRIAN;
    } else if (sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
               sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
      obs.type = pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE;
    }
    scene->AddObstacle(obs);
  }

  // Place a car in the tractor frame: ahead is forward, lateral is left.
  static void AddAhead(BScene* scene, int id, double ahead, double lateral, double speed) {
    const double heading = pnc::TruckStateProvider::tractor_heading();
    BScene::Obs obs;
    obs.id = id;
    obs.x = pnc::TruckStateProvider::tractor_x() + ahead * std::cos(heading) -
            lateral * std::sin(heading);
    obs.y = pnc::TruckStateProvider::tractor_y() + ahead * std::sin(heading) +
            lateral * std::cos(heading);
    obs.heading = heading;
    obs.length = 4.5;
    obs.width = 2.0;
    obs.speed = speed;
    obs.is_static = speed < 0.2;
    scene->AddObstacle(obs);
  }

  static std::shared_ptr<ReferenceLineInfo> EgoLine(BScene* scene) {
    auto line = scene->Line("45");
    if (line != nullptr) {
      return line;
    }
    const auto infos = scene->frame()->GetReferenceLineInfos();
    if (infos.empty()) {
      return nullptr;
    }
    return infos.front();
  }

  // Non-empty history so CalculateOngoingAction reads dcp_actions(1).
  static void SeedOngoing(PlanningInternal* internal, EudmLatAction lat,
                          EudmLonAction lon) {
    pnc::TrajectoryPoint point;
    point.mutable_path_point()->set_x(0.0);
    point.mutable_path_point()->set_y(0.0);
    point.set_v(5.0);
    point.set_relative_time(0.0);
    internal->mutable_publishable_trajectory()->clear();
    internal->mutable_publishable_trajectory()->push_back(point);
    auto* sequence = internal->mutable_planning_status()
                         ->mutable_eudm_status()
                         ->mutable_eudm_action_sequence();
    sequence->Clear();
    for (int i = 0; i < 4; ++i) {
      auto* action = sequence->add_dcp_actions();
      action->set_lat_action(lat);
      action->set_lon_action(lon);
      action->set_during_time(2.0);
    }
  }

  static void SeedLaneChangeStatus(PlanningInternal* internal,
                                   EudmLaneChangeStatus::Status status,
                                   const std::string& pre_id, int pre_order,
                                   const std::string& target_id, int target_order) {
    auto* lane_change = internal->mutable_planning_status()
                            ->mutable_eudm_status()
                            ->mutable_eudm_lane_change_statue();
    lane_change->set_status(status);
    lane_change->set_pre_lane_id(pre_id);
    lane_change->set_pre_lane_order(pre_order);
    lane_change->set_target_lane_id(target_id);
    lane_change->set_target_lane_order(target_order);
  }

  static ActionSequence MakeSequence(EudmLatAction lat, EudmLonAction lon,
                                     const std::string& lane_id) {
    ActionSequence sequence;
    sequence.set_target_lane_id(lane_id);
    sequence.set_main_lat_action(lat);
    sequence.set_main_lon_action(lon);
    for (int i = 0; i < 4; ++i) {
      auto* action = sequence.add_dcp_actions();
      action->set_lat_action(lat);
      action->set_lon_action(lon);
      // Layer 0 is the ongoing action and is not simulated.
      action->set_during_time(i == 0 ? 0.0 : 2.0);
    }
    return sequence;
  }

  static bool HasLat(const EudmData& data, EudmLatAction lat) {
    for (const auto& sequence : data.action_sequences()) {
      for (const auto& action : sequence.dcp_actions()) {
        if (action.lat_action() == lat) {
          return true;
        }
      }
    }
    return false;
  }

  static bool ScenarioHasObstacle(const EudmData& data, const std::string& id) {
    for (const auto& scenario : data.key_scenarios()) {
      for (const auto& obstacle : scenario.key_obstacles()) {
        if (obstacle.id() == id) {
          return true;
        }
      }
    }
    return false;
  }

  // Laterally offset the leader reference line ("9999") in place. Call after
  // the last Build() (PrimeSpeed/UsePlatoon rebuild and would wipe it). Used
  // to satisfy the borrow premise of 0f96e6ea: the leader line must fully
  // bypass the borrow target, so tests shift it onto the neighbour corridor
  // while the target stays in the ego lane. Positive lateral is left.
  static void ShiftLeaderLine(BScene* scene, double lateral) {
    auto info = scene->Line("9999");
    if (info == nullptr) {
      return;
    }
    auto pts = BScene::MutableLine(info)->reference_points();
    for (auto& pt : pts) {
      const double theta = pt.theta();
      pt.set_x(pt.x() - lateral * std::sin(theta));
      pt.set_y(pt.y() + lateral * std::cos(theta));
    }
    BScene::MutableLine(info)->set_path_points(pts);
  }
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_E2_SCENE_H_
