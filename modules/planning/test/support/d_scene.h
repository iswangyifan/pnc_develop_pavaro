#ifndef PLANNING_TEST_SUPPORT_D_SCENE_H_
#define PLANNING_TEST_SUPPORT_D_SCENE_H_

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {
namespace test {

// LocalView edit helpers shared by the scenario / platoon / pattern tests.
// Vehicle frame: x forward, y left.
class DScene {
 public:
  static void SetEgoSpeed(LocalView* view, double speed) {
    view->localization->mutable_linear_velocity()->set_x(speed);
    view->chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
  }

  static void SetHnp(LocalView* view, pnc::HNPStatus::Status status) {
    view->HNP_status->set_status(status);
  }

  static void SetPlatoon(LocalView* view, pnc::PlatoonState::State state,
                         int vehicle_pos) {
    view->platoon_state->set_state(state);
    view->platoon_state->set_vehicle_pos(vehicle_pos);
  }

  // Free vehicle without any platoon: autonomy pattern, no leader.
  static void DropLeader(LocalView* view) {
    SetPlatoon(view, pnc::PlatoonState::OFF, 0);
    view->lead_vehicles->clear_lead_vehicles();
  }

  static void SetTollGate(LocalView* view, int visible, int raised) {
    auto* gate = view->toll_access->mutable_toll_gate_status();
    gate->set_barrier_arm_visible(visible);
    gate->set_barrier_arm_raised(raised);
  }

  // Stop line road mark (type 301) at (x, y) of the vehicle frame.
  static void AddTollStopLine(LocalView* view, double x, double y) {
    auto* lane = view->em_lanes->add_lane_info();
    auto* mark = lane->mutable_road_mark();
    mark->set_roadmark_id(9000 + view->em_lanes->lane_info_size());
    mark->set_roadmark_type(301);
    mark->mutable_mark_center()->set_x(x);
    mark->mutable_mark_center()->set_y(y);
  }

  // Moving vehicle with a straight 8 s prediction (0.5 s step).
  static pnc::PredictionObstacle* AddVehicle(
      LocalView* view, int id, double x, double y, double heading, double speed,
      double length = 4.5, double width = 1.9,
      pnc::PerceptionObstacle::SubType sub_type = pnc::PerceptionObstacle::ST_CAR) {
    auto* obs = view->prediction_obstacles->add_prediction_obstacle();
    auto* perception = obs->mutable_perception_obstacle();
    perception->set_id(id);
    perception->mutable_position()->set_x(x);
    perception->mutable_position()->set_y(y);
    perception->set_heading(heading);
    perception->mutable_velocity()->set_x(speed * std::cos(heading));
    perception->mutable_velocity()->set_y(speed * std::sin(heading));
    perception->set_length(length);
    perception->set_width(width);
    perception->set_height(2.0);
    perception->set_type(pnc::PerceptionObstacle::VEHICLE);
    perception->set_sub_type(sub_type);
    perception->set_is_debug_obstacle(1);
    perception->set_tracking_time(5.0);
    obs->set_is_static(speed < 0.2);
    auto* trajectory = obs->add_prediction_trajectory();
    trajectory->set_probability(1.0);
    trajectory->set_maneuver_type(1);
    for (int i = 0; i <= 16; ++i) {
      const double t = 0.5 * i;
      auto* point = trajectory->mutable_trajectory()->add_trajectory_point();
      point->mutable_path_point()->set_x(x + speed * std::cos(heading) * t);
      point->mutable_path_point()->set_y(y + speed * std::sin(heading) * t);
      point->mutable_path_point()->set_theta(heading);
      point->set_v(speed);
      point->set_relative_time(t);
    }
    return obs;
  }

  // Drops every non-OCC obstacle (polygon-only ones keep id -1).
  static void ClearVehicles(LocalView* view) {
    auto* all = view->prediction_obstacles->mutable_prediction_obstacle();
    for (int i = all->size() - 1; i >= 0; --i) {
      if (all->Get(i).perception_obstacle().id() != -1) {
        all->DeleteSubrange(i, 1);
      }
    }
  }

  // Scenario / stage / pattern of a published trajectory.
  struct Phase {
    int scenario = -1;
    int stage = -1;
    int pattern = -1;
  };
  static Phase PhaseOf(const ADCTrajectory& traj) {
    Phase phase;
    phase.scenario = traj.scenario_status().scenario_type();
    phase.stage = traj.scenario_status().stage_type();
    phase.pattern = traj.platooning_status().pattern_type();
    return phase;
  }

  // Per-frame phases of a replay run.
  class Trace {
   public:
    void Add(const ADCTrajectory& traj) { phases_.push_back(PhaseOf(traj)); }
    size_t size() const { return phases_.size(); }
    const Phase& at(size_t frame) const { return phases_.at(frame); }
    int ScenarioAt(size_t frame) const { return at(frame).scenario; }
    int StageAt(size_t frame) const { return at(frame).stage; }
    // First frame at or after `from` with the scenario, -1 if none.
    int FirstScenario(int scenario, size_t from = 0) const {
      for (size_t i = from; i < phases_.size(); ++i) {
        if (phases_[i].scenario == scenario) return static_cast<int>(i);
      }
      return -1;
    }
    int FirstStage(int stage, size_t from = 0) const {
      for (size_t i = from; i < phases_.size(); ++i) {
        if (phases_[i].stage == stage) return static_cast<int>(i);
      }
      return -1;
    }
    // True when every frame in [begin, end) is in the scenario.
    bool AllScenario(int scenario, size_t begin, size_t end) const {
      for (size_t i = begin; i < end && i < phases_.size(); ++i) {
        if (phases_[i].scenario != scenario) return false;
      }
      return true;
    }
    std::string Summary() const {
      std::string out;
      int last_sc = -2, last_st = -2, last_pat = -2;
      for (size_t i = 0; i < phases_.size(); ++i) {
        const auto& ph = phases_[i];
        if (ph.scenario != last_sc || ph.stage != last_st || ph.pattern != last_pat) {
          out += "[f" + std::to_string(i) + " sc" + std::to_string(ph.scenario) +
                 " st" + std::to_string(ph.stage) + " pat" +
                 std::to_string(ph.pattern) + "] ";
          last_sc = ph.scenario;
          last_st = ph.stage;
          last_pat = ph.pattern;
        }
      }
      return out;
    }

   private:
    std::vector<Phase> phases_;
  };
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_D_SCENE_H_
