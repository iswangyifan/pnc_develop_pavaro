// 引擎级独立验证：加载场景库→Init(ON_TIME)→随自车运动 Tick→断言生成虚拟目标。
// 不依赖 pavaro 运行时/SG，证明 virtual_scene 引擎可独立工作。
#include <cmath>
#include <iostream>
#include <string>

#include "glog/logging.h"
#include "common/file/file.h"
#include "virtual_scene/virtual_scene_engine.h"

using ::deepway::safety_guardian::VirtualSceneEgoInput;
using ::deepway::safety_guardian::VirtualSceneEngine;
using ::deepway::safety_guardian::VirtualSceneLibrary;
using ::deepway::safety_guardian::VirtualSceneTrigger;

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  const std::string lib_path =
      argc > 1 ? argv[1] : "conf/virtual_scene_library.pb.txt";
  VirtualSceneLibrary library;
  if (!::deepway::pnc::File::GetProtoConfig(lib_path, &library)) {
    std::cerr << "FAIL: load library " << lib_path << "\n";
    return 1;
  }
  VirtualSceneEngine engine;
  std::string err;
  if (!engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.5, &err)) {
    std::cerr << "FAIL: engine init " << err << "\n";
    return 1;
  }
  int ticks_with_obs = 0, max_obs = 0;
  bool running_seen = false;
  const double t0 = 1000.0;
  for (int i = 0; i < 150; ++i) {
    VirtualSceneEgoInput ego;
    ego.loc_valid = true;
    ego.timestamp_sec = t0 + i * 0.1;
    ego.world_x = 100.0 + 15.0 * (i * 0.1);
    ego.world_y = 0.0;
    ego.world_heading = 0.0;
    ego.speed_mps = 15.0;
    ego.hazard_on = false;
    const auto tick = engine.Tick(ego);
    if (tick.running) running_seen = true;
    const int n = tick.prediction.prediction_obstacle_size();
    if (n > max_obs) max_obs = n;
    if (n > 0 && ++ticks_with_obs == 1) {
      const auto& obs = tick.prediction.prediction_obstacle(0).perception_obstacle();
      std::cout << "first obstacle id=" << obs.id()
                << " pos=(" << obs.position().x() << "," << obs.position().y() << ")"
                << " len=" << obs.length()
                << " is_debug=" << obs.is_debug_obstacle() << "\n";
    }
  }
  std::cout << "running_seen=" << running_seen
            << " ticks_with_obs=" << ticks_with_obs
            << " max_obs=" << max_obs << "\n";
  if (!running_seen || max_obs < 1) {
    std::cerr << "FAIL: engine did not spawn virtual obstacles\n";
    return 2;
  }
  std::cout << "PASS: standalone virtual_scene engine spawns obstacles independently\n";

  // 阶段二：CUT_IN 航向跟随瞬时速度方向——横移中段带转向偏航，巡航与切入结束后回原航向。
  VirtualSceneLibrary cut_lib;
  auto* scene = cut_lib.add_scenario();
  scene->set_id(901);
  scene->set_name("cut_in_yaw");
  auto* obj = scene->add_object();
  obj->set_id(1);
  obj->mutable_spawn()->set_x_m(45.0);
  obj->mutable_spawn()->set_y_m(3.4);
  obj->mutable_speed()->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::ABSOLUTE);
  obj->mutable_speed()->set_absolute_mps(13.889);
  auto* cruise = obj->add_action();
  cruise->set_type(::deepway::safety_guardian::VirtualSceneMotion::CRUISE);
  cruise->set_duration_sec(5.0);
  cruise->mutable_speed()->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::ABSOLUTE);
  cruise->mutable_speed()->set_absolute_mps(13.889);
  auto* cut = obj->add_action();
  cut->set_type(::deepway::safety_guardian::VirtualSceneMotion::CUT_IN);
  cut->set_duration_sec(3.4);
  cut->set_target_y_m(0.0);
  auto* acc = obj->add_action();
  acc->set_type(::deepway::safety_guardian::VirtualSceneMotion::ACCELERATE);
  acc->set_duration_sec(11.6);
  acc->set_accel_mps2(1.0);
  acc->set_target_speed_mps(16.667);
  obj->set_lifetime_sec(25.0);
  VirtualSceneEngine cut_engine;
  if (!cut_engine.Init(cut_lib, 901, VirtualSceneTrigger::ON_TIME, 0.0, &err)) {
    std::cerr << "FAIL: cut-in engine init " << err << "\n";
    return 3;
  }
  double heading_cruise = 0, heading_mid = 0, heading_after = 0;
  bool seen_cruise = false, seen_mid = false, seen_after = false;
  for (int i = 0; i <= 200; ++i) {
    const double t = i * 0.1;
    VirtualSceneEgoInput ego;
    ego.loc_valid = true;
    ego.timestamp_sec = t0 + t;
    ego.world_x = 100.0 + 16.667 * t;
    ego.world_y = 0.0;
    ego.world_heading = 0.0;
    ego.speed_mps = 16.667;
    ego.hazard_on = false;
    const auto tick = cut_engine.Tick(ego);
    if (tick.prediction.prediction_obstacle_size() < 1) continue;
    const auto& obs = tick.prediction.prediction_obstacle(0).perception_obstacle();
    if (std::fabs(t - 2.0) < 0.05) { heading_cruise = obs.heading(); seen_cruise = true; }
    if (std::fabs(t - 6.7) < 0.05) { heading_mid = obs.heading(); seen_mid = true; }
    if (std::fabs(t - 10.0) < 0.05) { heading_after = obs.heading(); seen_after = true; }
  }
  if (!seen_cruise || !seen_mid || !seen_after) {
    std::cerr << "FAIL: cut-in phases not observed\n";
    return 3;
  }
  if (std::fabs(heading_cruise) > 1e-6 || std::fabs(heading_after) > 1e-3 ||
      std::fabs(heading_mid) < 0.05) {
    std::cerr << "FAIL: cut-in yaw cruise=" << heading_cruise << " mid=" << heading_mid
              << " after=" << heading_after << "\n";
    return 3;
  }
  std::cout << "PASS: cut-in yaw follows velocity cruise=" << heading_cruise
            << " mid=" << heading_mid << " after=" << heading_after << "\n";
  return 0;
}
