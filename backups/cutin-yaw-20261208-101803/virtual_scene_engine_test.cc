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
  return 0;
}
