/******************************************************************************
 * Standalone virtual-scene component.
 *
 * 把 Safety Guardian 的 virtual_scene 引擎独立出来：不依赖 SG 守护逻辑/世界模型，
 * 自己订阅自车定位/底盘，加载虚拟场景库(pb.txt)，按触发器逐帧生成虚拟 prediction
 * 目标并发布到 /pnc/safety/virtual_scene/prediction。可挂进任意仿真 DAG。
 *
 * 复用现有引擎/发布源（modules/safety_guardian/virtual_scene/），SG 节点零改动。
 * 本组件当前只发布虚拟目标（供查看/后续合并进 Planning）；merge 接线为后续增量。
 *****************************************************************************/
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>

#include "glog/logging.h"
#include "pavaro/component/component.h"
#include "pavaro/executor/timer.h"

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/time/time.h"
#include "virtual_scene/virtual_scene_engine.h"
#include "virtual_scene/virtual_scene_publish.h"

namespace deepway {
namespace virtual_scene_standalone {

using ::deepway::safety_guardian::FillVirtualPredictionMsg;
using ::deepway::safety_guardian::VirtualSceneEgoInput;
using ::deepway::safety_guardian::VirtualSceneEngine;
using ::deepway::safety_guardian::VirtualSceneLibrary;
using ::deepway::safety_guardian::VirtualSceneTrigger;

class VirtualSceneStandaloneComponent
    : public apollo::os::computing::Component<> {
 public:
  bool Init(const std::string&) {
    const std::string config_base = _node->config();
    std::string library_path =
        config_base + "virtual_scene_standalone/virtual_scene_library.pb.txt";
    if (const char* env = std::getenv("VIRTUAL_SCENE_LIBRARY");
        env != nullptr && env[0] != '\0') {
      library_path = env;
    }
    int32_t scenario_id = 1;
    if (const char* env = std::getenv("VIRTUAL_SCENE_SCENARIO_ID");
        env != nullptr && env[0] != '\0') {
      scenario_id = std::atoi(env);
    }
    double delay_sec = 2.0;
    if (const char* env = std::getenv("VIRTUAL_SCENE_DELAY_SEC");
        env != nullptr && env[0] != '\0') {
      delay_sec = std::atof(env);
    }

    if (!::deepway::pnc::File::GetProtoConfig(library_path, &library_)) {
      AERROR << "virtual_scene_standalone: failed to load library " << library_path;
      return false;
    }
    std::string error;
    if (!engine_.Init(library_, scenario_id, VirtualSceneTrigger::ON_TIME,
                      delay_sec, &error)) {
      AERROR << "virtual_scene_standalone: engine init failed: " << error;
      return false;
    }
    AINFO << "virtual_scene_standalone init ok library=" << library_path
          << " scenario_id=" << scenario_id << " trigger=ON_TIME delay_sec="
          << delay_sec;

    loc_sub_ = _node->CreateSubscriber<localization_msgs::msg::LocalizeOutput>(
        "/localization/output",
        [this](const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          loc_ = *msg;
          has_loc_ = true;
        });
    chassis_sub_ = _node->CreateSubscriber<chassis_msgs::msg::ChassisInfo>(
        "/data_interface/chassis/chassis_info",
        [this](const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          chassis_ = *msg;
          has_chassis_ = true;
        });
    pub_ = _node->CreatePublisher<perception_em_msgs::msg::PredictionObstacles>(
        "/pnc/safety/virtual_scene/prediction");

    auto* timer = ::apollo::os::computing::Timer::Instance();
    auto task = timer->AddTask([this] { Tick(); }, _node,
                               std::chrono::milliseconds(100));
    if (task == nullptr) {
      AERROR << "virtual_scene_standalone: add timer task failed";
      return false;
    }
    task->set_name("virtual_scene_standalone");
    timer_id_ = task->id();
    return true;
  }

  ~VirtualSceneStandaloneComponent() override {
    if (timer_id_ != 0) {
      ::apollo::os::computing::Timer::Instance()->RemoveTask(timer_id_);
    }
  }

 private:
  void Tick() {
    VirtualSceneEgoInput ego;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_loc_ && loc_.has_local_localize_result()) {
        const auto& result = loc_.local_localize_result();
        ego.loc_valid = true;
        ego.world_x = result.position().x();
        ego.world_y = result.position().y();
        ego.world_heading = result.euler_ypr().x();
        ego.timestamp_sec = loc_.common_header().timestamp_sec();
      }
      if (has_chassis_ && chassis_.has_speed()) {
        ego.speed_mps = chassis_.speed();
      }
      ego.hazard_on = false;  // 独立仿真默认 ON_TIME 触发，不依赖双闪
    }
    if (!(ego.timestamp_sec > 0.0)) {
      ego.timestamp_sec = ::deepway::pnc::Time::NowInSeconds();
    }

    const auto tick = engine_.Tick(ego);
    auto msg = std::make_shared<perception_em_msgs::msg::PredictionObstacles>();
    FillVirtualPredictionMsg(tick, seq_++, msg.get(), "virtual_scene_standalone");
    pub_->Publish(msg);

    if (seq_ % 50 == 0) {
      AINFO << "virtual_scene_standalone seq=" << seq_
            << " running=" << tick.running
            << " scenario=" << tick.scenario_id
            << " obstacles=" << tick.prediction.prediction_obstacle_size()
            << " ego_speed=" << ego.speed_mps
            << " has_loc=" << has_loc_ << " has_chassis=" << has_chassis_
            << " loc_valid=" << ego.loc_valid
            << " ts=" << ego.timestamp_sec;
    }
  }

  VirtualSceneLibrary library_;
  VirtualSceneEngine engine_;
  std::mutex mutex_;
  localization_msgs::msg::LocalizeOutput loc_;
  chassis_msgs::msg::ChassisInfo chassis_;
  bool has_loc_ = false;
  bool has_chassis_ = false;
  uint32_t seq_ = 0;
  uint64_t timer_id_ = 0;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> loc_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>> chassis_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<perception_em_msgs::msg::PredictionObstacles>> pub_;
};

APOLLO_REGISTER_COMPONENT(VirtualSceneStandaloneComponent)

}  // namespace virtual_scene_standalone
}  // namespace deepway
