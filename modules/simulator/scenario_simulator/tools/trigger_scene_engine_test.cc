// TriggerSceneEngine 引擎级验证（无需 pavaro 运行时）：
// 1) 无触发器场景库：新旧引擎逐帧输出字节级一致（提取重构+新引擎向后兼容证明）
// 2) 圆形触发器语义：待命巡航/静止、进入边沿、固定/跟随圆心、主体过滤、
//    一次锁存、repeat 再武装、校验拒绝、事件记录
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "glog/logging.h"
#include "common/file/file.h"
#include "trigger_scene_engine.h"
#include "virtual_scene/virtual_scene_engine.h"

using ::deepway::safety_guardian::VirtualSceneEgoInput;
using ::deepway::safety_guardian::VirtualSceneEngine;
using ::deepway::safety_guardian::VirtualSceneLibrary;
using ::deepway::safety_guardian::VirtualSceneTrigger;
using ::deepway::safety_guardian::VirtualSceneCircleTrigger;
using ::deepway::simulator::TriggerSceneEngine;

int g_failures = 0;

void ExpectTrue(bool cond, const std::string& msg) {
  if (!cond) {
    ++g_failures;
    std::cerr << "[FAILED] " << msg << std::endl;
  }
}
void ExpectNear(double a, double b, double tol, const std::string& msg) {
  if (!std::isfinite(a) || std::fabs(a - b) > tol) {
    ++g_failures;
    std::cerr << "[FAILED] " << msg << ": actual=" << a << " expected=" << b
              << std::endl;
  }
}

VirtualSceneEgoInput Ego(double t, double x, double v, double heading = 0.0) {
  VirtualSceneEgoInput ego;
  ego.loc_valid = true;
  ego.timestamp_sec = 1000.0 + t;
  ego.world_x = x;
  ego.world_y = 0.0;
  ego.world_heading = heading;
  ego.speed_mps = v;
  ego.hazard_on = false;
  return ego;
}

// 在场景里加一个目标：出生 (x,y)，第一段动作 type/duration，速度模式。
::deepway::safety_guardian::VirtualSceneObject* AddObject(
    ::deepway::safety_guardian::VirtualScene* scene, int id, double x, double y,
    ::deepway::safety_guardian::VirtualSceneMotion::Type type, double duration,
    bool absolute, double speed_value, double target_y = 0.0) {
  auto* object = scene->add_object();
  object->set_id(id);
  object->mutable_shape()->set_kind(::deepway::safety_guardian::VirtualSceneShape::PREDICTION);
  object->mutable_spawn()->set_x_m(x);
  object->mutable_spawn()->set_y_m(y);
  auto* speed = object->mutable_speed();
  if (absolute) {
    speed->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::ABSOLUTE);
    speed->set_absolute_mps(speed_value);
  } else {
    speed->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::EGO_PLUS_DELTA);
    speed->set_delta_mps(speed_value);
  }
  auto* action = object->add_action();
  action->set_type(type);
  action->set_duration_sec(duration);
  action->set_target_y_m(target_y);
  if (absolute) {
    action->mutable_speed()->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::ABSOLUTE);
    action->mutable_speed()->set_absolute_mps(speed_value);
  } else {
    action->mutable_speed()->set_mode(::deepway::safety_guardian::VirtualSceneSpeed::EGO_PLUS_DELTA);
    action->mutable_speed()->set_delta_mps(speed_value);
  }
  object->set_lifetime_sec(60.0);
  return object;
}

using Motion = ::deepway::safety_guardian::VirtualSceneMotion;
using Speed = ::deepway::safety_guardian::VirtualSceneSpeed;
using Trigger = VirtualSceneCircleTrigger;

// ---- 1) 新旧引擎字节级对拍 ----
void TestLegacyEquivalence(const std::string& lib_path) {
  VirtualSceneLibrary library;
  if (!::deepway::pnc::File::GetProtoConfig(lib_path, &library)) {
    std::cerr << "[SKIP] 无法加载对拍库 " << lib_path << std::endl;
    return;
  }
  for (const auto& scene : library.scenario()) {
    VirtualSceneEngine old_engine;
    TriggerSceneEngine new_engine;
    std::string err;
    ExpectTrue(old_engine.Init(library, scene.id(), VirtualSceneTrigger::ON_TIME, 0.0, &err),
               "旧引擎 Init " + std::to_string(scene.id()) + " " + err);
    ExpectTrue(new_engine.Init(library, scene.id(), VirtualSceneTrigger::ON_TIME, 0.0, &err),
               "新引擎 Init " + std::to_string(scene.id()) + " " + err);
    for (int i = 0; i < 300; ++i) {
      const double t = i * 0.1;
      // 加速 + 弯道自车，覆盖坐标变换
      const double v = 8.0 + 0.05 * t;
      const double x = 8.0 * t + 0.025 * t * t;
      const auto ego = Ego(t, x, v, 0.02 * t);
      const auto old_tick = old_engine.Tick(ego);
      const auto new_tick = new_engine.Tick(ego);
      ExpectTrue(old_tick.running == new_tick.running,
                 "running 不一致 scene=" + std::to_string(scene.id()) + " t=" + std::to_string(t));
      ExpectTrue(old_tick.prediction.SerializeAsString() ==
                     new_tick.prediction.SerializeAsString(),
                 "prediction 字节级不一致 scene=" + std::to_string(scene.id()) +
                     " t=" + std::to_string(t));
      if (g_failures > 0) return;
    }
  }
  std::cout << "[OK] 旧/新引擎对拍一致（库: " << lib_path << "）" << std::endl;
}

// 合成库：覆盖全部动作类型与坐标系
void TestSyntheticEquivalence() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("synthetic");
  AddObject(scene, 1, 40, 3.5, Motion::CUT_IN, 3.0, false, 0.0, 0.0);
  AddObject(scene, 2, 60, -3.5, Motion::DECELERATE, 4.0, false, 2.0);
  AddObject(scene, 3, 80, 3.5, Motion::MOVE_TO, 3.0, true, 10.0, 0.0);
  auto* obj4 = AddObject(scene, 4, 100, -3.5, Motion::STATIC_WORLD, 2.0, true, 0.0);
  obj4->mutable_action(0)->set_frame(Motion::WORLD);
  auto* obj5 = AddObject(scene, 5, 120, 3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 12.0);
  obj5->mutable_action(0)->set_frame(Motion::WORLD);
  auto* extra = obj5->add_action();
  extra->set_type(Motion::CUT_OUT);
  extra->set_duration_sec(2.0);
  extra->set_target_y_m(7.0);
  auto* obj6 = AddObject(scene, 6, 140, -3.5, Motion::ACCELERATE, 3.0, false, 0.0);
  obj6->mutable_action(0)->set_accel_mps2(2.0);
  obj6->mutable_action(0)->set_target_speed_mps(20.0);
  obj6->set_is_static(false);
  VirtualSceneEngine old_engine;
  TriggerSceneEngine new_engine;
  std::string err;
  ExpectTrue(old_engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "synthetic old init");
  ExpectTrue(new_engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "synthetic new init");
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    const auto ego = Ego(t, 10.0 * t, 10.0);
    const auto a = old_engine.Tick(ego);
    const auto b = new_engine.Tick(ego);
    ExpectTrue(a.prediction.SerializeAsString() == b.prediction.SerializeAsString(),
               "synthetic 字节级不一致 t=" + std::to_string(t));
    if (g_failures > 0) return;
  }
  std::cout << "[OK] 合成库对拍一致（全动作类型）" << std::endl;
}

// ---- 2) 触发器语义 ----

// 取某 id 目标的输出（世界坐标 = 自车锚点 ⊕ 车体系输出）
bool FindObs(const ::deepway::safety_guardian::VirtualSceneTick& tick, int id,
             double* wx, double* wy, double* speed) {
  const auto& anchor = tick.prediction.localization_pose();
  const double c = std::cos(anchor.theta()), s = std::sin(anchor.theta());
  for (const auto& po : tick.prediction.prediction_obstacle()) {
    const auto& obs = po.perception_obstacle();
    if (obs.id() != id) continue;
    *wx = anchor.x() + c * obs.position().x() - s * obs.position().y();
    *wy = anchor.y() + s * obs.position().x() + c * obs.position().y();
    *speed = std::hypot(obs.velocity().x(), obs.velocity().y());
    return true;
  }
  return false;
}

// T1 巡航待命 + 固定圆 + 自车主体：ego 进圆才启动 CUT_IN
void TestCruiseWaitFixedCircle() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CUT_IN, 3.0, false, 0.0, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(100.0);
  trigger->set_center_y_m(0.0);
  trigger->set_radius_m(30.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T1 init " + err);
  double fire_t = -1.0;
  for (int i = 0; i < 150; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    const bool exists = FindObs(tick, 1, &wx, &wy, &sp);
    // 触发(7s)+CUT_IN(3s)=10s 动作结束，一次锁存按规则回收
    ExpectTrue(t < 10.05 ? exists : !exists,
               "T1 目标存在性 t=" + std::to_string(t));
    if (!exists) continue;
    if (t < 6.95) {
      ExpectNear(wx, 40.0 + 10.0 * t, 0.05, "T1 待命巡航 x");
      ExpectNear(wy, 3.5, 1e-6, "T1 待命不横移");
      ExpectNear(sp, 10.0, 0.05, "T1 待命速度=自车速度");
    }
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "fire") fire_t = event.timestamp_sec - 1000.0;
    }
    if (std::fabs(t - 8.5) < 1e-6) {
      // 触发后 1.5s（CUT_IN 3s 的中点，smoothstep=0.5）
      ExpectNear(wy, 1.75, 0.05, "T1 触发后切入中点横移");
    }
  }
  ExpectNear(fire_t, 7.0, 0.11, "T1 触发时刻=ego 进圆(x=70)");
  std::cout << "[OK] T1 巡航待命+固定圆 fire_t=" << fire_t << std::endl;
}

// T2 静止待命：触发前冻结出生点、速度 0
void TestStaticWait() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 5.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(100.0);
  trigger->set_radius_m(30.0);
  trigger->set_wait_mode(VirtualSceneCircleTrigger::STATIC);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T2 init");
  for (int i = 0; i < 120; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    const bool exists = FindObs(tick, 1, &wx, &wy, &sp);
    // 触发(7s)+动作(2s)=9s 回收
    ExpectTrue(t < 9.05 ? exists : !exists, "T2 目标存在性 t=" + std::to_string(t));
    if (!exists) continue;
    if (t < 6.95) {
      ExpectNear(wx, 40.0, 1e-6, "T2 静止待命 x 冻结");
      ExpectNear(sp, 0.0, 1e-6, "T2 静止待命速度 0");
      ExpectTrue(tick.prediction.prediction_obstacle(0).is_static(), "T2 is_static");
    }
    if (std::fabs(t - 9.0) < 1e-6) {
      // 触发(t=7)后 2s：ABSOLUTE 5m/s 前进 10m
      ExpectNear(wx, 50.0, 0.2, "T2 触发后按动作线速度前进");
    }
  }
  std::cout << "[OK] T2 静止待命" << std::endl;
}

// T3 跟随自身圆 + 自车主体 = 距离触发
void TestFollowSelf() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 60, 0.0, Motion::CONSTANT_VELOCITY, 2.0, true, 5.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_follow_object_id(-1);
  trigger->set_radius_m(20.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T3 init");
  double fire_t = -1.0;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "fire") fire_t = event.timestamp_sec - 1000.0;
    }
    if (fire_t < 0 && t > 1.0) {
      double wx = 0, wy = 0, sp = 0;
      ExpectTrue(FindObs(tick, 1, &wx, &wy, &sp), "T3 目标存在");
      ExpectTrue(std::hypot(wx - 10.0 * t, wy) > 20.0 - 1e-6, "T3 未进圆不触发");
    }
  }
  // 目标 5m/s、自车 10m/s，初始距 60 → 间距 60-5t=20 → t=8
  ExpectNear(fire_t, 8.0, 0.11, "T3 距离触发时刻");
  std::cout << "[OK] T3 跟随自身 fire_t=" << fire_t << std::endl;
}

// T4 指定目标主体 + T5 任意目标主体
void TestSubjectObjectAndAny(bool any) {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
  AddObject(scene, 2, 100, -3.5, Motion::CONSTANT_VELOCITY, 20.0, true, 10.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(150.0);
  trigger->set_center_y_m(-3.5);
  trigger->set_radius_m(10.0);
  if (any) {
    trigger->set_subject(VirtualSceneCircleTrigger::ANY_OBJECT);
  } else {
    trigger->set_subject(VirtualSceneCircleTrigger::OBJECT);
    trigger->set_subject_object_id(2);
  }
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T4/5 init");
  double fire_t = -1.0;
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.1;
    engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "fire") fire_t = event.timestamp_sec - 1000.0;
    }
  }
  // 目标2 世界 x=100+10t，进圆(150±10) → t=4
  ExpectNear(fire_t, 4.0, 0.11, any ? "T5 任意主体触发" : "T4 指定主体触发");
  std::cout << "[OK] " << (any ? "T5" : "T4") << " fire_t=" << fire_t << std::endl;
}

// T5b 任意主体排除自身：只有触发器目标自己穿过圆 → 不触发
void TestAnyExcludesSelf() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 0.0, Motion::CONSTANT_VELOCITY, 30.0, false, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(150.0);
  trigger->set_radius_m(10.0);
  trigger->set_subject(VirtualSceneCircleTrigger::ANY_OBJECT);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T5b init");
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    engine.Tick(Ego(t, 10.0 * t, 10.0));
    ExpectTrue(engine.TakeEvents().empty(), "T5b 自身进圆不触发");
  }
  std::cout << "[OK] T5b 任意主体排除自身" << std::endl;
}

// T6 一次锁存：动作结束回收，不再触发
void TestOnceLatch() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 1.0, false, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(100.0);
  trigger->set_radius_m(30.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T6 init");
  int fires = 0;
  bool removed = false;
  for (int i = 0; i < 150; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "fire") ++fires;
    }
    if (t > 9.0) {
      double wx = 0, wy = 0, sp = 0;
      if (!FindObs(tick, 1, &wx, &wy, &sp)) removed = true;
    }
  }
  ExpectTrue(fires == 1, "T6 只触发一次");
  ExpectTrue(removed, "T6 动作结束回收");
  std::cout << "[OK] T6 一次锁存" << std::endl;
}

// T7 repeat：出圆再进圆再次触发；再武装事件记录
void TestRepeat() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 1.0, true, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(0.0);
  trigger->set_radius_m(30.0);
  trigger->set_repeat(true);
  trigger->set_wait_mode(VirtualSceneCircleTrigger::STATIC);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T7 init");
  int fires = 0, rearms = 0;
  // ego: 0→40m (t 0..4)，停 1s，退回 0 (t 5..9)，再前进 (t 9..13)
  for (int i = 0; i < 140; ++i) {
    const double t = i * 0.1;
    double x = 0.0;
    if (t <= 4.0) x = 10.0 * t;
    else if (t <= 5.0) x = 40.0;
    else if (t <= 9.0) x = 40.0 - 10.0 * (t - 5.0);
    else x = 10.0 * (t - 9.0);
    const double v = (t > 5.0 && t <= 9.0) ? -10.0 : 10.0;
    engine.Tick(Ego(t, x, std::fabs(v)));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "fire") ++fires;
      if (event.kind == "rearm") ++rearms;
    }
  }
  // 首帧即在圆内 → t≈0.1 首次触发；1s 动作结束再武装（ego 仍在圆内，不立即再触发）；
  // ego 出圆(x>30, t≈3.1)再进圆(t≈7.0 退回 x<30) → 第二次触发
  ExpectTrue(fires == 2, "T7 两次触发 fires=" + std::to_string(fires));
  ExpectTrue(rearms >= 1, "T7 再武装事件");
  std::cout << "[OK] T7 repeat fires=" << fires << " rearms=" << rearms << std::endl;
}

// T8 校验拒绝
void TestValidation() {
  auto make = [](double radius, int follow, int subject_id,
                 VirtualSceneCircleTrigger::Subject subject) {
    VirtualSceneLibrary library;
    auto* scene = library.add_scenario();
    scene->set_id(1);
    auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
    auto* trigger = obj->mutable_circle_trigger();
    trigger->set_radius_m(radius);
    trigger->set_follow_object_id(follow);
    trigger->set_subject(subject);
    trigger->set_subject_object_id(subject_id);
    return library;
  };
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(!engine.Init(make(0.0, 0, 0, VirtualSceneCircleTrigger::EGO), 1,
                          VirtualSceneTrigger::ON_TIME, 0.0, &err), "T8 半径0拒绝");
  ExpectTrue(!engine.Init(make(30.0, 999, 0, VirtualSceneCircleTrigger::EGO), 1,
                          VirtualSceneTrigger::ON_TIME, 0.0, &err), "T8 跟随不存在拒绝");
  ExpectTrue(!engine.Init(make(30.0, 0, 1, VirtualSceneCircleTrigger::OBJECT), 1,
                          VirtualSceneTrigger::ON_TIME, 0.0, &err), "T8 主体=自身拒绝");
  ExpectTrue(!engine.Init(make(30.0, 0, 999, VirtualSceneCircleTrigger::OBJECT), 1,
                          VirtualSceneTrigger::ON_TIME, 0.0, &err), "T8 主体不存在拒绝");
  ExpectTrue(engine.Init(make(30.0, -1, 0, VirtualSceneCircleTrigger::EGO), 1,
                         VirtualSceneTrigger::ON_TIME, 0.0, &err), "T8 跟随自身合法");
  std::cout << "[OK] T8 校验" << std::endl;
}

// T9 状态查询 + 混合场景（无触发器目标立即执行）
void TestStatusAndMixed() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(100.0);
  trigger->set_radius_m(30.0);
  AddObject(scene, 2, 60, -3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T9 init");
  engine.Tick(Ego(0.0, 0.0, 10.0));
  auto status = engine.TriggerStatus();
  ExpectTrue(status.size() == 1 && status[0].waiting && !status[0].fired, "T9 待命状态");
  const auto tick = engine.Tick(Ego(0.1, 1.0, 10.0));
  double wx = 0, wy = 0, sp = 0;
  ExpectTrue(FindObs(tick, 2, &wx, &wy, &sp), "T9 无触发器目标立即存在");
  ExpectNear(wx, 60.0 + 10.0 * 0.1, 0.05, "T9 无触发器目标立即执行");
  // 跑到 t=8.0：已触发(7s)但尚未回收(9s)，状态应为 fired
  for (int i = 2; i <= 80; ++i) engine.Tick(Ego(i * 0.1, 10.0 * i * 0.1, 10.0));
  status = engine.TriggerStatus();
  ExpectTrue(status.size() == 1 && !status[0].waiting && status[0].fired, "T9 已触发状态");
  std::cout << "[OK] T9 状态与混合场景" << std::endl;
}

// ---- P0 延迟生成 ----

// T10 SPAWN + 场景启动自车系（固定世界点）：触发前不存在，触发时在固定点出现
void TestSpawnFixedWorld() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 5.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(100.0);
  trigger->set_radius_m(30.0);
  trigger->set_effect(VirtualSceneCircleTrigger::SPAWN);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T10 init " + err);
  int spawns = 0;
  for (int i = 0; i < 120; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    const bool exists = FindObs(tick, 1, &wx, &wy, &sp);
    ExpectTrue(t < 6.95 ? !exists : (t < 9.05 ? exists : !exists),
               "T10 存在性 t=" + std::to_string(t));
    if (exists && t > 7.05 && t < 8.95) {
      ExpectNear(wx, 40.0 + 5.0 * (t - 7.0), 0.2, "T10 固定点出现后按动作线走");
      ExpectNear(wy, 3.5, 0.05, "T10 横向");
    }
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "spawn") ++spawns;
    }
  }
  ExpectTrue(spawns == 1, "T10 spawn 事件一次");
  std::cout << "[OK] T10 延迟生成-固定世界点" << std::endl;
}

// T11 SPAWN + 触发时刻自车系（闭环生成）：生成位置随触发时刻自车走
void TestSpawnTriggerEgo() {
  auto run = [](double ego_v, double* spawn_wx, double* spawn_wy, double* fire_t) {
    VirtualSceneLibrary library;
    auto* scene = library.add_scenario();
    scene->set_id(1);
    auto* obj = AddObject(scene, 1, -25, 8.5, Motion::CONSTANT_VELOCITY, 10.0, true, 8.0);
    obj->mutable_action(0)->set_frame(Motion::WORLD);
    auto* trigger = obj->mutable_circle_trigger();
    trigger->set_center_x_m(100.0);
    trigger->set_radius_m(30.0);
    trigger->set_effect(VirtualSceneCircleTrigger::SPAWN);
    trigger->set_spawn_frame(VirtualSceneCircleTrigger::TRIGGER_EGO);
    TriggerSceneEngine engine;
    std::string err;
    ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T11 init");
    *fire_t = -1;
    for (int i = 0; i < 300; ++i) {
      const double t = i * 0.1;
      const auto tick = engine.Tick(Ego(t, ego_v * t, ego_v));
      for (const auto& event : engine.TakeEvents()) {
        if (event.kind == "spawn") *fire_t = event.timestamp_sec - 1000.0;
      }
      if (*fire_t > 0 && std::fabs(t - (*fire_t + 0.5)) < 1e-6) {
        double wx = 0, wy = 0, sp = 0;
        ExpectTrue(FindObs(tick, 1, &wx, &wy, &sp), "T11 生成后存在");
        // 触发时自车在 x=70；生成点 = 自车(-25, +8.5)；再走 0.5s*8=4m
        *spawn_wx = wx;
        *spawn_wy = wy;
      }
    }
  };
  double wx1 = 0, wy1 = 0, ft1 = 0, wx2 = 0, wy2 = 0, ft2 = 0;
  run(10.0, &wx1, &wy1, &ft1);
  run(5.0, &wx2, &wy2, &ft2);
  ExpectNear(ft1, 7.0, 0.11, "T11 快车触发时刻");
  ExpectNear(ft2, 14.0, 0.11, "T11 慢车触发时刻");
  ExpectNear(wx1, 45.0 + 4.0, 0.2, "T11 快车生成点 x");
  ExpectNear(wx2, 45.0 + 4.0, 0.2, "T11 慢车生成点 x（闭环一致）");
  ExpectNear(wy1, 8.5, 0.05, "T11 生成点 y");
  ExpectNear(wy2, 8.5, 0.05, "T11 生成点 y（闭环一致）");
  std::cout << "[OK] T11 延迟生成-触发自车系 ft=" << ft1 << "/" << ft2 << std::endl;
}

// T12 SPAWN + repeat：结束后消失，出圆再进圆重新生成
void TestSpawnRepeat() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, 10, 3.5, Motion::CONSTANT_VELOCITY, 1.0, true, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(0.0);
  trigger->set_radius_m(30.0);
  trigger->set_effect(VirtualSceneCircleTrigger::SPAWN);
  trigger->set_spawn_frame(VirtualSceneCircleTrigger::TRIGGER_EGO);
  trigger->set_repeat(true);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T12 init");
  int spawns = 0, rearms = 0;
  bool absent_mid = false;
  for (int i = 0; i < 140; ++i) {
    const double t = i * 0.1;
    double x = 0.0;
    if (t <= 4.0) x = 10.0 * t;
    else if (t <= 5.0) x = 40.0;
    else if (t <= 9.0) x = 40.0 - 10.0 * (t - 5.0);
    else x = 10.0 * (t - 9.0);
    const auto tick = engine.Tick(Ego(t, x, 10.0));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "spawn") ++spawns;
      if (event.kind == "rearm") ++rearms;
    }
    if (t > 2.0 && t < 3.0) {
      double wx = 0, wy = 0, sp = 0;
      if (!FindObs(tick, 1, &wx, &wy, &sp)) absent_mid = true;
    }
  }
  ExpectTrue(spawns == 2, "T12 两次生成 spawns=" + std::to_string(spawns));
  ExpectTrue(rearms >= 1, "T12 再武装");
  ExpectTrue(absent_mid, "T12 结束后消失");
  std::cout << "[OK] T12 延迟生成-repeat spawns=" << spawns << std::endl;
}

// T13 SPAWN + 相对目标锚点 + 校验
void TestSpawnRelativeAndValidation() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* obj = AddObject(scene, 1, -20, 3.5, Motion::CONSTANT_VELOCITY, 5.0, false, 0.0);
  auto* trigger = obj->mutable_circle_trigger();
  trigger->set_center_x_m(150.0);
  trigger->set_radius_m(30.0);
  trigger->set_effect(VirtualSceneCircleTrigger::SPAWN);
  trigger->set_spawn_frame(VirtualSceneCircleTrigger::RELATIVE_OBJECT);
  trigger->set_spawn_object_id(2);
  AddObject(scene, 2, 100, -3.5, Motion::CONSTANT_VELOCITY, 30.0, false, 0.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T13 init " + err);
  double spawn_wx = 0, spawn_wy = 0;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& event : engine.TakeEvents()) {
      if (event.kind == "spawn" && event.object_id == 1) {
        // 触发 t=12（ego x=120 进圆 150±30）；目标2 世界 x=100+10*12=220
        // 生成点 = 目标2 + (-20, +3.5) = (200, 0)
        double wx = 0, wy = 0, sp = 0;
        if (FindObs(tick, 1, &wx, &wy, &sp)) { spawn_wx = wx; spawn_wy = wy; }
      }
    }
  }
  ExpectNear(spawn_wx, 200.0, 1.0, "T13 相对目标生成 x");
  ExpectNear(spawn_wy, 0.0, 0.2, "T13 相对目标生成 y");
  // 校验
  auto make = [](int follow, int spawn_ref, bool spawn_mode) {
    VirtualSceneLibrary lib;
    auto* sc = lib.add_scenario();
    sc->set_id(1);
    auto* o = AddObject(sc, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
    auto* tr = o->mutable_circle_trigger();
    tr->set_radius_m(30.0);
    tr->set_follow_object_id(follow);
    if (spawn_mode) {
      tr->set_effect(VirtualSceneCircleTrigger::SPAWN);
      tr->set_spawn_frame(VirtualSceneCircleTrigger::RELATIVE_OBJECT);
      tr->set_spawn_object_id(spawn_ref);
    }
    return lib;
  };
  TriggerSceneEngine e2;
  ExpectTrue(!e2.Init(make(-1, 0, true), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err),
             "T13 SPAWN+跟随自身拒绝");
  ExpectTrue(!e2.Init(make(0, 999, true), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err),
             "T13 锚点不存在拒绝");
  ExpectTrue(!e2.Init(make(0, 1, true), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err),
             "T13 锚点=自身拒绝");
  std::cout << "[OK] T13 相对目标生成+校验" << std::endl;
}

// ---- P1 时间触发 / 事件链 ----

// T14 TIME：delay_sec 与 at_sec
void TestTimeTrigger() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* o1 = AddObject(scene, 1, 30, 3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 5.0);
  auto* t1 = o1->mutable_circle_trigger();
  t1->set_condition(VirtualSceneCircleTrigger::TIME);
  t1->set_delay_sec(5.0);
  t1->set_effect(VirtualSceneCircleTrigger::SPAWN);
  auto* o2 = AddObject(scene, 2, 60, -3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 5.0);
  auto* t2 = o2->mutable_circle_trigger();
  t2->set_condition(VirtualSceneCircleTrigger::TIME);
  t2->set_at_sec(8.0);
  t2->set_effect(VirtualSceneCircleTrigger::SPAWN);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T14 init " + err);
  double f1 = -1, f2 = -1;
  for (int i = 0; i < 120; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    ExpectTrue(t < 4.95 ? !FindObs(tick, 1, &wx, &wy, &sp) : true, "T14 delay 前不存在");
    for (const auto& ev : engine.TakeEvents()) {
      if (ev.kind == "spawn" && ev.object_id == 1) f1 = ev.timestamp_sec - 1000.0;
      if (ev.kind == "spawn" && ev.object_id == 2) f2 = ev.timestamp_sec - 1000.0;
    }
  }
  ExpectNear(f1, 5.0, 0.11, "T14 delay_sec=5 触发");
  ExpectNear(f2, 8.0, 0.11, "T14 at_sec=8 触发");
  std::cout << "[OK] T14 时间触发 f1=" << f1 << " f2=" << f2 << std::endl;
}

// T15 AFTER：B 车在 A 车动作线完成 2s 后生成（line_done 事件链）
void TestAfterLineDone() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* a = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 4.0, true, 8.0);
  auto* ta = a->mutable_circle_trigger();
  ta->set_center_x_m(100.0);
  ta->set_radius_m(30.0);
  ta->set_effect(VirtualSceneCircleTrigger::SPAWN);
  auto* b = AddObject(scene, 2, 80, -3.5, Motion::CONSTANT_VELOCITY, 3.0, true, 6.0);
  auto* tb = b->mutable_circle_trigger();
  tb->set_condition(VirtualSceneCircleTrigger::AFTER);
  tb->set_after_object_id(1);
  tb->set_after_kind("line_done");
  tb->set_after_delay_sec(2.0);
  tb->set_effect(VirtualSceneCircleTrigger::SPAWN);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T15 init " + err);
  double fa = -1, fb = -1, ld = -1;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& ev : engine.TakeEvents()) {
      if (ev.kind == "spawn" && ev.object_id == 1) fa = ev.timestamp_sec - 1000.0;
      if (ev.kind == "line_done" && ev.object_id == 1) ld = ev.timestamp_sec - 1000.0;
      if (ev.kind == "spawn" && ev.object_id == 2) fb = ev.timestamp_sec - 1000.0;
    }
    if (t > 12.0 && t < 12.5) {
      double wx = 0, wy = 0, sp = 0;
      ExpectTrue(!FindObs(tick, 2, &wx, &wy, &sp), "T15 line_done+2s 前 B 不存在");
    }
  }
  ExpectNear(fa, 7.0, 0.11, "T15 A spawn");
  ExpectNear(ld, 11.0, 0.11, "T15 A line_done");
  ExpectNear(fb, 13.0, 0.11, "T15 B = line_done+2s");
  std::cout << "[OK] T15 事件链 line_done+2s fb=" << fb << std::endl;
}

// T16 AFTER + repeat：每次新 spawn 事件后 3s 再触发，消费去重
void TestAfterRepeatConsume() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* a = AddObject(scene, 1, 10, 3.5, Motion::CONSTANT_VELOCITY, 1.0, true, 0.0);
  auto* ta = a->mutable_circle_trigger();
  ta->set_center_x_m(0.0);
  ta->set_radius_m(30.0);
  ta->set_repeat(true);
  ta->set_effect(VirtualSceneCircleTrigger::SPAWN);
  ta->set_spawn_frame(VirtualSceneCircleTrigger::TRIGGER_EGO);
  auto* b = AddObject(scene, 2, 50, -3.5, Motion::CONSTANT_VELOCITY, 1.0, true, 0.0);
  auto* tb = b->mutable_circle_trigger();
  tb->set_condition(VirtualSceneCircleTrigger::AFTER);
  tb->set_after_object_id(1);
  tb->set_after_kind("spawn");
  tb->set_after_delay_sec(3.0);
  tb->set_repeat(true);
  tb->set_effect(VirtualSceneCircleTrigger::SPAWN);
  tb->set_spawn_frame(VirtualSceneCircleTrigger::TRIGGER_EGO);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T16 init " + err);
  std::vector<double> fires;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.1;
    double x = 0.0;
    if (t <= 4.0) x = 10.0 * t;
    else if (t <= 5.0) x = 40.0;
    else if (t <= 9.0) x = 40.0 - 10.0 * (t - 5.0);
    else if (t <= 13.0) x = 10.0 * (t - 9.0);
    else if (t <= 14.0) x = 40.0;
    else x = 40.0 - 10.0 * (t - 14.0);
    engine.Tick(Ego(t, x, 10.0));
    for (const auto& ev : engine.TakeEvents()) {
      if (ev.kind == "spawn" && ev.object_id == 2) fires.push_back(ev.timestamp_sec - 1000.0);
    }
  }
  // A spawn: 0.1 / 6 / 15 → B fire: 3.1 / 9 / 18
  ExpectTrue(fires.size() == 3, "T16 三次触发 fires=" + std::to_string(fires.size()));
  if (fires.size() == 3) {
    ExpectNear(fires[0], 3.1, 0.2, "T16 第一次");
    ExpectNear(fires[1], 9.0, 0.2, "T16 第二次");
    ExpectNear(fires[2], 18.0, 0.2, "T16 第三次");
  }
  std::cout << "[OK] T16 AFTER+repeat 消费去重" << std::endl;
}

// T17 P1 校验
void TestP1Validation() {
  auto make = [](int condition, bool repeat, const std::string& kind, int ref) {
    VirtualSceneLibrary lib;
    auto* sc = lib.add_scenario();
    sc->set_id(1);
    auto* o = AddObject(sc, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, false, 0.0);
    auto* tr = o->mutable_circle_trigger();
    tr->set_condition(static_cast<VirtualSceneCircleTrigger::ConditionKind>(condition));
    tr->set_repeat(repeat);
    tr->set_after_kind(kind);
    tr->set_after_object_id(ref);
    return lib;
  };
  TriggerSceneEngine e;
  std::string err;
  ExpectTrue(!e.Init(make(1, true, "spawn", 0), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T17 TIME+repeat 拒绝");
  ExpectTrue(!e.Init(make(2, false, "bogus", 0), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T17 非法 after_kind 拒绝");
  ExpectTrue(!e.Init(make(2, false, "spawn", 999), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T17 after 引用不存在拒绝");
  ExpectTrue(e.Init(make(1, false, "spawn", 0), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T17 TIME 合法");
  ExpectTrue(e.Init(make(2, false, "line_done", 0), 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T17 AFTER 自身合法");
  std::cout << "[OK] T17 P1 校验" << std::endl;
}

// ---- P2a 段级触发 ----

// 段0匀速3s → 段1减速挂圆条件：待触发期间世界系滑行，进圆才减速
void TestSegmentCircleChain() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* o = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 3.0, true, 8.0);
  o->mutable_action(0)->set_frame(Motion::WORLD);
  auto* seg1 = o->add_action();
  seg1->set_type(Motion::DECELERATE);
  seg1->set_duration_sec(10.0);
  seg1->set_decelerate_mps2(2.0);
  seg1->set_target_speed_mps(0.0);
  seg1->set_frame(Motion::WORLD);
  auto* tr = seg1->mutable_trigger();
  tr->set_center_x_m(100.0);
  tr->set_radius_m(30.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T18 init " + err);
  for (int i = 0; i < 140; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    ExpectTrue(FindObs(tick, 1, &wx, &wy, &sp), "T18 存在");
    if (std::fabs(t - 5.0) < 1e-6) { ExpectNear(wx, 80.0, 0.2, "T18 滑行 x"); ExpectNear(sp, 8.0, 0.1, "T18 滑行速度"); }
    if (std::fabs(t - 6.9) < 1e-6) { ExpectNear(wx, 95.2, 0.3, "T18 进圆前滑行"); ExpectNear(sp, 8.0, 0.1, "T18 未减速"); }
    if (std::fabs(t - 9.0) < 1e-6) { ExpectNear(sp, 4.0, 0.2, "T18 进圆后减速"); }
    if (std::fabs(t - 12.0) < 1e-6) { ExpectNear(sp, 0.0, 0.1, "T18 刹停"); ExpectNear(wx, 112.0, 0.5, "T18 刹停位置"); }
  }
  std::cout << "[OK] T18 段级圆触发+滑行" << std::endl;
}

// 段1 TIME delay 从武装时刻起算
void TestSegmentTimeFromArm() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* o = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 3.0, true, 8.0);
  o->mutable_action(0)->set_frame(Motion::WORLD);
  auto* seg1 = o->add_action();
  seg1->set_type(Motion::DECELERATE);
  seg1->set_duration_sec(10.0);
  seg1->set_decelerate_mps2(2.0);
  seg1->set_target_speed_mps(0.0);
  seg1->set_frame(Motion::WORLD);
  auto* tr = seg1->mutable_trigger();
  tr->set_condition(VirtualSceneCircleTrigger::TIME);
  tr->set_delay_sec(2.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T19 init");
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    FindObs(tick, 1, &wx, &wy, &sp);
    if (std::fabs(t - 4.5) < 1e-6) { ExpectNear(wx, 76.0, 0.2, "T19 武装后滑行"); ExpectNear(sp, 8.0, 0.1, "T19 delay 内不减速"); }
    if (std::fabs(t - 6.0) < 1e-6) { ExpectNear(sp, 6.0, 0.2, "T19 arm+2s 后减速"); }
  }
  std::cout << "[OK] T19 段级 TIME 从武装起算" << std::endl;
}

// 段1 AFTER 跨目标 line_done
void TestSegmentAfterCross() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* a = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 4.0, true, 8.0);
  a->mutable_action(0)->set_frame(Motion::WORLD);
  auto* b = AddObject(scene, 2, 60, -3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 8.0);
  b->mutable_action(0)->set_frame(Motion::WORLD);
  auto* seg1 = b->add_action();
  seg1->set_type(Motion::DECELERATE);
  seg1->set_duration_sec(10.0);
  seg1->set_decelerate_mps2(2.0);
  seg1->set_target_speed_mps(0.0);
  seg1->set_frame(Motion::WORLD);
  auto* tr = seg1->mutable_trigger();
  tr->set_condition(VirtualSceneCircleTrigger::AFTER);
  tr->set_after_object_id(1);
  tr->set_after_kind("line_done");
  tr->set_after_delay_sec(1.0);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T20 init");
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    double wx = 0, wy = 0, sp = 0;
    FindObs(tick, 2, &wx, &wy, &sp);
    if (std::fabs(t - 4.0) < 1e-6) { ExpectNear(wx, 92.0, 0.2, "T20 事件前滑行"); ExpectNear(sp, 8.0, 0.1, "T20 事件前不减速"); }
    if (std::fabs(t - 6.0) < 1e-6) { ExpectNear(sp, 6.0, 0.2, "T20 line_done+1s 后减速"); }
  }
  std::cout << "[OK] T20 段级 AFTER 跨目标" << std::endl;
}

// after_segment 精度：只认第 0 段的 segment_done
void TestAfterSegmentIndex() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  auto* a = AddObject(scene, 1, 40, 3.5, Motion::CONSTANT_VELOCITY, 2.0, true, 8.0);
  a->mutable_action(0)->set_frame(Motion::WORLD);
  auto* a2 = a->add_action();
  a2->set_type(Motion::CONSTANT_VELOCITY);
  a2->set_duration_sec(3.0);
  a2->set_frame(Motion::WORLD);
  a2->mutable_speed()->set_mode(Speed::ABSOLUTE);
  a2->mutable_speed()->set_absolute_mps(8.0);
  auto* b = AddObject(scene, 2, 80, -3.5, Motion::CONSTANT_VELOCITY, 5.0, true, 5.0);
  b->mutable_action(0)->set_frame(Motion::WORLD);
  auto* tb = b->mutable_circle_trigger();
  tb->set_condition(VirtualSceneCircleTrigger::AFTER);
  tb->set_after_object_id(1);
  tb->set_after_kind("segment_done");
  tb->set_after_segment(0);
  tb->set_after_delay_sec(1.0);
  tb->set_effect(VirtualSceneCircleTrigger::SPAWN);
  TriggerSceneEngine engine;
  std::string err;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, 0.0, &err), "T21 init");
  double fb = -1;
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.1;
    const auto tick = engine.Tick(Ego(t, 10.0 * t, 10.0));
    for (const auto& ev : engine.TakeEvents()) {
      if (ev.kind == "spawn" && ev.object_id == 2) fb = ev.timestamp_sec - 1000.0;
    }
    if (std::fabs(t - 2.5) < 1e-6) {
      double wx = 0, wy = 0, sp = 0;
      ExpectTrue(!FindObs(tick, 2, &wx, &wy, &sp), "T21 seg0+1s 前不存在");
    }
  }
  ExpectNear(fb, 3.0, 0.11, "T21 = seg0_done(2)+1");
  std::cout << "[OK] T21 after_segment 精度 fb=" << fb << std::endl;
}

void AddRelative(Trigger* tr, Trigger::Metric metric, Trigger::Direction side,
                 Trigger::Comparison op, double value) {
  auto* row = tr->add_relative();
  row->set_metric(metric);
  row->set_direction(side);
  row->set_op(op);
  row->set_value(value);
}

// 自车长 6 m、后悬 1 m，后轴坐标系占 [-1, 5]；目标长 4 m、宽 2 m。
void TestRelativeMetrics() {
  auto fires = [](Trigger::Metric metric, Trigger::Direction side,
                  Trigger::Comparison op, double value, double x, double y,
                  double v, double ego_v, double yaw = 0.0) {
    VirtualSceneLibrary lib;
    auto* sc = lib.add_scenario();
    sc->set_id(1);
    auto* obj = AddObject(sc, 1, x, y, Motion::CRUISE, 2.0, true, v);
    obj->mutable_shape()->set_length(4);
    obj->mutable_shape()->set_width(2);
    obj->mutable_spawn()->set_heading_offset_rad(yaw);
    obj->mutable_action(0)->set_frame(Motion::WORLD);
    auto* tr = obj->mutable_circle_trigger();
    tr->set_condition(Trigger::RELATIVE);
    AddRelative(tr, metric, side, op, value);
    TriggerSceneEngine engine;
    engine.set_ego_geometry(6.0, 1.0);
    std::string err;
    ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err),
               "T22 相对条件初始化");
    engine.Tick(Ego(0, 100, ego_v, 0.4));
    const auto events = engine.TakeEvents();
    return events.size() == 1 && events.front().kind == "fire";
  };
  ExpectTrue(fires(Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::LTE,
                   9, 16, 3, 7, 10), "T22 车头至前车尾净距，包含等号");
  ExpectTrue(!fires(Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::LTE,
                    8.9, 16, 3, 7, 10), "T22 净距超过阈值");
  ExpectTrue(fires(Trigger::LONGITUDINAL_GAP, Trigger::REAR, Trigger::GTE,
                   9, -12, -3, 13, 10), "T22 后车头至自车尾净距");
  ExpectTrue(!fires(Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::LTE,
                    20, -12, 3, 7, 10), "T22 方向不符");
  ExpectTrue(fires(Trigger::LONGITUDINAL_GAP, Trigger::REAR, Trigger::LTE,
                   0, 1, 3, 0, 10), "T22 按中心区分前后，投影重叠为零");
  const double half_pi = std::acos(0.0);
  ExpectTrue(fires(Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::GTE,
                   10, 16, 3, 7, 10, half_pi), "T22 垂直目标按半宽投影");
  ExpectTrue(fires(Trigger::LATERAL_DISTANCE, Trigger::LEFT, Trigger::LTE,
                   3, 16, 3, 7, 10), "T22 左侧中心距");
  ExpectTrue(fires(Trigger::LATERAL_DISTANCE, Trigger::RIGHT, Trigger::GTE,
                   3, 16, -3, 7, 10), "T22 右侧中心距");
  ExpectTrue(!fires(Trigger::LATERAL_DISTANCE, Trigger::RIGHT, Trigger::GTE,
                    1, 16, 3, 7, 10), "T22 横向方向不符");
  ExpectTrue(fires(Trigger::RELATIVE_SPEED, Trigger::REAR, Trigger::LTE,
                   -10, 16, 3, 7, 10, half_pi), "T22 速度朝车头投影后减自车速度");
  ExpectTrue(fires(Trigger::TTC, Trigger::FRONT, Trigger::LTE,
                   3, 16, 3, 7, 10), "T22 追上前车的纵向 TTC");
  ExpectTrue(fires(Trigger::TTC, Trigger::REAR, Trigger::LTE,
                   3, -12, 3, 13, 10), "T22 后车追上自车的纵向 TTC");
  ExpectTrue(!fires(Trigger::TTC, Trigger::FRONT, Trigger::GTE,
                    0, 16, 3, 10, 10), "T22 同速 TTC 无效，GTE 也不可命中");
  ExpectTrue(!fires(Trigger::TTC, Trigger::REAR, Trigger::LTE,
                    5, -12, 3, 7, 10), "T22 后车远离时 TTC 无效");
  ExpectTrue(fires(Trigger::THW, Trigger::FRONT, Trigger::LTE,
                   0.9, 16, 3, 7, 10), "T22 前车 THW 取自车速度");
  ExpectTrue(fires(Trigger::THW, Trigger::REAR, Trigger::LTE,
                   9.0 / 13.0, -12, 3, 13, 10), "T22 后车 THW 取后车速度");
  ExpectTrue(!fires(Trigger::THW, Trigger::FRONT, Trigger::GTE,
                    0, 16, 3, 7, 0), "T22 自车静止前车 THW 无效");
  std::cout << "[OK] T22 五种实时相对指标、方向、几何投影和无效分母" << std::endl;
}

void TestRelativeCombination() {
  VirtualSceneLibrary lib;
  auto* sc = lib.add_scenario();
  sc->set_id(1);
  auto* obj = AddObject(sc, 1, 16, 3, Motion::CRUISE, 1.0, true, 10);
  obj->mutable_shape()->set_length(4);
  auto* tr = obj->mutable_circle_trigger();
  tr->set_condition(Trigger::TIME);
  tr->set_at_sec(2);
  AddRelative(tr, Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::LTE, 10);
  AddRelative(tr, Trigger::LATERAL_DISTANCE, Trigger::LEFT, Trigger::GTE, 3);
  TriggerSceneEngine engine;
  engine.set_ego_geometry(6, 1);
  std::string err;
  ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err), "T23 AND");
  engine.Tick(Ego(0, 0, 10));     // 净距 9 m，时间未到
  engine.Tick(Ego(2, 15, 5));     // 时间到，净距 14 m
  ExpectTrue(engine.TakeEvents().empty(), "T23 不允许跨帧凑齐条件");
  engine.Tick(Ego(3, 29, 14));    // 净距 10 m
  ExpectTrue(engine.TakeEvents().size() == 1, "T23 时间和相对条件同帧成立");

  tr->set_match_any(true);
  ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err), "T23 OR");
  engine.Tick(Ego(0, 0, 10));
  ExpectTrue(engine.TakeEvents().size() == 1, "T23 相对条件可先于时间命中");
  tr->set_condition(Trigger::RELATIVE);
  tr->mutable_relative(0)->set_value(1);
  tr->set_repeat(true);
  ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err), "T23 repeat");
  engine.Tick(Ego(0, 0, 10));
  engine.Tick(Ego(1.1, 11, 10));
  engine.Tick(Ego(2, 20, 10));
  const auto events = engine.TakeEvents();
  ExpectTrue(events.size() == 4 && events[0].kind == "fire" &&
             events[1].kind == "segment_done" && events[2].kind == "line_done" &&
             events[3].kind == "rearm", "T23 OR 持续满足时不连发");
  auto ego = Ego(3, 30, 10);
  ego.world_y = 1;
  engine.Tick(ego);
  engine.Tick(Ego(4, 40, 10));
  ExpectTrue(engine.TakeEvents().size() == 1, "T23 整组条件退出再进入");
  std::cout << "[OK] T23 同帧 AND/OR 与重复触发" << std::endl;
}

// 目标 8 m/s，自车 10 m/s，纵向净距恰好在 2 s 达到 10 m。
// 用上下界同时卡住同一帧，验证未打断、提前切换和自然结束三条路径。
void TestRelativeSegment() {
  VirtualSceneLibrary lib;
  auto* sc = lib.add_scenario();
  sc->set_id(1);
  auto* obj = AddObject(sc, 1, 21, 3, Motion::CRUISE, 5, true, 8);
  obj->mutable_shape()->set_length(4);
  auto* cut = obj->add_action();
  cut->set_type(Motion::CUT_IN);
  cut->set_frame(Motion::WORLD);  // 上一段为 VEHICLE，切换不能跳位置
  cut->set_duration_sec(2);
  cut->set_target_y_m(0);
  auto* tr = cut->mutable_trigger();
  tr->set_condition(Trigger::RELATIVE);
  AddRelative(tr, Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::LTE, 10);
  AddRelative(tr, Trigger::LONGITUDINAL_GAP, Trigger::FRONT, Trigger::GTE, 10);
  auto* dependent = AddObject(sc, 2, 60, -3, Motion::CRUISE, 5, true, 5);
  auto* after = dependent->mutable_circle_trigger();
  after->set_condition(Trigger::AFTER);
  after->set_after_object_id(1);
  after->set_after_kind("segment_done");
  after->set_after_segment(0);
  after->set_effect(Trigger::SPAWN);

  auto check = [&](bool interrupt, int duration) {
    obj->mutable_action(0)->set_duration_sec(duration);
    tr->set_interrupt_prev(interrupt);
    TriggerSceneEngine engine;
    engine.set_ego_geometry(6, 1);
    std::string err;
    ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err),
               "T24 相对条件段初始化");
    engine.Tick(Ego(0, 0, 10));
    engine.Tick(Ego(1, 10, 10));
    ExpectTrue(engine.TakeEvents().empty(), "T24 净距未达标不触发");
    auto tick = engine.Tick(Ego(2, 20, 10));
    double x = 0, y = 0, speed = 0;
    ExpectTrue(FindObs(tick, 1, &x, &y, &speed), "T24 目标存在");
    ExpectNear(x, 37, 1e-6, "T24 切段纵向位置连续");
    ExpectNear(y, 3, 1e-6, "T24 切段横向位置连续");
    ExpectNear(speed, 8, 1e-6, "T24 继承速度");
    const bool natural = duration == 2;
    const auto events = engine.TakeEvents();
    if (natural || interrupt) {
      ExpectTrue(events.size() == (natural ? 2u : 1u) &&
                 events[0].kind == (natural ? "segment_done" : "segment_interrupted") &&
                 events[0].segment_index == 0 && events[0].object_id == 1,
                 "T24 到期正常结束，提前退出只发中断");
    } else {
      ExpectTrue(events.empty(), "T24 默认等待上一段完成");
    }
    ExpectTrue(FindObs(tick, 2, &x, &y, &speed) == natural,
               "T24 只有真正完成才满足后续 AFTER 依赖");
    tick = engine.Tick(Ego(3, 30, 10));
    ExpectTrue(FindObs(tick, 1, &x, &y, &speed), "T24 切段后目标存在");
    ExpectNear(x, 45, 1e-6, "T24 继承速度向前运动");
    ExpectNear(y, natural || interrupt ? 1.5 : 3.0, 1e-6, "T24 切入进度");
    ExpectTrue(engine.TakeEvents().empty(), "T24 同一段不会二次切换");
  };
  check(false, 5);
  check(true, 5);
  check(true, 2);
  check(false, 2);
  std::cout << "[OK] T24 相对条件、自然完成、提前打断和 AFTER 依赖" << std::endl;
}

void TestInterruptDelay() {
  VirtualSceneLibrary lib;
  auto* sc = lib.add_scenario();
  sc->set_id(1);
  auto* obj = AddObject(sc, 1, 20, 3, Motion::CRUISE, 2, true, 8);
  obj->mutable_action(0)->set_frame(Motion::WORLD);
  auto* brake = obj->add_action();
  brake->set_type(Motion::BRAKE);
  brake->set_duration_sec(5);
  brake->set_decelerate_mps2(2);
  auto* tr = brake->mutable_trigger();
  tr->set_condition(Trigger::TIME);
  tr->set_interrupt_prev(true);
  for (int delay : {0, 1, 3}) {
    tr->set_delay_sec(delay);
    TriggerSceneEngine engine;
    std::string err;
    ExpectTrue(engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err), "T25 init");
    for (int i = 0; i <= delay; ++i) engine.Tick(Ego(i, 10 * i, 10));
    const auto events = engine.TakeEvents();
    ExpectTrue(events.size() == 1 &&
               events[0].kind == (delay < 2 ? "segment_interrupted" : "segment_done"),
               "T25 首帧、执行中及自然结束后延时均从上一段开始算起");
    auto tick = engine.Tick(Ego(delay + 0.5, 10 * delay + 5, 10));
    double x = 0, y = 0, speed = 0;
    ExpectTrue(FindObs(tick, 1, &x, &y, &speed), "T25 目标存在");
    ExpectNear(x, 20 + delay * 8 + 3.75, 1e-6, "T25 切换到 VEHICLE 后位置连续");
    ExpectNear(speed, 7, 1e-6, "T25 延时后制动");
  }
  std::cout << "[OK] T25 提前打断的延时起点和跨系切换" << std::endl;
}

void TestRelativeValidation() {
  VirtualSceneLibrary lib;
  auto* sc = lib.add_scenario();
  sc->set_id(1);
  auto* obj = AddObject(sc, 1, 20, 3, Motion::CRUISE, 2, true, 8);
  auto valid = [&]() {
    TriggerSceneEngine engine;
    std::string err;
    return engine.Init(lib, 1, VirtualSceneTrigger::ON_TIME, &err);
  };
  auto* tr = obj->mutable_circle_trigger();
  tr->set_condition(Trigger::RELATIVE);
  ExpectTrue(!valid(), "T26 相对条件不能为空");
  auto* row = tr->add_relative();
  ExpectTrue(!valid(), "T26 阈值必填");
  row->set_value(10);
  ExpectTrue(valid(), "T26 指标、方向和比较符沿用协议默认值");
  tr->set_follow_object_id(999);
  tr->set_subject(Trigger::OBJECT);
  tr->set_subject_object_id(999);
  tr->set_radius_m(0);
  ExpectTrue(valid(), "T26 纯相对条件忽略已隐藏的圆参数");
  tr->set_condition(Trigger::TIME);
  ExpectTrue(valid(), "T26 时间和相对条件组合忽略已隐藏的圆参数");
  tr->set_condition(Trigger::CIRCLE);
  ExpectTrue(!valid(), "T26 空间圆参与组合时仍需校验圆参数");
  tr->set_condition(Trigger::RELATIVE);
  tr->clear_follow_object_id();
  tr->clear_subject();
  tr->clear_subject_object_id();
  tr->clear_radius_m();
  row->set_value(std::numeric_limits<double>::infinity());
  ExpectTrue(!valid(), "T26 非有限数拒绝");
  row->set_value(-1);
  ExpectTrue(!valid(), "T26 净距不能为负");
  row->set_metric(Trigger::RELATIVE_SPEED);
  ExpectTrue(valid(), "T26 相对速度允许负值");
  row->set_metric(Trigger::LATERAL_DISTANCE);
  row->set_value(3);
  ExpectTrue(!valid(), "T26 横距方向必须为左右");
  row->set_direction(Trigger::LEFT);
  tr->set_effect(Trigger::SPAWN);
  ExpectTrue(!valid(), "T26 延迟生成前无相对状态");
  tr->set_effect(Trigger::START_ACTION_LINE);
  tr->set_interrupt_prev(true);
  ExpectTrue(!valid(), "T26 目标不能打断");
  obj->mutable_action(0)->mutable_trigger()->CopyFrom(*tr);
  obj->clear_circle_trigger();
  ExpectTrue(!valid(), "T26 首段不能打断");
  std::cout << "[OK] T26 相对条件校验和默认值" << std::endl;
}

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  const std::string lib_path =
      argc > 1 ? argv[1]
               : "modules/simulator/scenario_simulator/console/virtual_scene_library.pb.txt";
  TestLegacyEquivalence(lib_path);
  TestSyntheticEquivalence();
  TestCruiseWaitFixedCircle();
  TestStaticWait();
  TestFollowSelf();
  TestSubjectObjectAndAny(false);
  TestSubjectObjectAndAny(true);
  TestAnyExcludesSelf();
  TestOnceLatch();
  TestRepeat();
  TestValidation();
  TestStatusAndMixed();
  TestSpawnFixedWorld();
  TestSpawnTriggerEgo();
  TestSpawnRepeat();
  TestSpawnRelativeAndValidation();
  TestTimeTrigger();
  TestAfterLineDone();
  TestAfterRepeatConsume();
  TestP1Validation();
  TestSegmentCircleChain();
  TestSegmentTimeFromArm();
  TestSegmentAfterCross();
  TestAfterSegmentIndex();
  TestRelativeMetrics();
  TestRelativeCombination();
  TestRelativeSegment();
  TestInterruptDelay();
  TestRelativeValidation();
  if (g_failures == 0) {
    std::cout << "PASS: trigger_scene_engine_test 全部通过" << std::endl;
    return 0;
  }
  std::cerr << "FAIL: " << g_failures << " 处断言失败" << std::endl;
  return 1;
}
