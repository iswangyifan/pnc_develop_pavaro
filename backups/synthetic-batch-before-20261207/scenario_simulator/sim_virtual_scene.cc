/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenario_simulator.h"

#include <google/protobuf/text_format.h>
#include <google/protobuf/util/json_util.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>

#include "common/time/time.h"

namespace deepway {
namespace simulator {
namespace {
bool ReadText(const std::string& path, std::string* text) {
  std::ifstream stream(path);
  if (!stream) return false;
  text->assign(std::istreambuf_iterator<char>(stream), {});
  return !stream.bad();
}

// 避免非有限值进入积分器。TextFormat 允许 nan/inf，但仿真运行不允许。
bool FiniteMessage(const google::protobuf::Message& message) {
  std::vector<const google::protobuf::FieldDescriptor*> fields;
  const auto* reflection = message.GetReflection();
  reflection->ListFields(message, &fields);
  for (const auto* field : fields) {
    const int size = field->is_repeated() ? reflection->FieldSize(message, field) : 1;
    for (int i = 0; i < size; ++i) {
      if (field->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE) {
        const double value = field->is_repeated()
            ? reflection->GetRepeatedDouble(message, field, i)
            : reflection->GetDouble(message, field);
        if (!std::isfinite(value)) return false;
      } else if (field->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE) {
        const auto& child = field->is_repeated()
            ? reflection->GetRepeatedMessage(message, field, i)
            : reflection->GetMessage(message, field);
        if (!FiniteMessage(child)) return false;
      }
    }
  }
  return true;
}

bool ParseLibrary(const std::string& text,
                  safety_guardian::VirtualSceneLibrary* library) {
  if (!google::protobuf::TextFormat::ParseFromString(text, library) ||
      library->scenario_size() == 0 || !FiniteMessage(*library)) return false;
  std::set<int> ids;
  for (const auto& scene : library->scenario()) {
    if (scene.id() <= 0 || !ids.insert(scene.id()).second) return false;
    std::set<int> objects;
    for (const auto& object : scene.object()) {
      if (object.id() < 0 || object.id() > std::numeric_limits<int>::max() - 1000000 ||
          (object.id() != 0 && !objects.insert(object.id()).second) ||
          object.lifetime_sec() <= 0.0) return false;
    }
  }
  return true;
}
}  // namespace

bool ScenarioSimulator::OnVirtualSceneRequest(const HttpRequest& request,
                                             HttpResponse* response) {
  const std::string& path = request.path;
  const std::string library_path = _node->config() + "/simulator/virtual_scene_library.pb.txt";
  auto result = [&](bool ok, const std::string& message, int status = 200) {
    SimCommandResponse value;
    value.set_ok(ok);
    value.set_message(message);
    response->status = status;
    google::protobuf::util::MessageToJsonString(value, &response->body);
  };
  if (path == "/virtual-scene-library-path") {
    response->content_type = "text/plain; charset=utf-8";
    response->body = library_path;
    return true;
  }
  if (path == "/virtual-scene-library") {
    std::lock_guard<std::mutex> file_lock(library_file_mutex_);
    if (request.method == "GET") {
      response->content_type = "text/plain; charset=utf-8";
      if (!ReadText(library_path, &response->body)) response->status = 404;
    } else if (request.method == "PUT") {
      safety_guardian::VirtualSceneLibrary library;
      if (!ParseLibrary(request.body, &library)) {
        result(false, "场景库格式错误、case/目标 ID 重复或参数无效，原文件未修改", 400);
        return true;
      }
      std::string original;
      if (ReadText(library_path, &original)) {
        const auto stamp = static_cast<long long>(pnc::Time::NowInSeconds() * 1000000);
        std::ofstream backup(library_path + ".bak." + std::to_string(stamp));
        backup << original;
        backup.close();
        if (!backup) {
          result(false, "原场景库备份失败，未执行覆盖", 500);
          return true;
        }
      }
      const std::string temporary = library_path + ".tmp";
      std::ofstream output(temporary);
      output << request.body;
      output.close();
      if (!output || std::rename(temporary.c_str(), library_path.c_str()) != 0) {
        result(false, "场景库写入失败，请检查目录权限", 500);
      } else {
        result(true, "已保存（旧文件已自动备份）；运行按钮可立即加载，无需重启");
      }
    } else {
      result(false, "仅支持 GET / PUT", 405);
    }
    return true;
  }
  if (path == "/api/virtual-scene/status" && request.method == "GET") {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    response->body = std::string("{\"active\":") + (library_engine_ ? "true" : "false") +
        ",\"running\":" + (library_tick_.running ? "true" : "false") +
        ",\"id\":" + std::to_string(library_engine_ ? library_engine_->active_scenario_id() : 0) +
        ",\"count\":" + std::to_string(library_tick_.prediction.prediction_obstacle_size()) + "}";
    return true;
  }
  if (path == "/api/virtual-scene/stop" && request.method == "POST") {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    library_engine_.reset();
    library_tick_ = safety_guardian::VirtualSceneTick{};
    result(true, "场景库目标已停止，其他仿真目标不受影响");
    return true;
  }
  const std::string prefix = "/api/virtual-scene/run/";
  if (path.compare(0, prefix.size(), prefix) != 0) return false;
  if (request.method != "POST") {
    result(false, "仅支持 POST", 405);
    return true;
  }
  int id = 0;
  try {
    const auto token = path.substr(prefix.size());
    size_t parsed = 0;
    id = std::stoi(token, &parsed);
    if (parsed != token.size() || id <= 0) throw std::invalid_argument("id");
  } catch (...) {
    result(false, "无效的 case ID", 400);
    return true;
  }
  safety_guardian::VirtualSceneLibrary library;
  if (!ParseLibrary(request.body, &library)) {
    result(false, "场景库参数无效，请检查 case/目标 ID 和数值", 400);
    return true;
  }
  for (const auto& scene : library.scenario()) {
    if (scene.id() != id) continue;
    if (scene.object_size() == 0) {
      result(false, "当前 case 没有目标，请先添加目标", 400);
      return true;
    }
    for (const auto& object : scene.object()) {
      if (object.shape().kind() == safety_guardian::VirtualSceneShape::OCC) {
        result(false, "虚拟场景引擎不执行 OCC 对象；请使用运行监控中的 OCC 多边形操作", 400);
        return true;
      }
    }
  }
  auto engine = std::make_unique<safety_guardian::VirtualSceneEngine>();
  std::string error;
  if (!engine->Init(library, id, safety_guardian::VirtualSceneTrigger::ON_TIME, 0.0, &error)) {
    result(false, error, 400);
    return true;
  }
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    library_engine_ = std::move(engine);
    library_tick_ = safety_guardian::VirtualSceneTick{};
    paused_ = false;
  }
  result(true, "当前场景已提交到真实闭环");
  return true;
}

}  // namespace simulator
}  // namespace deepway
