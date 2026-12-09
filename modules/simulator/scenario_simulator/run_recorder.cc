#include "run_recorder.h"
#include <google/protobuf/util/json_util.h>
#include <google/protobuf/struct.pb.h>
#include <cstdlib>
#include "common/time/time.h"
namespace deepway { namespace simulator {
bool RunRecorder::InitFromEnvironment() {
  const char* directory = std::getenv("SIM_CASE_RECORD_DIR");
  if (!directory || !*directory) return true;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto* name : {"planning", "control", "safety", "safety_monitor", "inputs", "truth"}) {
    streams_[name].open(std::string(directory) + "/" + name + ".jsonl", std::ios::out | std::ios::trunc);
    if (!streams_[name]) {error_ = "cannot open recording stream: " + std::string(name); return false;}
    counts_[name] = 0;
  }
  enabled_ = true;
  return true;
}
void RunRecorder::Write(const std::string& stream, const std::string& topic,
                        const google::protobuf::Message& message) {
  if (!enabled_) return;
  std::string json;
  google::protobuf::util::JsonPrintOptions options;
  options.preserve_proto_field_names = true;
  if (!google::protobuf::util::MessageToJsonString(message, &json, options).ok()) {
    std::lock_guard<std::mutex> lock(mutex_); error_ = "message JSON serialization failed: " + topic; return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) return;
  auto it = streams_.find(stream);
  if (it == streams_.end()) {error_ = "unknown recording stream"; return;}
  it->second.precision(17);
  it->second << "{\"receive_time_sec\":" << pnc::Time::NowInSeconds()
             << ",\"topic\":\"" << topic << "\",\"message\":" << json << "}\n";
  it->second.flush();
  if (!it->second) error_ = "recording write failed: " + stream;
  else ++counts_[stream];
}
std::string RunRecorder::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  google::protobuf::Struct status;
  auto& fields = *status.mutable_fields();
  fields["enabled"].set_bool_value(enabled_);
  fields["finalized"].set_bool_value(finalized_);
  fields["error"].set_string_value(error_);
  for (const auto& item : counts_) fields[item.first].set_number_value(item.second);
  std::string json; google::protobuf::util::MessageToJsonString(status, &json); return json;
}
void RunRecorder::Finalize() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (finalized_) return;
  enabled_ = false;
  for (auto& entry : streams_) {
    entry.second.flush();entry.second.close();
    if (!entry.second) error_ = "recording close failed: " + entry.first;
  }
  finalized_ = true;
}
} }
