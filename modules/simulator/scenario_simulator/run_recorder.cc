#include "run_recorder.h"
#include <google/protobuf/util/json_util.h>
#include <google/protobuf/struct.pb.h>
#include <cstdlib>
#include <charconv>
#include <sstream>
#include <sys/statvfs.h>
#include "common/time/time.h"
namespace deepway { namespace simulator {
bool RunRecorder::InitFromEnvironment() {
  const char* directory = std::getenv("SIM_CASE_RECORD_DIR");
  if (!directory || !*directory) return true;
  std::lock_guard<std::mutex> lock(mutex_);
  directory_ = directory;
  auto limit = [&](const char* name, uint64_t* value) {
    const char* text = std::getenv(name);
    if (!text) return true;
    const std::string input(text);
    uint64_t parsed = 0;
    const auto result = std::from_chars(input.data(), input.data() + input.size(), parsed);
    if (result.ec != std::errc() || result.ptr != input.data() + input.size() || !parsed) {
      error_ = std::string("invalid recording limit: ") + name;
      return false;
    }
    *value = parsed;
    return true;
  };
  if (!limit("SIM_CASE_RECORD_MAX_BYTES", &max_bytes_) ||
      !limit("SIM_CASE_RECORD_MIN_FREE_BYTES", &min_free_bytes_) ||
      !CheckSpaceLocked()) return false;
  for (const auto* name : {"planning", "control", "safety", "safety_monitor", "inputs", "truth"}) {
    streams_[name].open(std::string(directory) + "/" + name + ".jsonl", std::ios::out | std::ios::trunc);
    if (!streams_[name]) {error_ = "cannot open recording stream: " + std::string(name); CloseLocked(); return false;}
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
    std::lock_guard<std::mutex> lock(mutex_); if (error_.empty()) error_ = "message JSON serialization failed: " + topic; CloseLocked(); return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) return;
  auto it = streams_.find(stream);
  if (it == streams_.end()) {error_ = "unknown recording stream"; CloseLocked(); return;}
  std::ostringstream record;
  record.precision(17);
  record << "{\"receive_time_sec\":" << pnc::Time::NowInSeconds()
         << ",\"topic\":\"" << topic << "\",\"message\":" << json << "}\n";
  const std::string line = record.str();
  if (line.size() > max_bytes_ - bytes_written_) {
    error_ = "recording size limit reached"; CloseLocked(); return;
  }
  if (!CheckSpaceLocked()) return;
  it->second << line;
  it->second.flush();
  if (!it->second) {error_ = "recording write failed: " + stream; CloseLocked();}
  else {++counts_[stream]; bytes_written_ += line.size();}
}
std::string RunRecorder::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  google::protobuf::Struct status;
  auto& fields = *status.mutable_fields();
  fields["enabled"].set_bool_value(enabled_);
  fields["finalized"].set_bool_value(finalized_);
  fields["error"].set_string_value(error_);
  fields["complete"].set_bool_value(finalized_ && error_.empty());
  fields["bytes_written"].set_number_value(bytes_written_);
  fields["max_bytes"].set_number_value(max_bytes_);
  fields["min_free_bytes"].set_number_value(min_free_bytes_);
  for (const auto& item : counts_) fields[item.first].set_number_value(item.second);
  std::string json; google::protobuf::util::MessageToJsonString(status, &json); return json;
}
void RunRecorder::Finalize() {
  std::lock_guard<std::mutex> lock(mutex_);
  CloseLocked();
}
bool RunRecorder::CheckSpaceLocked() {
  const auto now = std::chrono::steady_clock::now();
  if (now < next_space_check_) return true;
  struct statvfs space;
  if (statvfs(directory_.c_str(), &space) != 0) {
    error_ = "cannot check recording disk space";
  } else if (static_cast<long double>(space.f_bavail) * space.f_frsize < min_free_bytes_) {
    error_ = "recording stopped: insufficient disk space";
  } else {
    next_space_check_ = now + std::chrono::seconds(1);
    return true;
  }
  CloseLocked();
  return false;
}
void RunRecorder::CloseLocked() {
  if (finalized_) return;
  enabled_ = false;
  for (auto& entry : streams_) {
    entry.second.flush();entry.second.close();
    if (!entry.second && error_.empty()) error_ = "recording close failed: " + entry.first;
  }
  finalized_ = true;
}
} }
