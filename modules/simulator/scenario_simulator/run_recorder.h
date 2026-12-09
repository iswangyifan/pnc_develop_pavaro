#ifndef SIMULATOR_RUN_RECORDER_H_
#define SIMULATOR_RUN_RECORDER_H_
#include <google/protobuf/message.h>
#include <fstream>
#include <atomic>
#include <map>
#include <mutex>
#include <string>
namespace deepway { namespace simulator {
// 独立进程使用的逐帧记录器；每条记录 flush。
class RunRecorder {
 public:
  bool InitFromEnvironment();
  bool enabled() const { return enabled_; }
  void Finalize();
  void Write(const std::string& stream, const std::string& topic,
             const google::protobuf::Message& message);
  std::string Status() const;
 private:
  mutable std::mutex mutex_;
  std::map<std::string, std::ofstream> streams_;
  std::map<std::string, size_t> counts_;
  std::string error_;
  std::atomic<bool> enabled_{false};
  bool finalized_ = false;
};
} }
#endif
