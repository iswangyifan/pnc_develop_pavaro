#ifndef SIMULATOR_RUN_RECORDER_H_
#define SIMULATOR_RUN_RECORDER_H_
#include <google/protobuf/message.h>
#include <fstream>
#include <atomic>
#include <chrono>
#include <cstdint>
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
  void CloseLocked();
  bool CheckSpaceLocked();
  mutable std::mutex mutex_;
  std::map<std::string, std::ofstream> streams_;
  std::map<std::string, size_t> counts_;
  std::string error_;
  std::atomic<bool> enabled_{false};
  bool finalized_ = false;
  std::string directory_;
  uint64_t bytes_written_ = 0;
  uint64_t max_bytes_ = 10ULL * 1024 * 1024 * 1024;
  uint64_t min_free_bytes_ = 5ULL * 1024 * 1024 * 1024;
  std::chrono::steady_clock::time_point next_space_check_{};
};
} }
#endif
